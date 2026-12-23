/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file state_seat.cpp
 * @brief Seated HOME and standing ZERO using time-indexed PD targets.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "state_factory.h"

namespace behavior_manager {
bool SeatPosture::UprightForSeat(const robot_base::RobotData &s) {
    return std::abs(s.rpy[0]) < 0.35 && std::abs(s.rpy[1]) < 0.65;
}

// Distinguish bent legs from a standing posture. The operator confirms seat placement.
bool SeatPosture::LegsBent(const robot_base::RobotData &s, double hip_margin) const {
    for (size_t i = 0; i < hips.size(); ++i) {
        if (hips[i] >= s.joint_pos.size() || knees[i] >= s.joint_pos.size() ||
            !(s.joint_pos[hips[i]] < -0.8 + hip_margin && s.joint_pos[knees[i]] > 1.0)) return false;
    }
    return true;
}

bool SeatPosture::Seated(const robot_base::RobotData &s) const {
    return UprightForSeat(s) && LegsBent(s, 0);
}

bool SeatPosture::CanRecover(const robot_base::RobotData &s) const {
    // A rearward pelvis tilt opens the hip even if the thighs stay on the seat.
    // Allow only the measured tilt, capped by the profile, for the initial blend.
    return std::abs(s.rpy[0]) < recovery_tilt_limits[0] && std::abs(s.rpy[1]) < recovery_tilt_limits[1] &&
        LegsBent(s, std::clamp(-s.rpy[1], 0.0, recovery_hip_margin));
}

bool SeatPosture::Standing(const robot_base::RobotData &s) const {
    for (size_t i = 0; i < hips.size(); ++i) {
        if (hips[i] >= s.joint_pos.size() || knees[i] >= s.joint_pos.size() ||
            !(std::abs(s.joint_pos[hips[i]]) < 0.8 && std::abs(s.joint_pos[knees[i]]) < 1.0)) return false;
    }
    return std::abs(s.rpy[0]) < 0.35 && std::abs(s.rpy[1]) < 0.35;
}

bool SeatPosture::Still(const robot_base::RobotData &s) {
    const auto slow = [](double v) { return std::abs(v) < 0.25; };
    return !s.joint_vel.empty() && s.joint_vel.size() == s.joint_pos.size() &&
        std::all_of(s.joint_vel.begin(), s.joint_vel.end(), slow) &&
        std::all_of(s.gyro.begin(), s.gyro.end(), slow);
}

SeatPosture LoadSeatPosture(const YAML::Node &config, const std::vector<std::string> &joint_names) {
    auto indices = [&](const char *key) {
        const auto names = config[key].as<std::array<std::string, 2>>();
        std::array<size_t, 2> result{};
        for (size_t i = 0; i < names.size(); ++i) {
            const auto it = std::find(joint_names.begin(), joint_names.end(), names[i]);
            if (it == joint_names.end()) throw std::runtime_error("unknown seat joint: " + names[i]);
            result[i] = static_cast<size_t>(it - joint_names.begin());
        }
        if (result[0] == result[1]) throw std::runtime_error("duplicate seat joint");
        return result;
    };
    SeatPosture posture{indices("hip_pitch_joints"), indices("knee_joints")};
    if (config["recovery_hip_margin"]) {
        const double margin = config["recovery_hip_margin"].as<double>();
        if (!std::isfinite(margin) || margin < 0 || margin > 0.2)
            throw std::runtime_error("invalid seat recovery hip margin");
        posture.recovery_hip_margin = margin;
    }
    if (config["damp_max_rear_pitch"]) {
        const double limit = config["damp_max_rear_pitch"].as<double>();
        if (!std::isfinite(limit) || limit <= 0 || limit > 1.0)
            throw std::runtime_error("invalid seated damping rear pitch limit");
        posture.damp_max_rear_pitch = limit;
    }
    if (config["recovery_tilt_limits"]) {
        const auto limits = config["recovery_tilt_limits"].as<std::array<double, 2>>();
        for (const auto limit : limits) {
            if (!std::isfinite(limit) || limit <= 0 || limit >= 0.7)
                throw std::runtime_error("invalid seat recovery tilt limits");
        }
        posture.recovery_tilt_limits = limits;
    }
    for (const auto hip : posture.hips) {
        if (hip == posture.knees[0] || hip == posture.knees[1])
            throw std::runtime_error("duplicate seat joint in hip and knee mappings: " + joint_names[hip]);
    }
    return posture;
}

namespace {
using Vector = std::vector<double>;

double Smooth(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3 - 2 * u);
}

class SeatState final : public State {
public:
    SeatState(const YAML::Node &config, const SeatPosture &posture, bool rise,
        const Vector &lower, const Vector &upper)
        : posture_(posture), rise_(rise), lower_(lower), upper_(upper) {
        if (lower.empty() || upper.size() != lower.size()) throw std::runtime_error("seat requires joint limits");
        auto read = [&](const char *key, bool gains) {
            auto v = config[key].as<Vector>();
            if (v.size() != lower.size()) throw std::runtime_error("invalid seat joint count");
            for (size_t i = 0; i < v.size(); ++i) {
                if (!std::isfinite(v[i]) || (gains ? v[i] <= 0 : v[i] < lower[i] || v[i] > upper[i]))
                    throw std::runtime_error("invalid seat profile vector");
            }
            return v;
        };
        entry_blend_ = config["rl_entry_duration"].as<double>();
        if (!std::isfinite(entry_blend_) || entry_blend_ <= 0)
            throw std::runtime_error("invalid seat RL entry duration");
        hold_ = read("hold", false);
        hold_kp_ = read("hold_kp", true);
        hold_kd_ = read("hold_kd", true);
        kp_ = read("kp", true);
        kd_ = read("kd", true);
        frames_ = config[rise ? "rise" : "sit"].as<std::vector<Vector>>();
        if (frames_.size() < 2) throw std::runtime_error("seat motion too short");
        double last = -1;
        for (const auto &row : frames_) {
            if (row.size() != lower.size() + 1 || !std::isfinite(row[0]) || row[0] <= last ||
                (last < 0 && row[0] != 0)) throw std::runtime_error("invalid seat timeline");
            last = row[0];
            for (size_t i = 0; i < lower.size(); ++i) {
                if (!std::isfinite(row[i + 1]) || row[i + 1] < lower[i] || row[i + 1] > upper[i])
                    throw std::runtime_error("seat target outside joint limits");
            }
        }
        // Check nominal leg targets at neutral attitude. Completion still requires measured feedback.
        robot_base::RobotData target;
        target.joint_pos = hold_;
        if (!posture_.Seated(target)) throw std::runtime_error("seat hold requires seated leg targets");
        target.joint_pos.assign(frames_.back().begin() + 1, frames_.back().end());
        if (rise_ && !posture_.Standing(target)) throw std::runtime_error("seat rise must end standing");
        if (!rise_ && !posture_.Seated(target)) throw std::runtime_error("seat sit must end seated");
    }

    std::string EntryError(const robot_base::RobotData &s) const override {
        if (s.environment == robot_base::RuntimeEnvironment::UNKNOWN || s.joint_pos.size() != hold_.size() ||
            s.joint_vel.size() != hold_.size() || !std::isfinite(s.time))
            return "seat requires valid driver feedback";
        if (!SeatPosture::Still(s)) return "waiting for joints and IMU to settle";
        if (rise_ ? posture_.Seated(s) : (posture_.CanRecover(s) || posture_.Standing(s))) return {};
        return "unexpected leg posture for seat motion";
    }

    void OnEnter() override {
        start_ = sensor_->time;
        stable_ = progress_ = 0;
        cursor_ = 1;
        recovering_ = !rise_ && posture_.CanRecover(*sensor_);
        previous_ = *output_;
        initial_ = sensor_->joint_pos;
        for (size_t i = 0; i < initial_.size(); ++i)
            initial_[i] = std::clamp(initial_[i], lower_[i], upper_[i]);
        output_->enable = true;
        output_->actuation_mode = robot_base::ActuationMode::HYBRID;
        output_->target_vel.assign(hold_.size(), 0);
        output_->target_torque.assign(hold_.size(), 0);
    }

    void Run(float dt, float) override {
        const double elapsed = std::max(0.0, sensor_->time - start_);
        const double duration = rise_ ? 1.0 : 0.8;
        const double t = std::max(0.0, elapsed - duration);
        while (cursor_ + 1 < frames_.size() && frames_[cursor_][0] < t) ++cursor_;
        const auto &a = frames_[cursor_ - 1];
        const auto &b = frames_[cursor_];
        const double fraction = std::clamp((t - a[0]) / (b[0] - a[0]), 0.0, 1.0);
        const double blend = Smooth(elapsed / duration);
        const double recovery = Smooth((elapsed - 0.7) / 4.0);
        for (size_t i = 0; i < hold_.size(); ++i) {
            if (recovering_) {
                output_->kp[i] = recovery * hold_kp_[i];
                output_->kd[i] = hold_kd_[i];
                output_->target_pos[i] = initial_[i] + recovery * (hold_[i] - initial_[i]);
            } else {
                // The SDK driver applies PD at every physics step. Blend the two spring
                // torques, including the gravity compensation encoded in the targets.
                const double q = a[i + 1] + fraction * (b[i + 1] - a[i + 1]);
                const double old_gain = (1 - blend) * previous_.kp[i];
                output_->kp[i] = old_gain + blend * kp_[i];
                output_->kd[i] = (1 - blend) * previous_.kd[i] + blend * kd_[i];
                output_->target_pos[i] = (old_gain * previous_.target_pos[i] + blend * kp_[i] * q) /
                    std::max(1e-9, output_->kp[i]);
            }
        }
        progress_ = std::clamp(recovering_ ? elapsed / 4.7 : elapsed / (duration + frames_.back()[0]), 0.0, 0.99);
        const bool settled = (recovering_ ? elapsed >= 4.7 : t >= frames_.back()[0]) &&
            (rise_ ? posture_.Standing(*sensor_) : posture_.Seated(*sensor_)) && SeatPosture::Still(*sensor_);
        stable_ = settled ? stable_ + dt : 0;
    }

    StateName CheckTransition() override {
        if (command_->key == -1) return StateName::POWER_OFF;
        if (command_->key == 1) return StateName::DAMP;
        if (stable_ >= 0.3) {
            if (!rise_ && command_->key == 2) return StateName::ZERO;
            if (rise_ && command_->key == 3) return StateName::RL;
            if (rise_ && command_->key == robot_base::kCommandSitDown) return StateName::HOME;
        }
        return name;
    }

    robot_base::InteractionStatus CurrentInteractionStatus() const override {
        robot_base::InteractionStatus status;
        status.progress = stable_ >= 0.3 ? 1.0f : static_cast<float>(progress_);
        return status;
    }

    std::optional<double> RlEntryDuration() const override { return entry_blend_; }
    bool ReadyForRl() const override { return rise_ && stable_ >= 0.3; }
    void OnExit() override {}

private:
    SeatPosture posture_;
    bool rise_, recovering_ = false;
    double start_ = 0, stable_ = 0, progress_ = 0, entry_blend_ = 0;
    size_t cursor_ = 1;
    Vector lower_, upper_, hold_, hold_kp_, hold_kd_, kp_, kd_, initial_;
    std::vector<Vector> frames_;
    ControlOutput previous_;
};
}  // namespace

std::unique_ptr<State> CreateSeatState(const YAML::Node &profile, const SeatPosture &posture, bool rise,
        const std::vector<double> &lower, const std::vector<double> &upper) {
    return std::make_unique<SeatState>(profile, posture, rise, lower, upper);
}
}  // namespace behavior_manager
