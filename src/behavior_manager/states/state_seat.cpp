/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file state_seat.cpp
 * @brief Simulation-only seated HOME and standing ZERO using time-indexed PD targets.
 */
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "state_factory.h"

namespace behavior_manager {
bool SeatAlignment::Matches(const robot_base::RobotData &s, const Window &window) {
    if (s.environment != robot_base::RuntimeEnvironment::SIMULATION) return false;
    for (size_t i = 0; i < 3; ++i) {
        if (!(std::abs(s.base_pos[i] - window[i]) < window[i + 3])) return false;
    }
    return std::abs(s.rpy[2]) < 0.10 && std::hypot(s.base_vel[0], s.base_vel[1]) < 0.10;
}

SeatAlignment LoadSeatAlignment(const std::string &profile) {
    const auto config = YAML::LoadFile(profile);
    auto read = [&](const char *key) {
        auto window = config[key].as<SeatAlignment::Window>();
        for (size_t i = 0; i < window.size(); ++i) {
            if (!std::isfinite(window[i]) || (i >= 3 && window[i] <= 0))
                throw std::runtime_error("invalid seat alignment window");
        }
        return window;
    };
    return {read("seated"), read("standing"), read("return_from_rl")};
}

namespace {
using Vector = std::vector<double>;

double Smooth(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3 - 2 * u);
}

class SeatState final : public State {
public:
    SeatState(const std::string &path, const SeatAlignment &alignment, bool rise,
        const Vector &lower, const Vector &upper)
        : alignment_(alignment), rise_(rise), lower_(lower), upper_(upper) {
        auto config = YAML::LoadFile(path);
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
    }

    std::string EntryError(const robot_base::RobotData &s) const override {
        if (s.environment != robot_base::RuntimeEnvironment::SIMULATION || s.joint_pos.size() != hold_.size())
            return "seat requires simulated feedback";
        if (Seated(s)) return {};
        if (!rise_ && (Standing(s) || SeatAlignment::Matches(s, alignment_.return_from_rl))) return {};
        return "outside seat alignment window";
    }

    void OnEnter() override {
        start_ = sensor_->time;
        stable_ = progress_ = 0;
        cursor_ = 1;
        recovering_ = !rise_ && Seated(*sensor_);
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
        bool settled = (recovering_ ? elapsed >= 4.7 : t >= frames_.back()[0]) &&
            (rise_ ? Standing(*sensor_) : Seated(*sensor_));
        for (double v : sensor_->joint_vel) settled = settled && std::abs(v) < 0.25;
        stable_ = settled ? stable_ + dt : 0;
    }

    StateName CheckTransition() override {
        if (command_->key == -1) return StateName::POWER_OFF;
        if (command_->key == 1) return StateName::DAMP;
        if (stable_ >= 0.3) {
            if (!rise_ && command_->key == 2) return StateName::ZERO;
            if (rise_ && command_->key == 3) return StateName::RL;
            if (rise_ && command_->key == 4) return StateName::HOME;
        }
        return name;
    }

    robot_base::InteractionStatus CurrentInteractionStatus() const override {
        robot_base::InteractionStatus status;
        status.progress = stable_ >= 0.3 ? 1.0f : static_cast<float>(progress_);
        return status;
    }

    bool ReadyForRl() const override { return rise_ && stable_ >= 0.3; }
    void OnExit() override {}

private:
    bool Seated(const robot_base::RobotData &s) const { return SeatAlignment::Matches(s, alignment_.seated); }
    bool Standing(const robot_base::RobotData &s) const { return SeatAlignment::Matches(s, alignment_.standing); }
    SeatAlignment alignment_;
    bool rise_, recovering_ = false;
    double start_ = 0, stable_ = 0, progress_ = 0;
    size_t cursor_ = 1;
    Vector lower_, upper_, hold_, hold_kp_, hold_kd_, kp_, kd_, initial_;
    std::vector<Vector> frames_;
    ControlOutput previous_;
};
}  // namespace

std::unique_ptr<State> CreateSeatState(const std::string &profile, const SeatAlignment &alignment, bool rise,
        const std::vector<double> &lower, const std::vector<double> &upper) {
    return std::make_unique<SeatState>(profile, alignment, rise, lower, upper);
}
}  // namespace behavior_manager
