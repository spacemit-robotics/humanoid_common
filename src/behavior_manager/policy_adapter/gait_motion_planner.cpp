/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file gait_motion_planner.cpp
 * @brief Select compatible locomotion windows and splice them on the tracker timeline.
 */
#include <cnpy.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "BT_action_planner.h"

namespace behavior_manager {
namespace motion_planner {
namespace {
constexpr int kFrames = 60;  // Lookahead covers the SONIC observation plus replanning time.
constexpr int kFps = 50;
constexpr int kBlend = 10;
constexpr float kStandBlend = .48F;
using Vec = Eigen::Vector3f;
using Quat = Eigen::Quaternionf;

float Yaw(const Quat &q) {
    return std::atan2(2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z()));
}

Quat ReadRotation(const float *q) { return Quat(q[0], q[1], q[2], q[3]).normalized(); }

struct Choice {
    int clip = -1;
    int frame = 0;
};

class GaitPlanner final : public RealtimePlanner {
public:
    explicit GaitPlanner(const PlannerContext &ctx) : joints_(ctx.num_dof), stride_(10 + joints_) {
        const auto yaml = robot_base::YamlFile::Load(ctx.yaml_path);
        const auto file = yaml.Read<std::string>(ctx.config_base + ".gait_library");
        if (!file || file->empty()) throw std::invalid_argument("missing gait_library");
        if (!ctx.standby_joint_pos.empty()) {
            if (ctx.standby_joint_pos.size() != static_cast<size_t>(joints_))
                throw std::invalid_argument("invalid gait standby posture");
            standby_ = Eigen::Map<const Eigen::VectorXf>(ctx.standby_joint_pos.data(), joints_);
        }
        stand_height_ = static_cast<float>(yaml.Read<double>(ctx.config_base + ".stand_height").value_or(0.0));
        durations_.assign(joints_, .24F);
        for (int j : yaml.Read<std::vector<int>>(ctx.config_base + ".arm_joints").value_or(std::vector<int>{})) {
            if (j < 0 || j >= joints_) throw std::invalid_argument("invalid gait arm joint");
            durations_[j] = .78F;
        }
        Load((std::filesystem::path(ctx.robot_dir) / *file).string(), false);
        const auto cycles = yaml.Read<std::string>(ctx.config_base + ".cycle_library");
        if (cycles) Load((std::filesystem::path(ctx.robot_dir) / *cycles).string(), true);
        if (clips_.empty()) throw std::invalid_argument("empty gait library");
    }

private:
    void Load(const std::string &path, bool cyclic) {
        for (const auto &entry : cnpy::npz_load(path)) {
            const auto &a = entry.second;
            const size_t cols = stride_ + (cyclic ? 1 : 0);
            if (a.shape.size() != 2 || a.shape[1] != cols || a.shape[0] < kFrames + (cyclic ? 2 : 0) ||
                a.word_size != sizeof(float) || a.fortran_order)
                throw std::invalid_argument("invalid gait array: " + entry.first);
            const int period = cyclic ? static_cast<int>(a.shape[0]) - kFrames : 0;
            periods_.push_back(period);
            foot_height_gap_.emplace_back();
            clips_.emplace_back();
            auto &clip = clips_.back();
            clip.reserve(a.shape[0] * stride_);
            Vec typical = Vec::Zero();
            const size_t count = cyclic ? static_cast<size_t>(period) : a.shape[0];
            for (size_t f = 0; f < a.shape[0]; ++f) {
                const float *row = a.data<float>() + f * cols;
                if (!Eigen::Map<const Eigen::VectorXf>(row, cols).allFinite() ||
                    std::abs(Eigen::Map<const Eigen::Vector4f>(row + 6).norm() - 1) > .01F)
                    throw std::invalid_argument("invalid gait pose: " + entry.first);
                clip.insert(clip.end(), row, row + stride_);
                if (cyclic) foot_height_gap_.back().push_back(row[stride_]);
                if (f < count) typical += Eigen::Map<const Vec>(row);
            }
            typical_.push_back(typical / static_cast<float>(count));
        }
    }

public:
    void Start(const robot_base::RobotData &r, double time) override {
        if (standby_.size()) home_ = standby_;
        else home_ = Eigen::Map<const Eigen::VectorXd>(r.joint_pos.data(), joints_).cast<float>();
        // Whole-body hardware reports zero for unavailable base position. Blending that
        // zero into mocap height creates a spurious vertical velocity at every start/stop.
        height_ = r.base_pos[2] > 0.0 ? static_cast<float>(r.base_pos[2]) : stand_height_;
        if (!std::isfinite(height_) || height_ <= 0.F)
            throw std::invalid_argument("gait planner needs a positive stand_height without base height");
        heading_ = r.rpy[2];
        last_time_ = time;
        switch_time_ = time;
        phase_start_ = 0;
        position_offset_ = Eigen::VectorXf::Zero(joints_);
        velocity_offset_ = Eigen::VectorXf::Zero(joints_);
        last_command_.setZero();
        source_ = {};
        output_.reset();
        stats_ = {};
        idle_ = false;
        stopped_at_ = -1;
        plant_at_ = -1;
        stop_velocity_.setZero();
    }

    void Update(const PlannerInput &in) override {
        const double elapsed = output_ ? in.time_s - output_->trajectory.start_time_s : 0;
        if (output_ && elapsed < .10) return;
        const auto start = std::chrono::steady_clock::now();
        const int offset = std::clamp(static_cast<int>(std::lround(elapsed * kFps)), 0, kFrames - 1);
        const Vec command = in.stopping ? Vec::Zero() : Vec(in.command.vx, in.command.vy, in.command.wz);
        const float dt = std::clamp(static_cast<float>(in.time_s - last_time_), 0.F, .2F);
        heading_ = std::remainder(heading_ + .5F * (command.z() + last_command_.z()) * dt, 2.F * std::acos(-1.F));
        last_time_ = in.time_s;
        const bool rest = command.norm() < .045F;
        if (!rest) { stopped_at_ = -1; plant_at_ = -1; }
        else if (stopped_at_ < 0) stopped_at_ = in.time_s;
        idle_ = rest && source_.clip < 0 && in.time_s - std::max(stopped_at_, switch_time_) >= .80;
        if (idle_ && output_ && source_.clip < 0) return;

        const auto *old = output_ ? &output_->trajectory : nullptr;
        const float *pose = old ? old->joint_pos.data() + offset * joints_ : home_.data();
        Vec origin = old ? Vec(old->root_pos[offset * 3], old->root_pos[offset * 3 + 1], old->root_pos[offset * 3 + 2])
            : Vec(in.robot.base_pos[0], in.robot.base_pos[1], height_);

        Choice advance = source_;
        if (advance.clip >= 0) {
            advance.frame = phase_start_ + static_cast<int>(std::lround((in.time_s - switch_time_) * kFps));
            if (periods_[advance.clip] > 0) advance.frame %= periods_[advance.clip];
        }
        const bool available = advance.clip >= 0 &&
            advance.frame + kFrames <= static_cast<int>(clips_[advance.clip].size() / stride_);
        if (rest && plant_at_ < 0 && available && periods_[advance.clip]) {
            const auto &gap = foot_height_gap_[advance.clip];
            const auto begin = gap.begin() + advance.frame;
            const auto best = std::min_element(begin, begin + 15);
            plant_at_ = in.time_s + std::distance(begin, best) / static_cast<double>(kFps);
        }
        const bool planting = rest && available && in.time_s + .025 < plant_at_;
        const int cycle = rest ? -1 : PreferredCycle(command);
        const bool following = available && (in.time_s - switch_time_ < .6 ||
            Eigen::Map<const Vec>(Row(advance)).dot(command) >= .35F * command.squaredNorm());
        const bool retain = planting || (available && (cycle >= 0 ? cycle == advance.clip :
            periods_[advance.clip] == 0 && following && (command - selected_command_).norm() < .16F));
        const Choice next = retain ? advance : rest ? Choice{} : Match(command, pose, old ? old->joint_vel.data() +
            offset * joints_ : nullptr, cycle);
        if (!retain && (next.clip >= 0 || source_.clip >= 0)) {
            switch_time_ = in.time_s;
            phase_start_ = next.frame;
            selected_command_ = command;
            if (next.clip < 0 && old) {
                const int prev = std::min(offset, kFrames - 2) * 3;
                stop_velocity_ = (Eigen::Map<const Vec>(old->root_pos.data() + prev + 3) -
                    Eigen::Map<const Vec>(old->root_pos.data() + prev)) * kFps;
            }
            const float *target = next.clip >= 0 ? Row(next) + 10 : home_.data();
            for (int j = 0; j < joints_; ++j) {
                const float old_velocity = old ? old->joint_vel[offset * joints_ + j] : 0.F;
                const float new_velocity = next.clip < 0 ? 0.F : (target[stride_ + j] - target[j]) * kFps;
                position_offset_[j] = pose[j] - target[j];
                velocity_offset_[j] = std::clamp(old_velocity - new_velocity, -6.F, 6.F);
            }
        }
        last_command_ = command;

        auto plan = std::make_shared<PlannerOutput>();
        auto &traj = plan->trajectory;
        traj.fps = kFps;
        traj.num_dof = joints_;
        traj.start_time_s = in.time_s;
        traj.joint_pos.resize(kFrames * joints_);
        traj.joint_vel.resize(kFrames * joints_);
        traj.root_quat.resize(kFrames * 4);
        traj.root_pos.resize(kFrames * 3);
        const float *first = next.clip < 0 ? nullptr : Row(next);
        const Quat align(Eigen::AngleAxisf(heading_ - (first ? Yaw(ReadRotation(first + 6)) : 0), Vec::UnitZ()));
        for (int f = 0; f < kFrames; ++f) {
            const float *row = first ? first + f * stride_ : nullptr;
            const int previous = std::min(offset + f, kFrames - 1);
            const float fraction = std::min(1.F, static_cast<float>(f) / kBlend);
            const float mix = old ? fraction * fraction * (3 - 2 * fraction) : 1.F;
            Vec pos(origin.x(), origin.y(), height_);
            Quat rotation = align;
            if (row) {
                pos = origin + align * (Eigen::Map<const Vec>(row + 3) - Eigen::Map<const Vec>(first + 3));
                pos.z() = row[5];
                const float seconds = static_cast<float>(f) / kFps;
                const float natural_turn = std::remainder(Yaw(ReadRotation(row + 6)) - Yaw(ReadRotation(first + 6)),
                    2.F * std::acos(-1.F));
                const float steering = .90F * (command.z() * seconds - natural_turn);
                rotation = Quat(Eigen::AngleAxisf(steering, Vec::UnitZ())) * align * ReadRotation(row + 6);
            }
            if (!row && old) {
                const auto distance = [](float t) {
                    const float u = std::clamp(t / kStandBlend, 0.F, 1.F);
                    return kStandBlend * (u - .5F * u * u);
                };
                const float elapsed_stop = static_cast<float>(in.time_s - switch_time_);
                pos.head<2>() += stop_velocity_.head<2>() *
                    (distance(elapsed_stop + static_cast<float>(f) / kFps) - distance(elapsed_stop));
            }
            if (mix < 1) {
                pos = (1 - mix) * Eigen::Map<const Vec>(old->root_pos.data() + previous * 3) + mix * pos;
                rotation = ReadRotation(old->root_quat.data() + previous * 4).slerp(mix, rotation);
            }
            Eigen::Map<Vec>(traj.root_pos.data() + 3 * f) = pos;
            std::copy_n(rotation.coeffs().data(), 3, traj.root_quat.data() + 4 * f + 1);
            traj.root_quat[4 * f] = rotation.w();
            for (int j = 0; j < joints_; ++j) {
                const float target = row ? row[10 + j] : home_[j];
                const float duration = row ? durations_[j] : std::max(kStandBlend, durations_[j]);
                const float age = static_cast<float>(in.time_s - switch_time_) + static_cast<float>(f) / kFps;
                const float t = std::clamp(age / duration, 0.F, 1.F);
                const float decay = (1 - t) * (1 - t);
                traj.joint_pos[f * joints_ + j] = target + decay * ((1 + 2 * t) * position_offset_[j] +
                    t * duration * velocity_offset_[j]);
            }
        }
        for (int f = 0; f < kFrames; ++f) {
            const int a = std::max(0, f - 1), b = std::min(kFrames - 1, f + 1);
            for (int j = 0; j < joints_; ++j)
                traj.joint_vel[f * joints_ + j] =
                    (traj.joint_pos[b * joints_ + j] - traj.joint_pos[a * joints_ + j]) * kFps / (b - a);
        }
        source_ = next;
        output_ = std::move(plan);
        ++stats_.plan_count;
        stats_.last_plan_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    }

    std::shared_ptr<const PlannerOutput> Output() override { return output_; }
    bool Idle() const override { return idle_; }
    PlannerStats Stats() const override { return stats_; }

private:
    const float *Row(Choice c) const { return clips_[c.clip].data() + c.frame * stride_; }

    // Use complete, periodic strides for dominant-axis input. Keep the motion-capture library for combinations.
    int PreferredCycle(const Vec &cmd) const {
        Eigen::Index axis;
        const float speed = cmd.cwiseAbs().maxCoeff(&axis);
        Vec residual = cmd;
        residual[axis] = 0;
        if (residual.norm() > .30F * speed) return -1;
        int selected = -1;
        float best = std::numeric_limits<float>::infinity();
        for (size_t i = 0; i < clips_.size(); ++i) {
            if (!periods_[i] || typical_[i][axis] * cmd[axis] <= 0) continue;
            Eigen::Index main_axis;
            typical_[i].cwiseAbs().maxCoeff(&main_axis);
            if (main_axis != axis) continue;
            // Hysteresis near speed-bin boundaries keeps small stick jitter from changing the stride.
            const float cost = std::abs(typical_[i][axis] - cmd[axis]) - (static_cast<int>(i) == source_.clip ? .045F : 0);
            if (cost < best) { best = cost; selected = static_cast<int>(i); }
        }
        return selected;
    }

    Choice Match(const Vec &cmd, const float *pose, const float *velocity, int cycle) const {
        float best = std::numeric_limits<float>::infinity();
        Choice result;
        const auto evaluate = [&](Choice c) {
            const float *r = Row(c);
            Vec delta = (cycle >= 0 ? typical_[c.clip] : Vec(Eigen::Map<const Vec>(r))) - cmd;
            delta.z() *= .80F;
            const Eigen::Vector2f planar = cmd.head<2>();
            float cost = delta.squaredNorm();
            // Near a planted foot, even a forward or turning clip briefly appears to strafe.
            // For lateral demand prefer a clip that travels sideways over several steps.
            if (std::abs(cmd.y()) > 1.5F * std::abs(cmd.x()) && std::abs(cmd.y()) > .08F) {
                const Vec &gait = typical_[c.clip];
                if (gait.y() * cmd.y() <= 0 || std::abs(gait.y()) < std::max(.12F, std::abs(gait.x())))
                    cost += 3.F;
            }
            if (cycle < 0 && planar.norm() > .10F) {
                const Eigen::Vector2f direction = planar.normalized();
                const float transverse = direction.x() * r[1] - direction.y() * r[0];
                const float norm = std::hypot(r[0], r[1]);
                const float alignment = direction.dot(Eigen::Map<const Eigen::Vector2f>(r)) / std::max(.05F, norm);
                cost += 4.F * transverse * transverse + .75F * (1 - std::clamp(alignment, -1.F, 1.F));
            }
            for (int j = 0; j < joints_; ++j) {
                const float d = r[10 + j] - pose[j];
                const float v = velocity ? (r[stride_ + 10 + j] - r[10 + j]) * kFps - velocity[j] : 0.F;
                cost += (1.6F * d * d + .012F * v * v) / joints_;
            }
            if (cost < best) { result = c; best = cost; }
        };
        for (size_t c = 0; c < clips_.size(); ++c) {
            if (cycle >= 0 ? static_cast<int>(c) != cycle : periods_[c] != 0) continue;
            const int end = cycle >= 0 ? periods_[c] - 1 : static_cast<int>(clips_[c].size() / stride_) - kFrames;
            for (int f = 0; f <= end; f += cycle >= 0 ? 1 : 5) evaluate({static_cast<int>(c), f});
        }
        return result;
    }

    int joints_, stride_;
    std::vector<std::vector<float>> clips_;
    std::vector<Vec> typical_;
    Eigen::VectorXf home_, standby_;
    float stand_height_ = 0;
    float height_ = 0;
    Choice source_;
    float heading_ = 0;
    double last_time_ = 0;
    std::vector<int> periods_;
    std::vector<std::vector<float>> foot_height_gap_;
    Vec stop_velocity_ = Vec::Zero();
    double plant_at_ = -1;
    std::vector<float> durations_;
    Eigen::VectorXf position_offset_, velocity_offset_;
    double switch_time_ = 0;
    int phase_start_ = 0;
    Vec last_command_ = Vec::Zero();
    Vec selected_command_ = Vec::Zero();
    double stopped_at_ = -1;
    bool idle_ = false;
    PlannerStats stats_;
    std::shared_ptr<const PlannerOutput> output_;
};

}  // namespace

std::unique_ptr<Planner> CreateGaitPlanner(const PlannerContext &ctx) {
    return std::make_unique<GaitPlanner>(ctx);
}
}  // namespace motion_planner
}  // namespace behavior_manager
