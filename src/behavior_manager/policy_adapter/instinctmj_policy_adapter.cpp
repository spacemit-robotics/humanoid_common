/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file instinctmj_policy_adapter.cpp
 * @brief Assemble the perceptive motion-tracking observation at 50 Hz.
 */
#include "instinctmj_policy_adapter.h"
#include "motion_planner/planner_binding.h"
#include <Eigen/Geometry>
#include <cnpy.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace behavior_manager::policy_adapter {
namespace {
using Matrix = Eigen::Matrix3d;
using Vector = Eigen::Vector3d;

Matrix Orientation(const float *row) {
    return Eigen::Quaterniond(row[61], row[62], row[63], row[64]).normalized().toRotationMatrix();
}

class InstinctMJ final : public PolicyAdapter, private motion_planner::ReferenceSink {
public:
    InstinctMJ(const Config &cfg, const rl_policy::PolicyExecutorConfig &p)
        : handoff_(cfg.instinct), map_(p.action_joint_index), signs_(cfg.instinct.signs),
        scales_(p.action_scale) {
        if (map_.size() != 29 || signs_.size() != 29 || p.rl_default_pos.size() != 29 ||
            p.action_scale.size() != 29)
            throw std::runtime_error("InstinctMJ expects a 29-joint actor and matching mapping");
        const auto &waist = handoff_.waist;
        if (waist.size() != 3 || handoff_.knees.size() != 2 ||
            !std::all_of(waist.begin(), waist.end(), [](int j) { return j >= 0 && j < 29; }) ||
            !std::all_of(handoff_.knees.begin(), handoff_.knees.end(), [](int j) { return j >= 0 && j < 29; }))
            throw std::runtime_error("invalid torso or support joint mapping");
        auto sorted = map_;
        std::sort(sorted.begin(), sorted.end());
        for (int j = 0; j < 29; ++j) {
            if (sorted[j] != j || std::abs(signs_[j]) != 1 || signs_[j] * p.action_scale[j] <= 0)
                throw std::runtime_error("InstinctMJ invalid action mapping");
        }
        for (int j = 0; j < 29; ++j)
            defaults_[j] = signs_[j] * p.rl_default_pos[map_[j]];
        idle_ = cfg.reference_motion_catalog.default_action;
        clips_.emplace(idle_, LoadClip(cfg.reference_file));
        for (const auto &action : cfg.reference_motion_catalog.actions) {
            if (action.name != idle_) clips_.emplace(action.name, LoadClip(action.file));
        }
        SelectClip(idle_);
        if (cfg.planners.Enabled()) {
            const auto &offset = handoff_.waist_offset;
            if (offset.size() != 3 || !std::all_of(offset.begin(), offset.end(),
                    [](double x) { return std::isfinite(x); }))
                throw std::runtime_error("InstinctMJ gait planner requires a 3D waist offset");
            auto planners = cfg.planners;
            // Never freeze a transient landing or a twisted post-action pose as
            // the joystick's new standing reference.
            for (auto &planner : planners.planners)
                planner.context.standby_joint_pos.assign(p.rl_default_pos.begin(), p.rl_default_pos.end());
            planners.prepare_trajectory = [this](const motion_planner::ReferenceTrajectory &trajectory) {
                auto frames = ConvertTrajectory(trajectory);
                return [this, frames = std::move(frames)]() mutable { planned_.swap(frames); };
            };
            motion_planner::ReferenceSink &sink = *this;
            planner_ = std::make_unique<motion_planner::PlannerBinding>(std::move(planners), sink);
        }
    }
private:
    static std::vector<float> LoadClip(const std::string &file) {
        if (file.empty())
            throw std::runtime_error("InstinctMJ requires a reference_file from the adapter, catalog or selected action");
        const auto data = cnpy::npz_load(file, "reference");
        if (data.shape.size() != 2 || data.shape[1] != 65 || data.shape[0] < 2 || data.fortran_order ||
            data.word_size != sizeof(float))
            throw std::runtime_error("InstinctMJ reference must be float32 [T,65] in C order");
        std::vector<float> clip(data.data<float>(), data.data<float>() + data.shape[0] * 65);
        if (!std::all_of(clip.begin(), clip.end(), [](float v) { return std::isfinite(v); }))
            throw std::runtime_error("InstinctMJ reference contains non-finite values");
        return clip;
    }
    void SelectClip(const std::string &name) {
        reference_ = &clips_.at(name);
        frames_ = static_cast<int>(reference_->size() / 65);
        finished_ = false;
        progress_ = 0;
    }
    std::string FollowAction(const std::string &name, double) override {
        if (!clips_.count(name)) return "unknown Instinct reference " + name;
        for (int j = 0; j < 29; ++j) blend_from_[j] = input_[j];
        SelectClip(name);
        entry_ = sample_time_;
        const Matrix start = Orientation(reference_->data());
        heading_ = Eigen::AngleAxisd(torso_heading_ - std::atan2(start(1, 0), start(0, 0)),
            Vector::UnitZ()).toRotationMatrix();
        return {};
    }
    void FollowStandby(double time) override {
        // Re-anchor the first standby frame to the live torso yaw on every return.
        const auto error = FollowAction(idle_, time);
        if (!error.empty()) throw std::runtime_error(error);
    }
    motion_planner::PlaybackState Playback(double) const override {
        return {true, progress_, finished_};
    }
    // Planner samples use the SDK pelvis and joint order. Instinct uses the torso
    // root and traverses the waist in reverse, just like its offline references.
    std::vector<float> ConvertTrajectory(const motion_planner::ReferenceTrajectory &trajectory) const {
        if (trajectory.num_dof != 29 || std::abs(trajectory.fps - 50.0) > 1e-6 ||
            trajectory.frame != motion_planner::ReferenceTrajectory::Frame::WORLD)
            throw std::invalid_argument("InstinctMJ requires a 50 Hz world-frame G1 trajectory");
        std::vector<float> clip(trajectory.FrameCount() * 65);
        const Vector offset(handoff_.waist_offset.data());
        const auto &waist = handoff_.waist;
        for (size_t f = 0; f < trajectory.FrameCount(); ++f) {
            float *row = clip.data() + 65 * f;
            const float *pos = trajectory.joint_pos.data() + 29 * f;
            const float *vel = trajectory.joint_vel.data() + 29 * f;
            for (int j = 0; j < 29; ++j) {
                row[j] = signs_[j] * pos[map_[j]];
                row[29 + j] = signs_[j] * vel[map_[j]];
            }
            const float *q = trajectory.root_quat.data() + 4 * f;
            const Eigen::Quaterniond pelvis(q[0], q[1], q[2], q[3]);
            const auto roll = pelvis.normalized() * Eigen::AngleAxisd(pos[waist[0]], Vector::UnitZ()) *
                Eigen::AngleAxisd(pos[waist[1]], Vector::UnitX());
            const auto torso = roll * Eigen::AngleAxisd(pos[waist[2]], Vector::UnitY());
            Eigen::Map<Eigen::Vector3f>(row + 58) = Eigen::Map<const Eigen::Vector3f>(
                trajectory.root_pos.data() + 3 * f) + (roll * offset).cast<float>();
            row[61] = static_cast<float>(torso.w());
            Eigen::Map<Eigen::Vector3f>(row + 62) = torso.vec().cast<float>();
        }
        return clip;
    }
    std::string FollowTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
            const motion_planner::InstallReference &install, bool finite, bool, double elapsed) override {
        if (finite || !install) return "InstinctMJ expects a prepared realtime trajectory";
        install();
        reference_ = &planned_;
        frames_ = static_cast<int>(trajectory.FrameCount());
        // The planner already blends and aligns in world space. Keep its timeline
        // across updates, including the time spent preparing the reference.
        entry_ = sample_time_ + trajectory.start_time_s - elapsed;
        heading_.setIdentity();
        return {};
    }
public:
    rl_policy::PolicyExecutor &SelectExecutor(const std::array<double, 3> &command,
            rl_policy::PolicyExecutor &primary) override {
        command_ = {static_cast<float>(command[0]), static_cast<float>(command[1]), static_cast<float>(command[2])};
        return primary;
    }
    void HandlePlannerRequest(const robot_base::PlannerRequest &request) override {
        if (planner_) planner_->SetRequest(request);
    }
    const robot_base::PlannerStatus *PlannerStatus() const override {
        return planner_ ? &planner_->Status() : nullptr;
    }
    void OnInferenceStopped() override { if (planner_) planner_->Suspend(); }
    void PreparePolicySwitch(bool requested, double) override {
        switching_ = requested;
        if (planner_ && requested) planner_->RequestRelease();
    }
    const char *Type() const override { return "instinctmj"; }
    void Reset(const robot_base::RobotData &) override {
        if (planner_) planner_->Reset();
        SelectClip(idle_);
        heading_.setIdentity();
        command_ = {};
        switching_ = false;
        previous_.fill(0);
        first_ = true;
        finished_ = upright_ = false;
        progress_ = 0;
        upright_since_ = -1.0;
    }
    void ResetForHandoff(const robot_base::RobotData &robot,
            const std::vector<double> &targets) override {
        Reset(robot);
        if (targets.size() != map_.size())
            throw std::runtime_error("InstinctMJ handoff target count mismatch");
        for (size_t i = 0; i < map_.size(); ++i) {
            const double physical_default = signs_[i] * defaults_[i];
            const double action = (targets[map_[i]] - physical_default) / scales_[i];
            if (!std::isfinite(action))
                throw std::runtime_error("InstinctMJ invalid handoff target");
            previous_[i] = static_cast<float>(action);
        }
    }
    bool CanCancelPlayback() const override { return upright_; }
    bool PlaybackFinished() const override { return finished_; }
    bool ReadyForPolicySwitch() const override { return upright_ && (!planner_ || !planner_->Engaged()); }
    robot_base::InteractionStatus GetInteractionStatus() const override {
        robot_base::InteractionStatus status;
        status.progress = progress_;
        return status;
    }

    void PrepareInputs(const robot_base::RobotData &r, double elapsed,
        rl_policy::PolicyExecutor &p) override {
        if (r.joint_pos.size() != 29 || r.joint_vel.size() != 29 || !std::isfinite(elapsed))
            throw std::runtime_error("InstinctMJ invalid robot state or time");
        const Matrix rz = Eigen::AngleAxisd(r.joint_pos[handoff_.waist[0]], Vector::UnitZ()).toRotationMatrix();
        const Matrix rx = Eigen::AngleAxisd(r.joint_pos[handoff_.waist[1]], Vector::UnitX()).toRotationMatrix();
        const Matrix waist = rz * rx * Eigen::AngleAxisd(r.joint_pos[handoff_.waist[2]], Vector::UnitY());
        const Eigen::Quaterniond pelvis(r.base_quat[0], r.base_quat[1], r.base_quat[2], r.base_quat[3]);
        if (!pelvis.coeffs().allFinite() || pelvis.norm() < 1e-8)
            throw std::runtime_error("InstinctMJ invalid pelvis quaternion");
        const Matrix torso = pelvis.normalized().toRotationMatrix() * waist;
        // Express the yaw, roll and pitch axes in the pelvis frame before rotating
        // the sum into the torso frame used by the training model.
        const Vector gyro =
            waist.transpose() *
            (Vector(r.gyro[0], r.gyro[1], r.gyro[2]) + Vector::UnitZ() * r.joint_vel[handoff_.waist[0]] +
                rz * Vector::UnitX() * r.joint_vel[handoff_.waist[1]] + rz * rx * Vector::UnitY() * r.joint_vel[handoff_.waist[2]]);
        sample_time_ = r.time;
        torso_heading_ = std::atan2(torso(1, 0), torso(0, 0));
        if (first_) {
            entry_ = r.time;
            if (planner_) {
                FollowStandby(elapsed);
            } else {
                // A route marker points along the initial pelvis, even when the
                // motion starts with a twisted torso. Align once at handoff.
                const float *start = reference_->data();
                std::array<double, 29> joints{};
                for (int j = 0; j < 29; ++j) joints[map_[j]] = signs_[j] * start[j];
                const auto &idx = handoff_.waist;
                const Matrix start_waist = (Eigen::AngleAxisd(joints[idx[0]], Vector::UnitZ()) *
                    Eigen::AngleAxisd(joints[idx[1]], Vector::UnitX()) *
                    Eigen::AngleAxisd(joints[idx[2]], Vector::UnitY())).toRotationMatrix();
                const Matrix start_pelvis = Orientation(start) * start_waist.transpose();
                const Matrix current_pelvis = pelvis.normalized().toRotationMatrix();
                heading_ = Eigen::AngleAxisd(std::atan2(current_pelvis(1, 0), current_pelvis(0, 0)) -
                    std::atan2(start_pelvis(1, 0), start_pelvis(0, 0)), Vector::UnitZ()).toRotationMatrix();
            }
        }
        if (planner_) planner_->Step(r, command_, elapsed, switching_);
        const int frame = std::clamp(static_cast<int>(std::lround((r.time - entry_) * 50)), 0, frames_ - 1);
        finished_ = frame == frames_ - 1;
        progress_ = static_cast<float>(frame) / (frames_ - 1);
        const bool supported = std::abs(r.rpy[0]) < handoff_.tilt && std::abs(r.rpy[1]) < handoff_.tilt &&
            r.joint_pos[handoff_.knees[0]] < handoff_.knee && r.joint_pos[handoff_.knees[1]] < handoff_.knee &&
            r.base_pos[2] > handoff_.height && Vector(r.gyro.data()).norm() < handoff_.gyro;
        if (!supported) upright_since_ = -1;
        else if (upright_since_ < 0) upright_since_ = r.time;
        upright_ = upright_since_ >= 0 && r.time - upright_since_ >= handoff_.settle;
        if (!planner_ && finished_ && !upright_ && r.time - entry_ > (frames_ - 1) * .02 + handoff_.timeout)
            throw std::runtime_error("reference finished without recovering upright support");
        const float *current = reference_->data() + 65 * frame;
        const Matrix local = Orientation(current).transpose();
        for (int k = 0; k < 10; ++k) {
            const int index = frame + 5 * k;
            // The simulator continues after a clip. Extend its last pose with
            // zero velocity for the 0.9 s lookahead until the next handoff.
            const float *row = reference_->data() + 65 * std::min(index, frames_ - 1);
            for (int j = 0; j < 29; ++j) {
                input_[29 * k + j] = row[j] - defaults_[j];
                input_[290 + 29 * k + j] = index < frames_ ? row[29 + j] : 0.f;
            }
            const Vector offset =
                local * Vector(row[58] - current[58], row[59] - current[59], row[60] - current[60]);
            const Matrix rel = torso.transpose() * heading_ * Orientation(row);
            for (int j = 0; j < 3; ++j) {
                input_[580 + 3 * k + j] = offset[j];
                input_[610 + 6 * k + j] = rel(j, 0);
                input_[613 + 6 * k + j] = rel(j, 2);
            }
        }
        if (planner_ && reference_ != &planned_) {
            // Only blend joint targets at the clip boundary. Future frames
            // outside the transition already point into the incoming motion.
            for (int k = 0; k < 10; ++k) {
                const float mix = std::clamp(static_cast<float>((r.time - entry_ + .1 * k) / .20), 0.f, 1.f);
                for (int j = 0; j < 29; ++j)
                    input_[29 * k + j] = (1 - mix) * blend_from_[j] + mix * input_[29 * k + j];
            }
        }
        std::array<float, 93> terms;
        for (int j = 0; j < 3; ++j) {
            terms[j] = -torso(2, j);
            terms[3 + j] = gyro[j];
        }
        for (int j = 0; j < 29; ++j) {
            terms[6 + j] = signs_[j] * r.joint_pos[map_[j]] - defaults_[j];
            terms[35 + j] = signs_[j] * r.joint_vel[map_[j]];
            terms[64 + j] = previous_[j];
        }
        int offset = 0;
        for (int n : {3, 3, 29, 29, 29}) {
            auto h = input_.begin() + 670 + 8 * offset;
            if (first_) {
                for (int k = 0; k < 7; ++k)
                    std::copy_n(terms.begin() + offset, n, h + k * n);
            } else {
                std::move(h + n, h + 8 * n, h);
            }
            std::copy_n(terms.begin() + offset, n, h + 7 * n);
            offset += n;
        }
        first_ = false;
        p.SetCustomArray("instinct_goal", input_.data(), 670);
        p.SetCustomArray("instinct_history", input_.data() + 670, 744);
    }
    void OnAction(std::vector<double> &action) override {
        if (action.size() != 29)
            throw std::runtime_error("InstinctMJ expected 29 actions");
        std::copy(action.begin(), action.end(), previous_.begin());
    }

private:
    Config::InstinctConfig handoff_;
    float progress_ = 0;
    bool upright_ = false;
    double upright_since_ = -1.0;
    std::vector<int> map_;
    std::vector<float> signs_;
    std::map<std::string, std::vector<float>> clips_;
    const std::vector<float> *reference_ = nullptr;
    std::string idle_;
    std::vector<float> planned_;
    std::unique_ptr<motion_planner::PlannerBinding> planner_;
    motion_planner::MotionCommand command_;
    Matrix heading_ = Matrix::Identity();
    double torso_heading_ = 0, sample_time_ = 0;
    std::array<float, 29> blend_from_{};
    bool switching_ = false;
    std::vector<double> scales_;
    std::array<float, 29> defaults_{}, previous_{};
    std::array<float, 1414> input_{};
    int frames_ = 0;
    double entry_ = 0;
    bool first_ = true, finished_ = false;
};
} // namespace

std::unique_ptr<PolicyAdapter> CreateInstinctMJPolicyAdapter(const Config &cfg,
    const rl_policy::PolicyExecutorConfig &policy) {
    return std::make_unique<InstinctMJ>(cfg, policy);
}
} // namespace behavior_manager::policy_adapter
