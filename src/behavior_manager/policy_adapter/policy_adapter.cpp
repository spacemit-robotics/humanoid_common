/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file policy_adapter.cpp
 * @brief MJLab、ProtoMotions、SONIC 和 SuperMimic 策略输入适配
 */

#include "policy_adapter.h"
#include "perceptive_policy_adapter.h"
#include "instinctmj_policy_adapter.h"

#include "joint_trajectory_policy_adapter.h"
#include "stance_motion_policy_adapter.h"
#include "history_actor_policy_adapter.h"
#include "bfm_zero_policy_adapter.h"
#include "reference_encoder.h"
#include "motion_planner/reference/latent.h"
#include "motion_planner/reference/smpl_window.h"
#include "motion_planner/planner_binding.h"
#include "planner_catalog.h"
#include "runtime_logger.h"

#include <cnpy.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace behavior_manager {
namespace policy_adapter {
namespace {

namespace fs = std::filesystem;

struct PlaybackSample {
    int frame0 = 0;
    int frame1 = 0;
    float alpha = 0.0F;
    bool hold_last_frame = false;
};

fs::path ResolvePath(const std::string &robot_dir, const std::string &path) {
    fs::path resolved(path);
    if (!resolved.is_absolute()) {
        resolved = fs::path(robot_dir) / resolved;
    }
    return fs::weakly_canonical(resolved);
}

PlaybackSample SamplePlayback(double elapsed_s,
    int num_frames,
    double motion_fps,
    double playback_speed,
    bool loop,
    double loop_pause) {
    if (num_frames <= 0) {
        throw std::runtime_error("[policy_adapter] 参考动作没有帧");
    }
    if (motion_fps <= 0.0 || playback_speed <= 0.0) {
        throw std::runtime_error("[policy_adapter] fps 和 playback_speed 必须大于 0");
    }
    if (loop_pause < 0.0) {
        throw std::runtime_error("[policy_adapter] loop_pause 不能小于 0");
    }

    const double frame_dt = 1.0 / motion_fps;
    const double duration = num_frames * frame_dt;
    const double active_wall_duration = duration / playback_speed;
    double cycle_elapsed = std::max(elapsed_s, 0.0);
    bool hold_last_frame = false;
    if (loop) {
        const double cycle_duration = active_wall_duration + loop_pause;
        cycle_elapsed = std::fmod(cycle_elapsed, cycle_duration);
        hold_last_frame = cycle_elapsed >= active_wall_duration;
    } else {
        hold_last_frame = cycle_elapsed >= active_wall_duration;
    }

    const double motion_time = hold_last_frame
        ? duration
        : std::clamp(cycle_elapsed * playback_speed, 0.0, duration);
    const double frame_position =
        std::min(motion_time / frame_dt, num_frames - 1.0);
    PlaybackSample sample;
    sample.frame0 = static_cast<int>(std::floor(frame_position));
    sample.frame1 = std::min(sample.frame0 + 1, num_frames - 1);
    sample.alpha = static_cast<float>(frame_position - sample.frame0);
    sample.hold_last_frame = hold_last_frame;
    return sample;
}

PlaybackSample SamplePlayback(double elapsed_s,
    int num_frames,
    const Config &config) {
    return SamplePlayback(elapsed_s, num_frames, config.motion_fps,
        config.playback_speed, config.loop, config.loop_pause);
}

// A live handoff finishes the current cycle and holds its final reference.
// Once the last frame is reached, keep it even if the request is cancelled.
// Resuming the old wall clock would otherwise jump into a later loop cycle.
class ReferenceHandoff {
public:
    void Reset() { requested_ = ready_ = finished_ = holding_ = false; }

    void Request(bool requested, double elapsed, int frames, const Config &config) {
        if (requested && !requested_) {
            const double duration = frames / (config.motion_fps * config.playback_speed);
            const double cycle = duration + config.loop_pause;
            end_ = config.loop
                ? std::floor(std::max(0.0, elapsed) / cycle) * cycle + duration : duration;
        }
        requested_ = requested;
    }

    PlaybackSample Sample(double elapsed, int frames, const Config &config, bool waiting = false) {
        PlaybackSample sample;
        if (!waiting) {
            holding_ = holding_ || (requested_ && elapsed >= end_);
            if (holding_) {
                sample = SamplePlayback(frames / (config.motion_fps * config.playback_speed),
                    frames, config.motion_fps, config.playback_speed, false, 0.0);
            } else {
                sample = SamplePlayback(elapsed, frames, config);
            }
        }
        ready_ = waiting || sample.hold_last_frame;
        finished_ = !waiting && !config.loop && sample.hold_last_frame;
        return sample;
    }

    bool Ready() const { return ready_; }
    bool Finished() const { return finished_; }

private:
    bool requested_ = false;
    bool ready_ = false;
    bool finished_ = false;
    bool holding_ = false;
    double end_ = 0.0;
};

Eigen::Quaternionf RobotQuaternion(const robot_base::RobotData &robot) {
    Eigen::Quaternionf quat(static_cast<float>(robot.base_quat[0]),
                            static_cast<float>(robot.base_quat[1]),
                            static_cast<float>(robot.base_quat[2]),
                            static_cast<float>(robot.base_quat[3]));
    if (quat.norm() < 1.0e-6F) {
        return Eigen::Quaternionf::Identity();
    }
    return quat.normalized();
}

float QuaternionYaw(const Eigen::Quaternionf &quat) {
    const float w = quat.w();
    const float x = quat.x();
    const float y = quat.y();
    const float z = quat.z();
    return std::atan2(2.0F * (w * z + x * y),
        1.0F - 2.0F * (y * y + z * z));
}

Eigen::Quaternionf YawQuaternion(float yaw) {
    return Eigen::Quaternionf(
        Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()));
}

Eigen::Quaternionf AnchorQuaternion(
    const robot_base::RobotData &robot,
    const std::vector<int> &waist_joint_indices) {
    Eigen::Quaternionf anchor = RobotQuaternion(robot);
    if (waist_joint_indices.size() != 3) {
        return anchor;
    }
    auto joint_at = [&](int index) -> float {
        if (index < 0 ||
            static_cast<std::size_t>(index) >= robot.joint_pos.size()) {
            return 0.0F;
        }
        return static_cast<float>(robot.joint_pos[index]);
    };
    anchor *= Eigen::Quaternionf(Eigen::AngleAxisf(
        joint_at(waist_joint_indices[0]), Eigen::Vector3f::UnitZ()));
    anchor *= Eigen::Quaternionf(Eigen::AngleAxisf(
        joint_at(waist_joint_indices[1]), Eigen::Vector3f::UnitX()));
    anchor *= Eigen::Quaternionf(Eigen::AngleAxisf(
        joint_at(waist_joint_indices[2]), Eigen::Vector3f::UnitY()));
    return anchor.normalized();
}

void AppendQuaternionXyzw(
    const Eigen::Quaternionf &quat, std::vector<float> &output) {
    output.push_back(quat.x());
    output.push_back(quat.y());
    output.push_back(quat.z());
    output.push_back(quat.w());
}

void AppendZeros(int count, std::vector<float> &output) {
    output.insert(output.end(), count, 0.0F);
}

double SmoothStep01(double value) {
    const double x = std::clamp(value, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

constexpr std::size_t kFrames = 10;
constexpr double kPeriod = 0.02;
constexpr double kPi = 3.14159265358979323846;

void Require(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(std::string("[supermimic] ") + message);
}

float CheckedFloat(double value) {
    Require(std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max(),
        "input must be finite and representable as float");
    return static_cast<float>(value);
}

YAML::Node AtPath(YAML::Node node, const std::string &path) {
    std::istringstream parts(path);
    std::string part;
    while (std::getline(parts, part, '.')) {
        Require(node.IsMap(), "invalid adapter configuration path");
        node.reset(node[part]);
    }
    return node;
}

class SupermimicPolicyAdapter final : public PolicyAdapter, private motion_planner::ReferenceSink {
public:
    SupermimicPolicyAdapter(const Config &config,
        const rl_policy::PolicyExecutorConfig &policy)
        : config_(config), defaults_(policy.rl_default_pos), joints_(defaults_.size()) {
        Require(joints_ > 0 && joints_ <= 1024 && policy.action_joint_index.size() == joints_ &&
            policy.action_scale.size() == joints_, "expected a complete canonical joint mapping");
        for (std::size_t joint = 0; joint < joints_; ++joint) {
            Require(policy.action_joint_index[joint] == static_cast<int>(joint),
                "this contract requires canonical joint order");
            CheckedFloat(defaults_[joint]);
            Require(CheckedFloat(policy.action_scale[joint]) > 0.0F,
                "action scales must be positive");
        }
        Require(policy.action_blend_ratio == 1.0 && policy.clip_actions.empty() &&
            policy.clip_observations.empty(), "clipping or blending changes the model contract");
        Require(policy.obs_segments.size() == 1 && policy.obs_segments[0].mode.empty() &&
            policy.obs_segments[0].length == 0 && policy.obs_segments[0].terms ==
                std::vector<std::string>{"supermimic_obs"}, "expected a single custom observation");
        const auto dimension = policy.custom_array_dims.find("supermimic_obs");
        Require(dimension != policy.custom_array_dims.end() &&
            dimension->second == static_cast<int>((3 * joints_ + 6) * kFrames) &&
            policy.strict_obs_dim_check, "invalid observation history dimensions");
        Require(policy.model_io.inputs.size() == 2, "expected two decoder inputs");
        bool observation = false;
        bool goal = false;
        for (const auto &input : policy.model_io.inputs) {
            if (input.name == "obs_hist" &&
                input.source == rl_policy::ModelInputSource::OBSERVATION &&
                input.observation_offset <= 0) {
                observation = true;
            } else if (input.name == (config.encoder.Enabled() ? "z" : "goal") &&
                input.source == rl_policy::ModelInputSource::EXTERNAL &&
                input.key == (config.encoder.Enabled() ? "supermimic_latent" : "supermimic_goal")) {
                goal = true;
            }
        }
        Require(observation && goal, "incorrect model input bindings");
        int action_outputs = 0;
        for (const auto &output : policy.model_io.outputs) {
            if (output.target == rl_policy::ModelOutputTarget::ACTION) {
                Require(output.name == "actions", "incorrect action output name");
                ++action_outputs;
            }
        }
        Require(action_outputs == 1, "expected exactly one actions output");

        previous_action_.resize(joints_, 0.0F);
        sample_.resize(3 * joints_ + 6, 0.0F);
        history_.resize(sample_.size() * kFrames, 0.0F);
        goal_.resize((2 * joints_ + 10) * kFrames, 0.0F);
        if (config.encoder.Enabled()) {
            encoder_ = std::make_unique<ReferenceEncoder>(config.encoder, goal_.size(),
                "goal", "z", "supermimic_encoder");
        }
        for (auto *frame : {&frame_, &target_, &transition_source_, &cancel_frame_}) {
            frame->joint_pos.resize(joints_);
            frame->joint_vel.resize(joints_);
        }
        if (config_.reference_motion_catalog.Enabled()) {
            LoadCatalog();
        } else if (config_.reference_file.empty()) {
            const float height = CheckedFloat(config.supermimic.reference_height);
            Require(height > 0.0F, "reference_height must be positive");
            Require(!config_.manual_start, "manual start requires a reference_file");
            for (std::size_t frame = 0; frame < kFrames; ++frame) {
                const std::size_t start = frame * (2 * joints_ + 10);
                goal_[start + 2 * joints_ + 2] = -1.0F;
                goal_[start + 2 * joints_ + 9] = height;
            }
            // A static standing reference never changes, including across RL re-entry.
            if (encoder_) encoder_->Encode(goal_);
        } else {
            ReferenceMotionConfig reference;
            reference.file = config_.reference_file;
            reference.motion_fps = config_.motion_fps;
            reference.playback_speed = config_.playback_speed;
            reference.loop = config_.loop;
            reference.loop_pause = config_.loop_pause;
            reference_ = LoadReference(reference);
        }
        if (config_.planners.Enabled()) {
            Require(interactive_, "planners need a catalog that provides the standby reference");
            Require(config_.planners.planners.front().context.num_dof == static_cast<int>(joints_),
                "planner trajectories use the robot joint order, which must be the policy joint order");
            // Holds explicit planner trajectories; not selectable as a catalog action.
            planner_clip_ = clips_.size();
            clips_.emplace_back();
            // The conversion to the private base is only accessible inside the class.
            config_.planners.prepare_trajectory =
                [target = &clips_[planner_clip_].frames](const motion_planner::ReferenceTrajectory &trajectory) {
                    std::vector<ReferenceFrame> frames;
                    ConvertTrajectory(trajectory, &frames);
                    return [target, frames = std::move(frames)]() mutable { target->swap(frames); };
                };
            motion_planner::ReferenceSink &sink = *this;
            planner_ = std::make_unique<motion_planner::PlannerBinding>(config_.planners, sink);
        }
    }

    const char *Type() const override { return "supermimic"; }

    void RequestInferenceTermination() override {
        if (encoder_) encoder_->RequestInferenceTermination();
    }

    rl_policy::PolicyExecutor &SelectExecutor(const std::array<double, 3> &command,
        rl_policy::PolicyExecutor &primary) override {
        latest_command_.vx = static_cast<float>(command[0]);
        latest_command_.vy = static_cast<float>(command[1]);
        latest_command_.wz = static_cast<float>(command[2]);
        return primary;
    }

    void OnInferenceStopped() override {
        if (planner_) planner_->Suspend();
    }

    bool ReadyForPolicySwitch() const override {
        // A planner hands its reference back to standby before the policy leaves.
        if (PlannerEngaged()) return false;
        if (interactive_) {
            return !transition_active_ && (!playback_active_ || status_.phase == Phase::FINISHED);
        }
        return reference_.empty() || handoff_.Ready();
    }
    bool PlaybackFinished() const override {
        return interactive_ ? playback_active_ && status_.phase == Phase::FINISHED : handoff_.Finished();
    }

    void PreparePolicySwitch(bool requested, double elapsed_s) override {
        switch_requested_ = requested;
        if (planner_ && requested) planner_->RequestRelease();
        if (interactive_) {
            // Return to the default reference before another policy takes over. A planner
            // returns its own reference; that crossfade is left to finish.
            UpdateInteractionStatus(elapsed_s);
            if (requested && !canceling_ && !PlannerEngaged() &&
                (playback_active_ || transition_active_)) {
                BeginTransition(default_clip_, elapsed_s, false, true);
            }
        } else if (!reference_.empty()) {
            handoff_.Request(requested, elapsed_s - playback_start_elapsed_,
                static_cast<int>(reference_.size()), config_);
        }
    }

    bool StartPlayback(double elapsed_s) override {
        if (!config_.manual_start || playback_started_ ||
            !std::isfinite(elapsed_s) || elapsed_s < 0.0) return false;
        playback_started_ = true;
        playback_start_elapsed_ = elapsed_s;
        return true;
    }

    void Reset(const robot_base::RobotData &robot) override {
        (void)robot;
        seeded_ = false;
        if (encoder_) encoder_->ClearInferenceTermination();
        std::fill(previous_action_.begin(), previous_action_.end(), 0.0F);
        handoff_.Reset();
        playback_started_ = !config_.manual_start;
        playback_start_elapsed_ = 0.0;
        active_clip_ = default_clip_;
        playback_active_ = false;
        transition_active_ = false;
        canceling_ = false;
        cancel_follows_playback_ = false;
        transition_start_elapsed_ = 0.0;
        transition_duration_ = 0.0;
        last_request_sequence_ = 0;
        status_ = {};
        latest_command_ = {};
        switch_requested_ = false;
        planner_owned_ = false;
        planner_continuous_ = false;
        planner_transition_ = false;
        if (planner_) planner_->Reset();
    }

    void PrepareInputs(const robot_base::RobotData &robot, double elapsed_s,
        rl_policy::PolicyExecutor &policy) override {
        Require(std::isfinite(elapsed_s) && elapsed_s >= 0.0, "invalid elapsed time");
        Require(policy.ObsDim() == static_cast<int>(history_.size()) &&
            policy.ActionDim() == static_cast<int>(joints_), "incompatible model dimensions");
        Require(robot.joint_pos.size() == joints_ && robot.joint_vel.size() == joints_,
            "incompatible sensor joint dimensions");
        // Validate the complete sample before advancing persistent history.
        for (std::size_t joint = 0; joint < joints_; ++joint) {
            sample_[joint] = CheckedFloat(robot.joint_pos[joint] - defaults_[joint]);
            sample_[joints_ + joint] = CheckedFloat(robot.joint_vel[joint]);
        }
        for (int axis = 0; axis < 3; ++axis)
            sample_[2 * joints_ + axis] = CheckedFloat(robot.gyro[axis]);
        for (double component : robot.base_quat) CheckedFloat(component);
        Eigen::Quaterniond orientation(robot.base_quat[0], robot.base_quat[1],
            robot.base_quat[2], robot.base_quat[3]);
        Require(std::abs(orientation.norm() - 1.0) <= 0.01, "invalid unit quaternion");
        orientation.normalize();
        const Eigen::Vector3d gravity = orientation.conjugate() * -Eigen::Vector3d::UnitZ();
        for (int axis = 0; axis < 3; ++axis)
            sample_[2 * joints_ + 3 + axis] = CheckedFloat(gravity[axis]);
        std::copy(previous_action_.begin(), previous_action_.end(),
            sample_.begin() + 2 * joints_ + 6);

        if (planner_) {
            UpdateInteractionStatus(elapsed_s);
            planner_->Step(robot, latest_command_, elapsed_s, switch_requested_ || ActionBusy());
        }
        PrepareGoal(elapsed_s);
        // Model bindings validate the goal size before history is mutated.
        if (encoder_ && (interactive_ || !reference_.empty())) encoder_->Encode(goal_);
        const auto &input = encoder_ ? encoder_->Latent() : goal_;
        policy.SetModelInput(encoder_ ? "supermimic_latent" : "supermimic_goal", input.data(), input.size());
        const std::array<std::size_t, 5> widths = {joints_, joints_, 3, 3, joints_};
        std::size_t offset = 0;
        for (const std::size_t width : widths) {
            auto begin = history_.begin() + offset * kFrames;
            if (seeded_) std::rotate(begin, begin + width, begin + width * kFrames);
            const std::size_t first = seeded_ ? kFrames - 1 : 0;
            for (std::size_t frame = first; frame < kFrames; ++frame)
                std::copy_n(sample_.begin() + offset, width, begin + frame * width);
            offset += width;
        }
        seeded_ = true;
        policy.SetCustomArray("supermimic_obs", history_.data(), static_cast<int>(history_.size()));
    }

    void OnAction(std::vector<double> &action) override {
        Require(action.size() == joints_, "invalid raw action dimensions");
        for (double value : action) CheckedFloat(value);
        std::transform(action.begin(), action.end(), previous_action_.begin(),
            [](double value) { return static_cast<float>(value); });
    }

    // Catalog actions replace the reference in place; history and the last action are kept.
    void HandleInteractionRequest(const robot_base::InteractionRequest &request,
        double elapsed_s) override {
        using Operation = robot_base::InteractionRequest::Operation;
        if (!interactive_ || request.operation == Operation::NONE || request.sequence == 0 ||
            request.sequence <= last_request_sequence_) return;
        last_request_sequence_ = request.sequence;
        UpdateInteractionStatus(elapsed_s);
        status_.sequence = request.sequence;
        if (PlannerEngaged()) {
            // The planner owns the reference until it is stopped.
            status_.request_accepted = false;
            status_.phase = Phase::REJECTED;
            status_.progress = 0.0F;
            if (request.operation != Operation::CANCEL) {
                status_.action = request.action;
            } else if (status_.action.empty()) {
                status_.action = "cancel";
            }
            return;
        }
        const bool busy = ActionBusy();
        if (request.operation == Operation::CANCEL) {
            status_.request_accepted = busy;
            if (!busy) {
                status_.phase = Phase::REJECTED;
                status_.progress = 0.0F;
                if (status_.action.empty()) status_.action = "cancel";
                return;
            }
            if (!canceling_) BeginTransition(default_clip_, elapsed_s, false, true);
            return;
        }
        const auto clip = clips_by_name_.find(request.action);
        status_.request_accepted = !busy && clip != clips_by_name_.end();
        if (busy) return;
        status_.progress = 0.0F;
        status_.action = request.action;
        if (clip == clips_by_name_.end()) {
            status_.phase = Phase::REJECTED;
            return;
        }
        BeginTransition(clip->second, elapsed_s, true, false);
    }

    robot_base::InteractionStatus GetInteractionStatus() const override { return status_; }

    void HandlePlannerRequest(const robot_base::PlannerRequest &request) override {
        if (planner_) planner_->SetRequest(request);
    }

    const robot_base::PlannerStatus *PlannerStatus() const override {
        return planner_ ? &planner_->Status() : nullptr;
    }

private:
    using Phase = robot_base::InteractionStatus::Phase;

    struct ReferenceFrame {
        std::vector<float> joint_pos;
        std::vector<float> joint_vel;
        Eigen::Quaternionf orientation;
        Eigen::Vector3f linear_velocity;
        Eigen::Vector3f angular_velocity;
        float height = 0.0F;
    };

    // One goal frame: absolute joint targets, root-frame gravity and angular velocity,
    // heading-frame linear velocity and root height.
    struct GoalFrame {
        std::vector<double> joint_pos;
        std::vector<double> joint_vel;
        Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
        Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
        Eigen::Vector3d linear_velocity = Eigen::Vector3d::Zero();
        double height = 0.0;
    };

    struct Clip {
        ReferenceMotionConfig config;
        std::vector<ReferenceFrame> frames;
    };

    bool ActionBusy() const {
        return status_.phase == Phase::BLEND_IN || status_.phase == Phase::PLAYING ||
            status_.phase == Phase::HOLDING || status_.phase == Phase::BLEND_OUT;
    }

    bool PlannerEngaged() const { return planner_ && planner_->Engaged(); }

    // ==================== motion_planner::ReferenceSink ====================

    std::string FollowAction(const std::string &action, double elapsed_s) override {
        const auto clip = clips_by_name_.find(action);
        if (clip == clips_by_name_.end()) return "action " + action + " is not in the catalog";
        TakePlannerReference();
        planner_continuous_ = false;
        SwitchReference(clip->second, elapsed_s, true, false);
        planner_transition_ = true;
        return {};
    }

    std::string FollowTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
        const motion_planner::InstallReference &install,
        bool finite,
        bool replace,
        double elapsed_s) override {
        if (!replace) {
            TakePlannerReference();
            // Freezes the current goal as the crossfade source; the planner clip may then change.
            SwitchReference(planner_clip_, elapsed_s, true, false);
            planner_transition_ = true;
        }
        Clip &clip = clips_[planner_clip_];
        install();
        clip.config.motion_fps = trajectory.fps;
        clip.config.playback_speed = 1.0;
        clip.config.loop = false;
        clip.config.loop_pause = 0.0;
        planner_continuous_ = !finite;
        // A continuous trajectory is sampled on the RL time axis it was planned on.
        if (!finite) playback_start_elapsed_ = trajectory.start_time_s;
        return {};
    }

    void FollowStandby(double elapsed_s) override {
        planner_owned_ = false;
        // The planner reference keeps playing underneath the fade, like a cancelled action.
        SwitchReference(default_clip_, elapsed_s, false, true);
        planner_continuous_ = false;
        planner_transition_ = true;
    }

    // Progress of the action or finite trajectory the planner selected.
    motion_planner::PlaybackState Playback(double elapsed_s) const override {
        motion_planner::PlaybackState state;
        const Clip &clip = clips_[active_clip_];
        const double active = clip.frames.size() /
            (clip.config.motion_fps * clip.config.playback_speed);
        double elapsed = playback_active_ ? std::max(0.0, elapsed_s - playback_start_elapsed_) : 0.0;
        if (clip.config.loop) {
            elapsed = std::fmod(elapsed, active + clip.config.loop_pause);
        } else {
            state.finished = elapsed >= active;
        }
        state.progress = active <= 0.0
            ? 1.0F : static_cast<float>(std::clamp(elapsed / active, 0.0, 1.0));
        return state;
    }

    // The interaction status describes catalog actions started by the operator;
    // it is cleared when the planner first takes the reference.
    void TakePlannerReference() {
        if (planner_owned_) return;
        planner_owned_ = true;
        status_.phase = Phase::IDLE;
        status_.progress = 0.0F;
        status_.action.clear();
    }

    static void ConvertTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
            std::vector<ReferenceFrame> *converted) {
        const std::size_t frames = trajectory.FrameCount();
        const float fps = static_cast<float>(trajectory.fps);
        const auto position = [&](std::size_t frame) {
            return Eigen::Map<const Eigen::Vector3f>(&trajectory.root_pos[frame * 3]);
        };
        const auto orientation = [&](std::size_t frame) {
            const float *quat = &trajectory.root_quat[frame * 4];
            return Eigen::Quaternionf(quat[0], quat[1], quat[2], quat[3]).normalized();
        };
        converted->resize(frames);
        bool finite = std::isfinite(fps);
        for (std::size_t frame = 0; frame < frames; ++frame) {
            ReferenceFrame &out = (*converted)[frame];
            const auto count = static_cast<std::ptrdiff_t>(trajectory.num_dof);
            const auto joint = static_cast<std::ptrdiff_t>(frame) * count;
            out.joint_pos.assign(trajectory.joint_pos.begin() + joint,
                trajectory.joint_pos.begin() + joint + count);
            out.joint_vel.assign(trajectory.joint_vel.begin() + joint,
                trajectory.joint_vel.begin() + joint + count);
            out.orientation = orientation(frame);
            out.height = trajectory.root_pos[frame * 3 + 2];
            // Forward difference; the last frame repeats the previous interval.
            const std::size_t from = frame + 1 < frames ? frame : frame - 1;
            out.linear_velocity = (position(from + 1) - position(from)) * fps;
            Eigen::Quaternionf delta = orientation(from + 1) * orientation(from).conjugate();
            if (delta.w() < 0.0F) delta.coeffs() = -delta.coeffs();
            const Eigen::AngleAxisf rotation(delta);
            out.angular_velocity = rotation.axis() * (rotation.angle() * fps);
            finite = finite && out.linear_velocity.allFinite() && out.angular_velocity.allFinite() &&
                out.orientation.coeffs().allFinite();
        }
        if (!finite) throw std::runtime_error("root velocities derived from the trajectory are not finite");
    }

    std::vector<ReferenceFrame> LoadReference(const ReferenceMotionConfig &reference) const {
        Require(std::isfinite(reference.motion_fps) && reference.motion_fps > 0.0 &&
            std::isfinite(reference.playback_speed) && reference.playback_speed > 0.0 &&
            std::isfinite(reference.loop_pause) && reference.loop_pause >= 0.0,
            "invalid reference playback timing");
        const auto positions = cnpy::npz_load(reference.file, "joint_pos");
        const auto velocities = cnpy::npz_load(reference.file, "joint_vel");
        const auto body_positions = cnpy::npz_load(reference.file, "body_pos_w");
        const auto orientations = cnpy::npz_load(reference.file, "body_quat_w");
        const auto linear = cnpy::npz_load(reference.file, "body_lin_vel_w");
        const auto angular = cnpy::npz_load(reference.file, "body_ang_vel_w");
        for (const auto *array : {&positions, &velocities, &body_positions,
                &orientations, &linear, &angular}) {
            Require(array->word_size == sizeof(float) && !array->fortran_order,
                "reference arrays must be C-order float32");
        }
        Require(positions.shape.size() == 2 && positions.shape[0] > 0 &&
            positions.shape[0] <= static_cast<std::size_t>(std::numeric_limits<int>::max()) &&
            positions.shape[1] == joints_ && velocities.shape == positions.shape,
            "joint_pos and joint_vel must have shape [T, policy joints]");
        const std::size_t frames = positions.shape[0];
        Require(body_positions.shape.size() == 3 && body_positions.shape[0] == frames &&
            body_positions.shape[2] == 3 && linear.shape == body_positions.shape &&
            angular.shape == body_positions.shape,
            "body position and velocities must have matching shapes [T, B, 3]");
        const std::size_t bodies = body_positions.shape[1];
        Require(orientations.shape == std::vector<std::size_t>{frames, bodies, 4},
            "body_quat_w must have shape [T, B, 4]");
        Require(config_.anchor_body_index >= 0 &&
            static_cast<std::size_t>(config_.anchor_body_index) < bodies,
            "anchor_body_index must select the reference root body");
        std::vector<ReferenceFrame> motion(frames);
        for (std::size_t frame = 0; frame < frames; ++frame) {
            auto &out = motion[frame];
            out.joint_pos.resize(joints_);
            out.joint_vel.resize(joints_);
            for (std::size_t joint = 0; joint < joints_; ++joint) {
                out.joint_pos[joint] = CheckedFloat(positions.data<float>()[frame * joints_ + joint]);
                out.joint_vel[joint] = CheckedFloat(velocities.data<float>()[frame * joints_ + joint]);
            }
            const std::size_t body = frame * bodies + config_.anchor_body_index;
            const float *q = orientations.data<float>() + body * 4;
            for (int axis = 0; axis < 4; ++axis) CheckedFloat(q[axis]);
            out.orientation = Eigen::Quaternionf(q[0], q[1], q[2], q[3]);
            Require(std::abs(out.orientation.norm() - 1.0F) <= 0.01F,
                "reference root quaternion must be unit length (wxyz)");
            out.orientation.normalize();
            out.height = CheckedFloat(body_positions.data<float>()[body * 3 + 2]);
            for (int axis = 0; axis < 3; ++axis) {
                out.linear_velocity[axis] = CheckedFloat(linear.data<float>()[body * 3 + axis]);
                out.angular_velocity[axis] = CheckedFloat(angular.data<float>()[body * 3 + axis]);
            }
        }
        return motion;
    }

    void LoadCatalog() {
        const auto &catalog = config_.reference_motion_catalog;
        Require(!config_.manual_start, "catalog actions start on interaction requests");
        Require(std::isfinite(catalog.transition_duration) && catalog.transition_duration >= 0.0,
            "transition_duration must be finite and non-negative");
        for (const auto &action : catalog.actions) {
            Require(!action.name.empty() && clips_by_name_.count(action.name) == 0,
                "catalog action names must be non-empty and unique");
            Require(!action.cancel_transition_duration ||
                (std::isfinite(*action.cancel_transition_duration) &&
                    *action.cancel_transition_duration >= 0.0),
                "cancel_transition_duration must be finite and non-negative");
            clips_by_name_.emplace(action.name, clips_.size());
            clips_.push_back({action, LoadReference(action)});
        }
        const auto standby = clips_by_name_.find(catalog.default_action);
        Require(standby != clips_by_name_.end(), "default_action must name a catalog action");
        default_clip_ = active_clip_ = standby->second;
        interactive_ = true;
    }

    // Reference at a fractional frame; rates are scaled by the playback speed.
    void Interpolate(const std::vector<ReferenceFrame> &frames, double position, double speed,
        GoalFrame &out) const {
        const std::size_t first = static_cast<std::size_t>(std::floor(position));
        const std::size_t second = std::min(first + 1, frames.size() - 1);
        const float alpha = static_cast<float>(position - first);
        const auto &a = frames[first];
        const auto &b = frames[second];
        for (std::size_t joint = 0; joint < joints_; ++joint) {
            out.joint_pos[joint] = (1.0 - alpha) * a.joint_pos[joint] + alpha * b.joint_pos[joint];
            out.joint_vel[joint] = speed *
                ((1.0 - alpha) * a.joint_vel[joint] + alpha * b.joint_vel[joint]);
        }
        const auto orientation = a.orientation.slerp(alpha, b.orientation).normalized();
        const Eigen::Vector3f gravity = orientation.conjugate() * -Eigen::Vector3f::UnitZ();
        const Eigen::Vector3f gyro = orientation.conjugate() *
            ((1.0F - alpha) * a.angular_velocity + alpha * b.angular_velocity);
        const Eigen::Vector3f velocity = YawQuaternion(QuaternionYaw(orientation)).conjugate() *
            ((1.0F - alpha) * a.linear_velocity + alpha * b.linear_velocity);
        out.gravity = gravity.cast<double>();
        out.angular_velocity = speed * gyro.cast<double>();
        out.linear_velocity = speed * velocity.cast<double>();
        out.height = (1.0F - alpha) * a.height + alpha * b.height;
    }

    // A playing action continues underneath its fade-out, retaining its position/velocity
    // relationship instead of freezing a moving limb before returning to standby.
    void Blend(const GoalFrame &to, double phase, GoalFrame &out) const {
        const auto &from = cancel_follows_playback_ ? cancel_frame_ : transition_source_;
        const double duration = transition_duration_;
        const double u = std::clamp(phase, 0.0, 1.0);
        const double weight = 0.5 - 0.5 * std::cos(kPi * u);
        const double rate = 0.5 * kPi * std::sin(kPi * u) / duration;
        for (std::size_t joint = 0; joint < joints_; ++joint) {
            const double delta = to.joint_pos[joint] - from.joint_pos[joint];
            out.joint_pos[joint] = from.joint_pos[joint] + weight * delta;
            out.joint_vel[joint] = rate * delta + weight * to.joint_vel[joint] +
                (cancel_follows_playback_ ? (1.0 - weight) * from.joint_vel[joint] : 0.0);
        }
        const Eigen::Vector3d gravity = from.gravity + weight * (to.gravity - from.gravity);
        out.gravity = gravity.norm() > 1.0e-9 ? gravity.normalized() : to.gravity;
        out.angular_velocity = (1.0 - weight) * from.angular_velocity + weight * to.angular_velocity;
        out.linear_velocity = (1.0 - weight) * from.linear_velocity + weight * to.linear_velocity;
        out.height = from.height + weight * (to.height - from.height);
    }

    void PlaybackFrame(const Clip &clip, double time, double origin, GoalFrame &out) const {
        const auto sample = SamplePlayback(origin,
            static_cast<int>(clip.frames.size()), clip.config.motion_fps,
            clip.config.playback_speed, clip.config.loop, clip.config.loop_pause);
        const double speed = sample.hold_last_frame ? 0.0 : clip.config.playback_speed;
        const double position = std::min(sample.frame0 + static_cast<double>(sample.alpha) +
            (time - origin) * clip.config.motion_fps * speed, clip.frames.size() - 1.0);
        Interpolate(clip.frames, position, speed, out);
    }

    // Catalog reference at a wall time: transition, playback, or the held first frame.
    void CatalogFrame(double time, GoalFrame &out, double horizon_origin = -1.0) {
        const Clip &clip = clips_[active_clip_];
        const double duration = transition_duration_;
        if (transition_active_ && time < transition_start_elapsed_ + duration) {
            if (cancel_follows_playback_) {
                const double origin = horizon_origin < 0.0 ? time : horizon_origin;
                PlaybackFrame(clips_[cancel_source_clip_], time - cancel_playback_start_elapsed_,
                    origin - cancel_playback_start_elapsed_, cancel_frame_);
            }
            if (planner_continuous_ && active_clip_ == planner_clip_) {
                // A continuous planner trajectory keeps its own time axis while it is blended in.
                const double origin = horizon_origin < 0.0 ? time : horizon_origin;
                PlaybackFrame(clip, time - playback_start_elapsed_,
                    origin - playback_start_elapsed_, target_);
            } else {
                Interpolate(clip.frames, 0.0,
                    playback_active_ ? clip.config.playback_speed : 0.0, target_);
            }
            Blend(target_, (time - transition_start_elapsed_) / duration, out);
        } else if (!playback_active_) {
            Interpolate(clip.frames, 0.0, 0.0, out);
        } else {
            const double origin = horizon_origin < 0.0 ? time :
                std::max(horizon_origin, playback_start_elapsed_);
            PlaybackFrame(clip, time - playback_start_elapsed_, origin - playback_start_elapsed_, out);
        }
    }

    // Crossfades from the current goal to the first frame of a clip; when canceling, the
    // reference that was playing continues underneath the fade. Leaves the interaction
    // status alone; BeginTransition adds it for catalog actions.
    void SwitchReference(std::size_t clip, double elapsed_s, bool start_playback, bool canceling) {
        CatalogFrame(elapsed_s, frame_);
        transition_source_ = frame_;
        cancel_follows_playback_ = canceling && playback_active_ && !transition_active_;
        cancel_source_clip_ = active_clip_;
        cancel_playback_start_elapsed_ = playback_start_elapsed_;
        const double duration = canceling ? clips_[active_clip_].config.cancel_transition_duration
            .value_or(config_.reference_motion_catalog.transition_duration) :
            config_.reference_motion_catalog.transition_duration;
        transition_duration_ = duration;
        active_clip_ = clip;
        transition_start_elapsed_ = elapsed_s;
        playback_start_elapsed_ = elapsed_s + duration;
        transition_active_ = duration > 0.0;
        playback_active_ = start_playback;
        canceling_ = canceling;
        planner_transition_ = false;
        if (!transition_active_ && canceling_) {
            playback_active_ = false;
            canceling_ = false;
        }
    }

    void BeginTransition(std::size_t clip, double elapsed_s, bool start_playback, bool canceling) {
        SwitchReference(clip, elapsed_s, start_playback, canceling);
        status_.phase = canceling ? Phase::BLEND_OUT :
            (transition_active_ ? Phase::BLEND_IN : Phase::PLAYING);
        if (!transition_active_ && canceling) {
            status_.phase = Phase::FINISHED;
            status_.progress = 1.0F;
        }
    }

    void UpdateInteractionStatus(double elapsed_s) {
        if (transition_active_) {
            // Transitions started by a planner do not belong to an operator action.
            if (!planner_transition_) status_.progress = 0.0F;
            if (elapsed_s < transition_start_elapsed_ + transition_duration_) return;
            transition_active_ = false;
            if (canceling_) {
                canceling_ = false;
                playback_active_ = false;
                if (planner_transition_) return;
                status_.phase = Phase::FINISHED;
                status_.progress = 1.0F;
                return;
            }
            if (!planner_transition_) status_.phase = Phase::PLAYING;
        }
        // Planner references report their progress through the planner status.
        if (!playback_active_ || planner_owned_) return;
        const auto &clip = clips_[active_clip_];
        const double active = clip.frames.size() /
            (clip.config.motion_fps * clip.config.playback_speed);
        const double elapsed = std::max(0.0, elapsed_s - playback_start_elapsed_);
        double progress = elapsed;
        if (clip.config.loop) {
            progress = std::fmod(elapsed, active + clip.config.loop_pause);
            status_.phase = progress >= active ? Phase::HOLDING : Phase::PLAYING;
        } else {
            status_.phase = elapsed >= active ? Phase::FINISHED : Phase::PLAYING;
        }
        status_.progress = static_cast<float>(std::clamp(progress / active, 0.0, 1.0));
    }

    void WriteGoal(std::size_t future, const GoalFrame &frame) {
        float *out = goal_.data() + future * (2 * joints_ + 10);
        for (std::size_t joint = 0; joint < joints_; ++joint) {
            out[joint] = CheckedFloat(frame.joint_pos[joint] - defaults_[joint]);
            out[joints_ + joint] = CheckedFloat(frame.joint_vel[joint]);
        }
        for (int axis = 0; axis < 3; ++axis) {
            out[2 * joints_ + axis] = CheckedFloat(frame.gravity[axis]);
            out[2 * joints_ + 3 + axis] = CheckedFloat(frame.angular_velocity[axis]);
            out[2 * joints_ + 6 + axis] = CheckedFloat(frame.linear_velocity[axis]);
        }
        out[2 * joints_ + 9] = CheckedFloat(frame.height);
    }

    void PrepareGoal(double elapsed_s) {
        if (interactive_) {
            UpdateInteractionStatus(elapsed_s);
            for (std::size_t future = 0; future < kFrames; ++future) {
                CatalogFrame(elapsed_s + (future + 1) * kPeriod, frame_, elapsed_s);
                WriteGoal(future, frame_);
            }
            return;
        }
        if (reference_.empty()) return;
        const bool waiting = !playback_started_;
        const auto sample = handoff_.Sample(elapsed_s - playback_start_elapsed_,
            static_cast<int>(reference_.size()), config_, waiting);
        const bool held = waiting || sample.hold_last_frame;
        const double speed = held ? 0.0 : config_.playback_speed;
        for (std::size_t future = 0; future < kFrames; ++future) {
            // The first goal is one policy step ahead; held references do not advance.
            const double position = std::min(sample.frame0 + static_cast<double>(sample.alpha) +
                (future + 1) * kPeriod * config_.motion_fps * speed, reference_.size() - 1.0);
            Interpolate(reference_, position, speed, frame_);
            WriteGoal(future, frame_);
        }
    }

    Config config_;
    std::vector<double> defaults_;
    const std::size_t joints_;
    std::vector<float> previous_action_;
    std::vector<float> sample_;
    std::vector<float> history_;
    std::vector<float> goal_;
    std::unique_ptr<ReferenceEncoder> encoder_;
    bool seeded_ = false;
    std::vector<ReferenceFrame> reference_;
    ReferenceHandoff handoff_;
    bool playback_started_ = true;
    double playback_start_elapsed_ = 0.0;
    std::vector<Clip> clips_;
    std::unordered_map<std::string, std::size_t> clips_by_name_;
    std::size_t default_clip_ = 0;
    std::size_t active_clip_ = 0;
    bool interactive_ = false;
    bool playback_active_ = false;
    bool transition_active_ = false;
    bool canceling_ = false;
    bool cancel_follows_playback_ = false;
    std::size_t cancel_source_clip_ = 0;
    double cancel_playback_start_elapsed_ = 0.0;
    double transition_start_elapsed_ = 0.0;
    double transition_duration_ = 0.0;
    uint64_t last_request_sequence_ = 0;
    robot_base::InteractionStatus status_;
    GoalFrame frame_;
    GoalFrame target_;
    GoalFrame transition_source_;
    GoalFrame cancel_frame_;
    motion_planner::MotionCommand latest_command_;
    bool switch_requested_ = false;
    std::unique_ptr<motion_planner::PlannerBinding> planner_;
    std::size_t planner_clip_ = 0;                // Extra clip filled from planner trajectories.
    bool planner_owned_ = false;       // The active clip was selected by the planner.
    bool planner_continuous_ = false;  // Following a realtime trajectory on the RL time axis.
    bool planner_transition_ = false;  // The active transition was started by the planner.
};

Config::SupermimicConfig LoadSupermimicConfig(
    const std::string &yaml_path, const std::string &base) {
    const YAML::Node root = YAML::LoadFile(yaml_path);
    const YAML::Node adapter = AtPath(root, base);
    Config::SupermimicConfig settings;
    if (!adapter["reference_file"] && !adapter["catalog"]) {
        settings.reference_height = adapter["reference_height"].as<double>();
        Require(CheckedFloat(settings.reference_height) > 0.0F,
            "reference_height must be a finite positive float");
    }
    const double period = root["rl_policy"]["rl_dt"].as<double>();
    Require(std::isfinite(period) && std::abs(period - kPeriod) < 1.0e-9,
        "this model requires rl_dt = 0.02 (50 Hz)");
    const YAML::Node policy = AtPath(root, base.substr(0, base.rfind('.')));
    Require(policy["infer_decimation"].as<int>() == 1,
        "this model requires infer_decimation = 1");
    return settings;
}

class MjlabPolicyAdapter final : public PolicyAdapter {
public:
    MjlabPolicyAdapter(const Config &config,
        const rl_policy::PolicyExecutorConfig &policy_config)
        : config_(config) {
        LoadReference();
        ConfigureReferenceAction(policy_config);
    }

    const char *Type() const override { return "mjlab"; }

    robot_base::InteractionStatus GetInteractionStatus() const override {
        // The action catalog supplies the request identity and playback phase.
        robot_base::InteractionStatus status;
        status.progress = playback_progress_;
        return status;
    }

    bool ReadyForPolicySwitch() const override { return handoff_.Ready(); }
    bool PlaybackFinished() const override { return handoff_.Finished(); }
    void PreparePolicySwitch(bool requested, double elapsed_s) override {
        handoff_.Request(requested, elapsed_s - playback_start_elapsed_, num_frames_, config_);
    }

    void Reset(const robot_base::RobotData &robot) override {
        handoff_.Reset();
        reference_sample_ready_ = false;
        playback_start_elapsed_ = 0.0;
        playback_started_ = !config_.manual_start;
        playback_progress_ = 0.0F;
        heading_offset_ = Eigen::Quaternionf::Identity();
        if (config_.anchor_yaw_align) {
            const Eigen::Quaternionf robot_anchor =
                AnchorQuaternion(robot, config_.anchor_waist_joint_indices);
            heading_offset_ = YawQuaternion(QuaternionYaw(robot_anchor)) *
                YawQuaternion(QuaternionYaw(reference_quat_[0])).conjugate();
            heading_offset_.normalize();
        }
        origin_offset_.setZero();
        if (config_.anchor_xy_align) {
            const Eigen::Vector3f first = heading_offset_ * reference_pos_[0];
            origin_offset_.x() = static_cast<float>(robot.base_pos[0]) - first.x();
            origin_offset_.y() = static_cast<float>(robot.base_pos[1]) - first.y();
        }
    }

    bool StartPlayback(double elapsed_s) override {
        if (!config_.manual_start || playback_started_ ||
            !std::isfinite(elapsed_s) || elapsed_s < 0.0) {
            return false;
        }
        playback_start_elapsed_ = elapsed_s;
        playback_started_ = true;
        return true;
    }

    void PrepareInputs(const robot_base::RobotData &robot,
        double elapsed_s,
        rl_policy::PolicyExecutor &policy) override {
        const bool waiting = config_.manual_start && !playback_started_;
        const PlaybackSample sample = handoff_.Sample(
            elapsed_s - playback_start_elapsed_, num_frames_, config_, waiting);
        playback_progress_ = waiting ? 0.0F : sample.hold_last_frame ? 1.0F :
            std::clamp((sample.frame0 + sample.alpha) / std::max(1, num_frames_ - 1), 0.0F, 1.0F);
        const Eigen::VectorXf &pos0 = reference_joint_pos_[sample.frame0];
        const Eigen::VectorXf &pos1 = reference_joint_pos_[sample.frame1];
        const Eigen::VectorXf &vel0 = reference_joint_vel_[sample.frame0];
        const Eigen::VectorXf &vel1 = reference_joint_vel_[sample.frame1];

        for (int joint = 0; joint < joint_dim_; ++joint) {
            motion_command_[joint] =
                (1.0F - sample.alpha) * pos0[joint] +
                sample.alpha * pos1[joint];
            motion_command_[joint_dim_ + joint] = (waiting || sample.hold_last_frame)
                ? 0.0F
                : static_cast<float>(config_.playback_speed) *
                    ((1.0F - sample.alpha) * vel0[joint] +
                    sample.alpha * vel1[joint]);
        }

        const Eigen::Quaternionf robot_anchor =
            AnchorQuaternion(robot, config_.anchor_waist_joint_indices);
        const Eigen::Vector3f robot_anchor_pos(
            static_cast<float>(robot.base_pos[0]),
            static_cast<float>(robot.base_pos[1]),
            static_cast<float>(robot.base_pos[2]));
        Eigen::Vector3f reference_pos =
            (1.0F - sample.alpha) * reference_pos_[sample.frame0] +
            sample.alpha * reference_pos_[sample.frame1];
        Eigen::Quaternionf reference_quat = reference_quat_[sample.frame0]
            .slerp(sample.alpha, reference_quat_[sample.frame1])
            .normalized();
        reference_pos = heading_offset_ * reference_pos + origin_offset_;
        reference_quat = (heading_offset_ * reference_quat).normalized();

        const Eigen::Vector3f position_body = robot_anchor.conjugate() *
            (reference_pos - robot_anchor_pos);
        anchor_pos_body_ = {
            position_body.x(), position_body.y(), position_body.z()};

        const Eigen::Matrix3f rotation =
            (robot_anchor.conjugate() * reference_quat)
                .normalized()
                .toRotationMatrix();
        anchor_ori_body_ = {
            rotation(0, 0), rotation(0, 1),
            rotation(1, 0), rotation(1, 1),
            rotation(2, 0), rotation(2, 1)};

        policy.SetCustomArray("motion_command", motion_command_.data(),
            static_cast<int>(motion_command_.size()));
        policy.SetCustomArray("motion_anchor_pos_b", anchor_pos_body_.data(), 3);
        policy.SetCustomArray("motion_anchor_ori_b", anchor_ori_body_.data(), 6);
        reference_sample_ready_ = true;
    }

    void OnAction(std::vector<double> &action) override {
        if (reference_action_bindings_.empty()) {
            return;
        }
        if (!reference_sample_ready_) {
            throw std::runtime_error(
                "[policy_adapter] MJLab 参考 action 尚未采样");
        }
        if (action.size() != static_cast<std::size_t>(action_dim_)) {
            throw std::runtime_error(
                "[policy_adapter] MJLab action 维度错误: 实际=" +
                std::to_string(action.size()) + ", 期望=" +
                std::to_string(action_dim_));
        }

        for (const auto &binding : reference_action_bindings_) {
            const double raw_action = action[binding.action_index];
            if (!std::isfinite(raw_action)) {
                throw std::runtime_error(
                    "[policy_adapter] MJLab action 包含非有限值");
            }
            const double residual = std::clamp(raw_action,
                -config_.reference_action.residual_clip,
                config_.reference_action.residual_clip) *
                config_.reference_action.residual_scale;
            const double reference =
                static_cast<double>(motion_command_[binding.joint_index]);
            const double target = reference + residual;
            action[binding.action_index] =
                (target - binding.default_position) / binding.action_scale;
        }
    }

private:
    struct ReferenceActionBinding {
        int action_index = 0;
        int joint_index = 0;
        double action_scale = 1.0;
        double default_position = 0.0;
    };

    void ConfigureReferenceAction(
        const rl_policy::PolicyExecutorConfig &policy_config) {
        if (!config_.reference_action.Enabled()) {
            return;
        }
        if (!std::isfinite(config_.reference_action.residual_scale) ||
            config_.reference_action.residual_scale < 0.0) {
            throw std::runtime_error(
                "[policy_adapter] reference_action.residual_scale "
                "必须为非负有限值");
        }
        if (!std::isfinite(config_.reference_action.residual_clip) ||
            config_.reference_action.residual_clip <= 0.0) {
            throw std::runtime_error(
                "[policy_adapter] reference_action.residual_clip "
                "必须为正有限值");
        }

        const int robot_dof =
            static_cast<int>(policy_config.rl_default_pos.size());
        if (robot_dof <= 0) {
            throw std::runtime_error(
                "[policy_adapter] reference_action 需要非空 rl_default_pos");
        }
        action_dim_ = policy_config.action_joint_index.empty()
            ? robot_dof
            : static_cast<int>(policy_config.action_joint_index.size());
        if (policy_config.action_scale.empty() ||
            (policy_config.action_scale.size() != 1 &&
                policy_config.action_scale.size() !=
                    static_cast<std::size_t>(action_dim_))) {
            throw std::runtime_error(
                "[policy_adapter] reference_action 的 action_scale "
                "维度必须为 1 或 action 维度");
        }

        std::vector<bool> used_actions(action_dim_, false);
        for (const int joint_index :
                config_.reference_action.joint_indices) {
            if (joint_index < 0 || joint_index >= robot_dof ||
                joint_index >= joint_dim_) {
                throw std::runtime_error(
                    "[policy_adapter] reference_action.joint_indices "
                    "越界: " + std::to_string(joint_index));
            }

            int action_index = joint_index;
            if (!policy_config.action_joint_index.empty()) {
                const auto position = std::find(
                    policy_config.action_joint_index.begin(),
                    policy_config.action_joint_index.end(), joint_index);
                if (position == policy_config.action_joint_index.end()) {
                    throw std::runtime_error(
                        "[policy_adapter] reference_action 关节未被模型 "
                        "action_joint_index 控制: " +
                        std::to_string(joint_index));
                }
                action_index = static_cast<int>(std::distance(
                    policy_config.action_joint_index.begin(), position));
            }
            if (used_actions[action_index]) {
                throw std::runtime_error(
                    "[policy_adapter] reference_action.joint_indices 重复: " +
                    std::to_string(joint_index));
            }
            used_actions[action_index] = true;

            const double action_scale =
                policy_config.action_scale.size() == 1
                    ? policy_config.action_scale[0]
                    : policy_config.action_scale[action_index];
            if (!std::isfinite(action_scale) ||
                std::abs(action_scale) <= 1.0e-12) {
                throw std::runtime_error(
                    "[policy_adapter] reference_action 对应的 "
                    "action_scale 必须为非零有限值");
            }
            const double default_position =
                policy_config.rl_default_pos[joint_index];
            if (!std::isfinite(default_position)) {
                throw std::runtime_error(
                    "[policy_adapter] reference_action 对应的 "
                    "rl_default_pos 必须为有限值");
            }
            reference_action_bindings_.push_back({
                action_index,
                joint_index,
                action_scale,
                default_position,
            });
        }
    }

    void LoadReference() {
        std::cout << "[policy_adapter] 加载 MJLab NPZ: "
            << config_.reference_file << std::endl;
        const auto joint_pos =
            cnpy::npz_load(config_.reference_file, "joint_pos");
        const auto joint_vel =
            cnpy::npz_load(config_.reference_file, "joint_vel");
        const auto body_pos =
            cnpy::npz_load(config_.reference_file, "body_pos_w");
        const auto body_quat =
            cnpy::npz_load(config_.reference_file, "body_quat_w");

        auto require = [](bool condition, const std::string &message) {
            if (!condition) {
                throw std::runtime_error(
                    "[policy_adapter] MJLab NPZ 非法: " + message);
            }
        };
        require(joint_pos.shape.size() == 2,
                "joint_pos 应为 [T,N]");
        require(joint_vel.shape == joint_pos.shape,
                "joint_vel 与 joint_pos 维度不一致");
        require(body_pos.shape.size() == 3 && body_pos.shape[2] == 3,
                "body_pos_w 应为 [T,B,3]");
        require(body_quat.shape.size() == 3 && body_quat.shape[2] == 4,
                "body_quat_w 应为 [T,B,4]");
        require(body_pos.shape[0] == joint_pos.shape[0] &&
                    body_quat.shape[0] == joint_pos.shape[0],
                "body 与 joint 帧数不一致");
        require(joint_pos.word_size == sizeof(float) &&
                    joint_vel.word_size == sizeof(float) &&
                    body_pos.word_size == sizeof(float) &&
                    body_quat.word_size == sizeof(float),
                "运行时数组必须为 float32");

        num_frames_ = static_cast<int>(joint_pos.shape[0]);
        joint_dim_ = static_cast<int>(joint_pos.shape[1]);
        const int body_count = static_cast<int>(body_pos.shape[1]);
        require(num_frames_ > 0 && joint_dim_ > 0,
                "帧数和关节数必须大于 0");
        require(config_.anchor_body_index >= 0 &&
                    config_.anchor_body_index < body_count &&
                    config_.anchor_body_index <
                        static_cast<int>(body_quat.shape[1]),
                "anchor_body_index 越界");

        const std::size_t body_pos_stride =
            body_pos.shape[1] * body_pos.shape[2];
        const std::size_t body_quat_stride =
            body_quat.shape[1] * body_quat.shape[2];
        reference_joint_pos_.reserve(num_frames_);
        reference_joint_vel_.reserve(num_frames_);
        reference_pos_.reserve(num_frames_);
        reference_quat_.reserve(num_frames_);
        for (int frame = 0; frame < num_frames_; ++frame) {
            Eigen::VectorXf position(joint_dim_);
            Eigen::VectorXf velocity(joint_dim_);
            for (int joint = 0; joint < joint_dim_; ++joint) {
                position[joint] =
                    joint_pos.data<float>()[frame * joint_dim_ + joint];
                velocity[joint] =
                    joint_vel.data<float>()[frame * joint_dim_ + joint];
            }
            reference_joint_pos_.push_back(std::move(position));
            reference_joint_vel_.push_back(std::move(velocity));

            const float *position_data = body_pos.data<float>() +
                frame * body_pos_stride + config_.anchor_body_index * 3;
            reference_pos_.emplace_back(
                position_data[0], position_data[1], position_data[2]);

            const float *quat_data = body_quat.data<float>() +
                frame * body_quat_stride + config_.anchor_body_index * 4;
            reference_quat_.emplace_back(
                Eigen::Quaternionf(quat_data[0], quat_data[1],
                    quat_data[2], quat_data[3])
                    .normalized());
        }
        motion_command_.assign(joint_dim_ * 2, 0.0F);
        std::cout << "[policy_adapter] MJLab: " << num_frames_
            << " 帧, " << joint_dim_ << " 关节, speed="
            << config_.playback_speed << "x, reference_action="
            << config_.reference_action.joint_indices.size()
            << " 关节" << std::endl;
    }

    Config config_;
    int num_frames_ = 0;
    int joint_dim_ = 0;
    std::vector<Eigen::VectorXf> reference_joint_pos_;
    std::vector<Eigen::VectorXf> reference_joint_vel_;
    std::vector<Eigen::Vector3f> reference_pos_;
    std::vector<Eigen::Quaternionf> reference_quat_;
    Eigen::Quaternionf heading_offset_ = Eigen::Quaternionf::Identity();
    Eigen::Vector3f origin_offset_ = Eigen::Vector3f::Zero();
    std::vector<float> motion_command_;
    std::array<float, 3> anchor_pos_body_ = {};
    std::array<float, 6> anchor_ori_body_ = {};
    int action_dim_ = 0;
    bool reference_sample_ready_ = false;
    ReferenceHandoff handoff_;
    bool playback_started_ = true;
    float playback_progress_ = 0.0F;
    double playback_start_elapsed_ = 0.0;
    std::vector<ReferenceActionBinding> reference_action_bindings_;
};

struct ProtomotionsFrame {
    Eigen::Quaternionf anchor_quat = Eigen::Quaternionf::Identity();
    std::vector<float> dof_pos;
    std::vector<float> dof_vel;
};

std::vector<double> ParseCsvRow(const std::string &line) {
    std::vector<double> values;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) {
        const double value = std::stod(field);
        if (!std::isfinite(value)) {
            throw std::runtime_error(
                "[policy_adapter] 参考 CSV 包含非有限值");
        }
        values.push_back(value);
    }
    return values;
}

Eigen::Quaternionf MakeXyzwQuaternion(
    const std::vector<double> &values, int offset) {
    Eigen::Quaternionf quat(static_cast<float>(values[offset + 3]),
                            static_cast<float>(values[offset]),
                            static_cast<float>(values[offset + 1]),
                            static_cast<float>(values[offset + 2]));
    if (quat.norm() < 1.0e-6F) {
        throw std::runtime_error("[policy_adapter] 参考 CSV 包含零四元数");
    }
    quat.normalize();
    if (quat.w() < 0.0F) {
        quat.coeffs() *= -1.0F;
    }
    return quat;
}

class ProtomotionsPolicyAdapter final : public PolicyAdapter {
public:
    ProtomotionsPolicyAdapter(
        const Config &config,
        const rl_policy::PolicyExecutorConfig &policy_config)
        : config_(config), policy_config_(policy_config) {
        ValidateConfig();
        LoadReference();
    }

    const char *Type() const override { return "protomotions"; }

    bool ReadyForPolicySwitch() const override { return handoff_.Ready(); }
    bool PlaybackFinished() const override { return handoff_.Finished(); }
    void PreparePolicySwitch(bool requested, double elapsed_s) override {
        handoff_.Request(requested, elapsed_s, static_cast<int>(motion_.size()), config_);
    }

    void Reset(const robot_base::RobotData &robot) override {
        handoff_.Reset();
        const Eigen::Quaternionf robot_heading_source =
            ProtomotionsAnchorQuaternion(robot);
        heading_offset_ = YawQuaternion(
            QuaternionYaw(robot_heading_source) -
            QuaternionYaw(motion_[0].anchor_quat));
        heading_offset_.normalize();
    }

    void PrepareInputs(const robot_base::RobotData &robot,
        double elapsed_s,
        rl_policy::PolicyExecutor &policy) override {
        const PlaybackSample sample = handoff_.Sample(
            elapsed_s, static_cast<int>(motion_.size()), config_);
        frame_index_ = sample.frame0;
        SetProtomotionsInputs(robot, policy);
    }

private:
    void ValidateConfig() {
        robot_dof_count_ =
            static_cast<int>(policy_config_.rl_default_pos.size());
        if (robot_dof_count_ <= 0) {
            throw std::runtime_error(
                "[policy_adapter] tracker 需要非空 rl_default_pos");
        }
        model_dof_count_ = policy_config_.action_joint_index.empty()
            ? robot_dof_count_
            : static_cast<int>(policy_config_.action_joint_index.size());
        for (const int joint : policy_config_.action_joint_index) {
            if (joint < 0 || joint >= robot_dof_count_) {
                throw std::runtime_error(
                    "[policy_adapter] action_joint_index 越界: " +
                    std::to_string(joint));
            }
        }

        int previous_step = 0;
        for (const int step : config_.future_steps) {
            if (step <= previous_step) {
                throw std::runtime_error(
                    "[policy_adapter] ProtoMotions future_steps "
                    "必须为严格递增的正整数");
            }
            previous_step = step;
        }
        if (config_.future_steps.empty()) {
            throw std::runtime_error(
                "[policy_adapter] ProtoMotions future_steps 不能为空");
        }
        if (config_.anchor_waist_joint_indices.size() != 3) {
            throw std::runtime_error(
                "[policy_adapter] ProtoMotions 需要 3 个 anchor 腰关节索引");
        }
    }

    void LoadReference() {
        std::ifstream input(config_.reference_file);
        if (!input) {
            throw std::runtime_error(
                "[policy_adapter] 无法打开参考 CSV: " +
                config_.reference_file);
        }
        const int expected_columns = 9 + 2 * robot_dof_count_;
        std::string line;
        int line_number = 0;
        while (std::getline(input, line)) {
            ++line_number;
            if (line.empty() || line[0] == '#') {
                continue;
            }
            const std::vector<double> values = ParseCsvRow(line);
            if (static_cast<int>(values.size()) != expected_columns) {
                throw std::runtime_error(
                    "[policy_adapter] 参考 CSV 第 " +
                    std::to_string(line_number) + " 行列数错误: 实际=" +
                    std::to_string(values.size()) + ", 期望=" +
                    std::to_string(expected_columns));
            }

            ProtomotionsFrame frame;
            frame.dof_pos.assign(robot_dof_count_, 0.0F);
            frame.dof_vel.assign(robot_dof_count_, 0.0F);
            frame.anchor_quat = MakeXyzwQuaternion(values, 5);
            for (int joint = 0; joint < robot_dof_count_; ++joint) {
                frame.dof_pos[joint] =
                    static_cast<float>(values[9 + joint]);
                frame.dof_vel[joint] = static_cast<float>(
                    values[9 + robot_dof_count_ + joint]);
            }
            motion_.push_back(frame);
        }
        if (motion_.empty()) {
            throw std::runtime_error("[policy_adapter] 参考 CSV 没有数据帧");
        }
        std::cout << "[policy_adapter] " << Type() << ": "
            << motion_.size() << " 帧, robot_dof=" << robot_dof_count_
            << ", model_dof=" << model_dof_count_ << ", reference="
            << config_.reference_file << std::endl;
    }

    const ProtomotionsFrame &FrameAt(int index) const {
        return motion_[std::clamp(
            index, 0, static_cast<int>(motion_.size()) - 1)];
    }

    int ModelJointAt(int model_index) const {
        return policy_config_.action_joint_index.empty()
            ? model_index
            : policy_config_.action_joint_index[model_index];
    }

    void AppendDofInModelOrder(const std::vector<float> &dof,
        std::vector<float> &output) const {
        for (int model_index = 0;
            model_index < model_dof_count_;
            ++model_index) {
            output.push_back(dof[ModelJointAt(model_index)]);
        }
    }

    void AppendRobotDofInModelOrder(
        const std::vector<double> &dof,
        std::vector<float> &output) const {
        for (int model_index = 0;
            model_index < model_dof_count_;
            ++model_index) {
            output.push_back(static_cast<float>(
                dof[ModelJointAt(model_index)]));
        }
    }

    Eigen::Quaternionf ProtomotionsAnchorQuaternion(
        const robot_base::RobotData &robot) const {
        return AnchorQuaternion(robot, config_.anchor_waist_joint_indices);
    }

    void SetProtomotionsInputs(
        const robot_base::RobotData &robot,
        rl_policy::PolicyExecutor &policy) const {
        if (robot.joint_pos.size() <
                static_cast<std::size_t>(robot_dof_count_) ||
            robot.joint_vel.size() <
                static_cast<std::size_t>(robot_dof_count_)) {
            throw std::runtime_error(
                "[policy_adapter] ProtoMotions 机器人状态维度不足，期望=" +
                std::to_string(robot_dof_count_));
        }
        const Eigen::Quaternionf anchor =
            ProtomotionsAnchorQuaternion(robot);
        const std::array<float, 4> anchor_xyzw = {
            anchor.x(), anchor.y(), anchor.z(), anchor.w()};
        policy.SetModelInput(
            "current_anchor_rot", anchor_xyzw.data(), anchor_xyzw.size());

        std::vector<float> dof_velocity;
        dof_velocity.reserve(model_dof_count_);
        AppendRobotDofInModelOrder(robot.joint_vel, dof_velocity);
        policy.SetModelInput("current_dof_vel", dof_velocity.data(),
            dof_velocity.size());

        const std::array<float, 3> root_local_angular_velocity = {
            static_cast<float>(robot.gyro[0]),
            static_cast<float>(robot.gyro[1]),
            static_cast<float>(robot.gyro[2])};
        policy.SetModelInput("current_root_local_ang_vel",
            root_local_angular_velocity.data(),
            root_local_angular_velocity.size());

        std::vector<float> future_anchor;
        std::vector<float> future_dof_pos;
        std::vector<float> future_dof_vel;
        future_anchor.reserve(config_.future_steps.size() * 4);
        future_dof_pos.reserve(
            config_.future_steps.size() * model_dof_count_);
        future_dof_vel.reserve(
            config_.future_steps.size() * model_dof_count_);
        for (const int offset : config_.future_steps) {
            const ProtomotionsFrame &future = FrameAt(frame_index_ + offset);
            Eigen::Quaternionf aligned =
                (heading_offset_ * future.anchor_quat).normalized();
            AppendQuaternionXyzw(aligned, future_anchor);
            AppendDofInModelOrder(future.dof_pos, future_dof_pos);
            AppendDofInModelOrder(future.dof_vel, future_dof_vel);
        }
        if (handoff_.Ready()) std::fill(future_dof_vel.begin(), future_dof_vel.end(), 0.0F);
        policy.SetModelInput("mimic_future_anchor_rot", future_anchor.data(),
            future_anchor.size());
        policy.SetModelInput("mimic_future_dof_pos", future_dof_pos.data(),
            future_dof_pos.size());
        policy.SetModelInput("mimic_future_dof_vel", future_dof_vel.data(),
            future_dof_vel.size());
    }

    Config config_;
    rl_policy::PolicyExecutorConfig policy_config_;
    int robot_dof_count_ = 0;
    int model_dof_count_ = 0;
    std::vector<ProtomotionsFrame> motion_;
    ReferenceHandoff handoff_;
    int frame_index_ = 0;
    Eigen::Quaternionf heading_offset_ = Eigen::Quaternionf::Identity();
};

struct SonicFrame {
    std::vector<float> dof_pos;
    std::vector<float> dof_vel;
    Eigen::Quaternionf root_quat = Eigen::Quaternionf::Identity();
};

struct SonicClip {
    ReferenceMotionConfig config;
    std::vector<SonicFrame> frames;
};

/**
 * @brief SONIC 机器人关节参考动作编码适配器
 *
 * 未来窗口和模型关节数由机型 YAML/策略配置提供；本类只实现 SONIC
 * reference encoder 的字段排列和 masking。机器人关节映射和 PD 参数仍全部
 * 由机型 YAML 提供。
 *
 * 配置 planners 后，参考在三个来源之间切换并做 transition_duration 过渡：
 * 目录的待命参考、目录中的交互动作、规划器的发布（显式轨迹或目录动作名）。
 *
 * 规划器发布隐变量段时不经过 encoder：每步按 RL 时间取对应行直接交给 decoder，
 * 同一行的附属关节目标经 AuxiliaryTargets() 给出。隐变量没有可插值的运动学参考，
 * 接管时立即生效；交还时以实测姿态为起点过渡回待命参考，附属关节同步回到默认位置。
 *
 * 规划器发布人体姿态窗口时走 encoder 的 SMPL 分支：窗口给出关节点和根朝向，根朝向
 * 在每个推理步按当前实测躯干姿态换算，其余字段置零。接管和交还与隐变量段相同。
 */
class SonicPolicyAdapter final : public PolicyAdapter, private motion_planner::ReferenceSink {
public:
    SonicPolicyAdapter(const Config &config,
        const rl_policy::PolicyExecutorConfig &policy_config)
        : config_(config) {
        model_dof_count_ = policy_config.action_joint_index.empty()
            ? static_cast<int>(policy_config.rl_default_pos.size())
            : static_cast<int>(policy_config.action_joint_index.size());
        heading_layout_ = config_.encoder.layout == "v1_1";
        ValidateConfig();
        if (config_.encoder.Enabled()) {
            const auto &settings = config_.encoder;
            const auto term = policy_config.custom_array_dims.find(settings.observation_term);
            if (settings.latent_dim <= 0 || term == policy_config.custom_array_dims.end() ||
                term->second != settings.latent_dim) {
                throw std::runtime_error("[sonic] encoder latent dimension must match decoder observation term");
            }
            encoder_ = std::make_unique<ReferenceEncoder>(settings, ReferenceObsDim(),
                "obs_dict", "encoded_tokens", "sonic_encoder");
        }
        LoadReferences();
        if (config_.planners.Enabled()) SetupPlanners(policy_config);
        SetupExternalTakeover(policy_config);
    }

    const char *Type() const override { return "sonic"; }

    rl_policy::PolicyExecutor &SelectExecutor(const std::array<double, 3> &command,
        rl_policy::PolicyExecutor &primary) override {
        latest_command_.vx = command[0];
        latest_command_.vy = command[1];
        latest_command_.wz = command[2];
        return primary;
    }

    void RequestInferenceTermination() override {
        if (encoder_) encoder_->RequestInferenceTermination();
    }

    void OnInferenceStopped() override {
        if (planner_) planner_->Suspend();
    }

    bool ReadyForPolicySwitch() const override {
        // A planner hands its reference back to standby before the policy leaves.
        if (PlannerEngaged()) return false;
        return interactive_ ? !transition_active_ &&
            (!playback_active_ || status_.phase == robot_base::InteractionStatus::Phase::FINISHED)
            : handoff_.Ready();
    }
    void MaskObservation(std::vector<double> &position, std::vector<double> &velocity) const override {
        for (const auto &[joint, value] : fixed_joints_) {
            position[joint] = value;
            velocity[joint] = 0.0;
        }
    }
    void OnAction(std::vector<double> &action) override {
        if (applied_action_.empty()) return;
        for (std::size_t i = 0; i < applied_action_.size(); ++i) applied_action_[i] = static_cast<float>(action.at(i));
        for (const std::size_t index : fixed_actions_) applied_action_[index] = 0.0F;
    }
    bool PlaybackFinished() const override {
        return interactive_ ? status_.phase == robot_base::InteractionStatus::Phase::FINISHED &&
            playback_active_ : handoff_.Finished();
    }
    void PreparePolicySwitch(bool requested, double elapsed_s) override {
        switch_requested_ = requested;
        if (planner_ && requested) planner_->RequestRelease();
        if (interactive_) {
            // The crossfade that returns a planner reference to standby is left to finish.
            if (requested && !canceling_ && !PlannerEngaged() &&
                (playback_active_ || (transition_active_ && interaction_transition_)))
                BeginTransition(default_clip_index_, elapsed_s, false, true);
        } else {
            const auto &clip = ActiveClip();
            handoff_.Request(requested, PlaybackElapsed(elapsed_s),
                static_cast<int>(clip.frames.size()), config_);
        }
    }

    void Reset(const robot_base::RobotData &robot) override {
        if (encoder_) encoder_->ClearInferenceTermination();
        handoff_.Reset();
        active_clip_index_ = default_clip_index_;
        playback_start_elapsed_ = 0.0;
        transition_start_elapsed_ = 0.0;
        last_request_sequence_ = 0;
        transition_active_ = false;
        canceling_ = false;
        interaction_transition_ = false;
        playback_active_ = !interactive_;
        status_ = {};
        last_robot_quat_ = RobotQuaternion(robot);
        latest_command_ = {};
        switch_requested_ = false;
        planner_owned_ = false;
        planner_continuous_ = false;
        latent_active_ = false;
        smpl_active_ = false;
        aux_releasing_ = false;
        aux_target_.clear();
        tool_attached_ = false;
        if (planner_) planner_->Reset();
        if (applied_reference_) applied_reference_->Reset();
        std::fill(applied_action_.begin(), applied_action_.end(), 0.0F);
        UpdateHeadingOffset();
    }

    void PrepareInputs(const robot_base::RobotData &robot,
        double elapsed_s,
        rl_policy::PolicyExecutor &policy) override {
        if (!std::isfinite(elapsed_s) || elapsed_s < 0.0) {
            throw std::runtime_error(
                "[policy_adapter] SONIC elapsed_s 非法");
        }
        if (!applied_action_.empty())
            policy.SetCustomArray("applied_action", applied_action_.data(), static_cast<int>(applied_action_.size()));
        last_robot_quat_ = RobotQuaternion(robot);
        if (planner_) {
            // Start of the crossfade when a latent or a human pose is handed back.
            for (int joint = 0; joint < model_dof_count_; ++joint) {
                measured_dof_pos_[joint] = static_cast<float>(robot.joint_pos[model_to_robot_[joint]]);
            }
            motion_planner::MotionCommand command;
            command.vx = latest_command_.vx;
            command.vy = latest_command_.vy;
            command.wz = latest_command_.wz;
            planner_->Step(robot, command, elapsed_s, switch_requested_ || ActionBusy());
        }
        UpdateInteractionStatus(elapsed_s);
        UpdateAuxiliaryTargets(elapsed_s, robot.environment == robot_base::RuntimeEnvironment::SIMULATION);
        if (latent_active_) {
            policy.SetCustomArray(config_.encoder.observation_term,
                latent_values_.data() + LatentRow(elapsed_s) * encoder_->Latent().size(),
                static_cast<int>(encoder_->Latent().size()));
            return;
        }
        if (smpl_active_) {
            EncodeSmplWindow(robot, policy);
            return;
        }
        if (!interactive_) handoff_.Sample(PlaybackElapsed(elapsed_s),
            static_cast<int>(ActiveClip().frames.size()), config_);

        const PlaybackSample sample = ActiveSample(elapsed_s);
        const double transition_alpha = TransitionAlpha(elapsed_s);

        std::vector<float> values;
        const std::size_t reference_obs_dim = ReferenceObsDim();
        values.reserve(reference_obs_dim);

        // encoder_mode_4：G1 mode_id=0，其余三维为 padding。
        AppendZeros(kEncoderModeDim, values);
        AppendFutureDof(sample, false, transition_alpha, values);
        AppendFutureDof(sample, true, transition_alpha, values);

        if (heading_layout_) {
            // v1_1：多帧朝向在前，随后的当前帧朝向取其第 0 帧；不含根部高度。
            const std::size_t first_frame = values.size();
            AppendFutureOrientation(robot, sample, transition_alpha, values);
            for (int i = 0; i < kOrientationDim; ++i) {
                const float value = values[first_frame + i];
                values.push_back(value);
            }
        } else {
            // 以下字段属于其他 encoder mode，在 G1 mode 下按官方 masking 置零。
            AppendZeros(config_.future_frames, values);  // future root z
            AppendZeros(1, values);    // motion_root_z_position
            AppendZeros(kOrientationDim, values);  // motion_anchor_orientation
            AppendFutureOrientation(robot, sample, transition_alpha, values);
        }
        // 其余字段属于其他 encoder mode，在 G1 mode 下置零。
        AppendZeros(kLowerBodyDofCount * config_.future_frames, values);
        AppendZeros(kLowerBodyDofCount * config_.future_frames, values);
        AppendZeros(kVrPositionDim, values);
        AppendZeros(kVrOrientationDim, values);
        AppendZeros(kSmplJointCount * kPositionDim * config_.future_frames,
            values);
        AppendZeros(kOrientationDim * config_.future_frames, values);
        AppendZeros(kWristPositionDim * config_.future_frames, values);

        if (values.size() != reference_obs_dim) {
            throw std::runtime_error(
                "[policy_adapter] SONIC reference_obs 维度错误: 实际=" +
                std::to_string(values.size()) + ", 期望=" +
                std::to_string(reference_obs_dim));
        }
        if (applied_reference_) applied_reference_->Apply(robot, elapsed_s, &values);
        if (encoder_) {
            encoder_->Encode(values);
            const auto &z = encoder_->Latent();
            policy.SetCustomArray(config_.encoder.observation_term, z.data(), z.size());
        } else {
            policy.SetModelInput("reference_obs", values.data(), values.size());
        }
    }

    void HandleInteractionRequest(
        const robot_base::InteractionRequest &request,
        double elapsed_s) override {
        if (!interactive_ ||
            request.operation ==
                robot_base::InteractionRequest::Operation::NONE ||
            request.sequence == 0 ||
            request.sequence <= last_request_sequence_) {
            return;
        }
        last_request_sequence_ = request.sequence;

        using Operation = robot_base::InteractionRequest::Operation;
        using Phase = robot_base::InteractionStatus::Phase;
        if (PlannerEngaged()) {
            // The planner owns the reference until it is stopped.
            status_.sequence = request.sequence;
            status_.request_accepted = false;
            status_.phase = Phase::REJECTED;
            status_.progress = 0.0F;
            if (request.operation != Operation::CANCEL) {
                status_.action = request.action;
            } else if (status_.action.empty()) {
                status_.action = "cancel";
            }
            return;
        }
        const bool busy = ActionBusy();
        if (request.operation == Operation::CANCEL) {
            status_.sequence = request.sequence;
            if (!busy) {
                status_.request_accepted = false;
                status_.phase = Phase::REJECTED;
                status_.progress = 0.0F;
                if (status_.action.empty()) status_.action = "cancel";
                return;
            }
            status_.request_accepted = true;
            BeginTransition(default_clip_index_, elapsed_s, false, true);
            return;
        }

        if (busy) {
            status_.sequence = request.sequence;
            status_.request_accepted = false;
            return;
        }
        const auto clip = clips_by_name_.find(request.action);
        if (clip == clips_by_name_.end()) {
            status_.sequence = request.sequence;
            status_.request_accepted = false;
            status_.phase = Phase::REJECTED;
            status_.progress = 0.0F;
            status_.action = request.action;
            return;
        }

        status_.sequence = request.sequence;
        status_.request_accepted = true;
        status_.progress = 0.0F;
        status_.action = request.action;
        BeginTransition(clip->second, elapsed_s, true, false);
    }

    robot_base::InteractionStatus GetInteractionStatus() const override {
        return status_;
    }

    void HandlePlannerRequest(const robot_base::PlannerRequest &request) override {
        if (planner_) planner_->SetRequest(request);
    }

    const robot_base::PlannerStatus *PlannerStatus() const override {
        return planner_ ? &planner_->Status() : nullptr;
    }

    const std::vector<double> *AuxiliaryTargets() const override {
        return aux_target_.empty() ? nullptr : &aux_target_;
    }

private:
    static constexpr std::size_t kLatentRowCapacity = 1024;  // Rows of one latent reference.
    static constexpr int kEncoderModeDim = 4;
    static constexpr int kPositionDim = 3;
    static constexpr int kOrientationDim = 6;
    static constexpr int kLowerBodyDofCount = 12;
    static constexpr int kVrPositionDim = 9;
    static constexpr int kVrOrientationDim = 12;
    static constexpr int kSmplJointCount = 24;
    static constexpr int kWristPositionDim = 6;
    static constexpr float kSmplModeId = 2.0F;

    void SetupPlanners(const rl_policy::PolicyExecutorConfig &policy_config) {
        if (!interactive_) {
            throw std::runtime_error(
                "[policy_adapter] SONIC planners 需要 catalog 提供待命参考");
        }
        const int robot_dof = config_.planners.planners.front().context.num_dof;
        model_to_robot_.resize(model_dof_count_);
        for (int joint = 0; joint < model_dof_count_; ++joint) {
            const int robot_joint = policy_config.action_joint_index.empty()
                ? joint : policy_config.action_joint_index[joint];
            if (robot_joint < 0 || robot_joint >= robot_dof) {
                throw std::runtime_error(
                    "[policy_adapter] SONIC 模型关节映射超出机器人关节范围");
            }
            model_to_robot_[joint] = robot_joint;
        }
        measured_dof_pos_.assign(model_dof_count_, 0.0F);
        // Sized once: a latent reference is copied on the inference thread.
        if (encoder_) latent_values_.reserve(kLatentRowCapacity * encoder_->Latent().size());
        latent_aux_.reserve(kLatentRowCapacity * config_.auxiliary_joints.Count());
        aux_target_.reserve(config_.auxiliary_joints.Count());
        aux_release_source_.reserve(config_.auxiliary_joints.Count());
        // Holds explicit planner trajectories; not selectable as a catalog action.
        planner_clip_index_ = clips_.size();
        clips_.emplace_back();
        clips_.back().config.loop = false;
        clips_.back().config.loop_pause = 0.0;
        config_.planners.prepare_trajectory =
            [target = &clips_[planner_clip_index_].frames, mapping = model_to_robot_](
                const motion_planner::ReferenceTrajectory &trajectory) {
                auto frames = ConvertTrajectory(trajectory, mapping);
                return [target, frames = std::move(frames)]() mutable { target->swap(frames); };
            };
        if (encoder_ && !config_.encoder.latent_space.empty()) {
            Bind<motion_reference::Latent>([this](const auto &latent, double start, bool replace, double now) {
                return FollowLatent(latent, start, replace, now);
            }, {{"space", config_.encoder.latent_space}, {"dim", std::to_string(config_.encoder.latent_dim)},
                {"aux_dim", std::to_string(config_.auxiliary_joints.Count())}});
        }
        // The v1_1 layout encodes a human pose differently.
        if (encoder_ && !heading_layout_ && config_.future_frames == motion_reference::SmplWindow::kFrames) {
            smpl_joints_.reserve(motion_reference::SmplWindow::kPositionValues);
            smpl_root_quat_.reserve(motion_reference::SmplWindow::kQuaternionValues);
            Bind<motion_reference::SmplWindow>([this](const auto &window, double, bool replace, double now) {
                return FollowSmplWindow(window, replace, now);
            });
        }
        motion_planner::ReferenceSink &sink = *this;
        planner_ = std::make_unique<motion_planner::PlannerBinding>(config_.planners, sink);
    }

    void SetupExternalTakeover(const rl_policy::PolicyExecutorConfig &policy_config) {
        const std::size_t robot_dof = policy_config.rl_default_pos.size();
        if (config_.applied_reference.enabled) {
            applied_reference_ = std::make_unique<SonicAppliedReference>(config_.applied_reference,
                policy_config.action_joint_index, static_cast<int>(robot_dof), config_.future_frames);
            // The driver also moves joints that the model holds fixed, such as the head.
            const auto &scale = policy_config.action_scale;
            for (std::size_t i = 0; scale.size() == robot_dof && i < robot_dof; ++i) {
                if (scale[i] != 0.0) continue;
                const auto &index = policy_config.action_joint_index;
                const std::size_t joint = index.empty() ? i : static_cast<std::size_t>(index[i]);
                fixed_joints_.emplace_back(joint, policy_config.rl_default_pos[joint]);
                fixed_actions_.push_back(i);
            }
            if (fixed_actions_.empty()) return;
            const auto term = policy_config.custom_array_dims.find("applied_action");
            if (term == policy_config.custom_array_dims.end() || term->second != static_cast<int>(robot_dof)) {
                throw std::invalid_argument("[sonic] applied_reference with fixed joints needs the "
                    "observation term applied_action with one value per joint");
            }
            applied_action_.assign(robot_dof, 0.0F);
        }
    }

    bool ActionBusy() const {
        using Phase = robot_base::InteractionStatus::Phase;
        return status_.phase == Phase::BLEND_IN || status_.phase == Phase::PLAYING ||
            status_.phase == Phase::HOLDING || status_.phase == Phase::BLEND_OUT;
    }

    bool PlannerEngaged() const { return planner_ && planner_->Engaged(); }

    // ==================== motion_planner::ReferenceSink ====================

    std::string FollowAction(const std::string &action, double elapsed_s) override {
        const auto clip = clips_by_name_.find(action);
        if (clip == clips_by_name_.end()) return "action " + action + " is not in the catalog";
        const SonicFrame source = TransitionSource(elapsed_s);
        LeaveLatent(elapsed_s);
        TakePlannerReference();
        planner_continuous_ = false;
        SwitchReference(source, clip->second, elapsed_s, true);
        return {};
    }

    std::string FollowTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
        const motion_planner::InstallReference &install,
        bool finite,
        bool replace,
        double elapsed_s) override {
        auto &clip = clips_[planner_clip_index_];
        clip.config.motion_fps = trajectory.fps;
        if (replace) {
            install();
            playback_start_elapsed_ = trajectory.start_time_s;
            return {};
        }
        // Sample the crossfade source before the planner clip is overwritten.
        const SonicFrame source = TransitionSource(elapsed_s);
        install();
        LeaveLatent(elapsed_s);
        TakePlannerReference();
        planner_continuous_ = !finite;
        SwitchReference(source, planner_clip_index_, elapsed_s, true);
        if (trajectory.frame == motion_planner::ReferenceTrajectory::Frame::WORLD) {
            heading_offset_ = Eigen::Quaternionf::Identity();
        }
        if (!finite) playback_start_elapsed_ = trajectory.start_time_s;
        return {};
    }

    std::string FollowLatent(const motion_reference::Latent &latent,
        double start_time_s, bool replace, double elapsed_s) {
        const auto &settings = config_.encoder;
        if (!encoder_ || settings.latent_space.empty()) {
            return "the policy does not declare a latent space";
        }
        if (latent.space != settings.latent_space) {
            return "latent space " + latent.space + " differs from the policy's " + settings.latent_space;
        }
        const std::size_t rows = latent.RowCount();
        const std::size_t aux_count = config_.auxiliary_joints.Count();
        if (latent.dim != settings.latent_dim || rows == 0 || rows > kLatentRowCapacity) {
            return "latent has " + std::to_string(rows) + " rows of " + std::to_string(latent.dim) +
                " values; the policy takes up to " + std::to_string(kLatentRowCapacity) + " rows of " +
                std::to_string(settings.latent_dim);
        }
        if (latent.aux_dim != 0 && static_cast<std::size_t>(latent.aux_dim) != aux_count) {
            return "latent carries " + std::to_string(latent.aux_dim) +
                " auxiliary targets, the robot has " + std::to_string(aux_count) + " auxiliary joints";
        }
        latent_values_.assign(latent.values.begin(), latent.values.end());
        latent_aux_.assign(latent.aux_target_pos.begin(), latent.aux_target_pos.end());
        latent_rows_ = static_cast<int>(rows);
        latent_aux_dim_ = latent.aux_dim;
        latent_fps_ = latent.fps;
        latent_start_s_ = start_time_s;
        if (!replace || !latent_active_) {
            TakePlannerReference();
            // A latent has no kinematic counterpart to blend with: it takes over at once.
            active_clip_index_ = default_clip_index_;
            transition_active_ = false;
            playback_active_ = false;
            canceling_ = false;
            interaction_transition_ = false;
        }
        planner_continuous_ = true;
        latent_active_ = true;
        smpl_active_ = false;
        aux_releasing_ = false;
        (void)elapsed_s;
        return {};
    }

    // The planner host has validated the window, and the type fixes its shape.
    std::string FollowSmplWindow(const motion_reference::SmplWindow &window, bool replace, double elapsed_s) {
        smpl_joints_.assign(window.joints.begin(), window.joints.end());
        smpl_root_quat_.assign(window.root_quat.begin(), window.root_quat.end());
        if (!replace || !smpl_active_) {
            LeaveLatent(elapsed_s);
            TakePlannerReference();
            // Human joint positions cannot be blended with robot joints: the window takes over at once.
            active_clip_index_ = default_clip_index_;
            transition_active_ = false;
            playback_active_ = false;
            canceling_ = false;
            interaction_transition_ = false;
        }
        planner_continuous_ = true;
        smpl_active_ = true;
        return {};
    }

    // Encoder input of the SMPL mode: joint positions as published, root orientations relative
    // to the measured body. Every other field, the wrists included, is masked.
    void EncodeSmplWindow(const robot_base::RobotData &robot, rl_policy::PolicyExecutor &policy) {
        constexpr int kFrames = motion_reference::SmplWindow::kFrames;
        std::vector<float> values(ReferenceObsDim(), 0.0F);
        values[0] = kSmplModeId;
        // The human pose and the wrists are the last fields of the layout.
        auto out = values.end() - kFrames *
            (kSmplJointCount * kPositionDim + kOrientationDim + kWristPositionDim);
        out = std::copy(smpl_joints_.begin(), smpl_joints_.end(), out);
        const Eigen::Quaternionf body_from_world = RobotQuaternion(robot).conjugate();
        for (int frame = 0; frame < kFrames; ++frame) {
            const float *quat = &smpl_root_quat_[frame * 4];
            const Eigen::Matrix3f rotation =
                (body_from_world * Eigen::Quaternionf(quat[0], quat[1], quat[2], quat[3]))
                    .normalized()
                    .toRotationMatrix();
            for (int row = 0; row < 3; ++row) {
                *out++ = rotation(row, 0);
                *out++ = rotation(row, 1);
            }
        }
        encoder_->Encode(values);
        const auto &z = encoder_->Latent();
        policy.SetCustomArray(config_.encoder.observation_term, z.data(), z.size());
    }

    void FollowStandby(double elapsed_s) override {
        const SonicFrame source = TransitionSource(elapsed_s);
        LeaveLatent(elapsed_s);
        planner_owned_ = false;
        planner_continuous_ = false;
        SwitchReference(source, default_clip_index_, elapsed_s, false);
    }

    // Where a crossfade starts: the kinematic reference in use, or the measured pose
    // while a latent or a human pose is followed.
    SonicFrame TransitionSource(double elapsed_s) const {
        if (!latent_active_ && !smpl_active_) return CurrentReference(elapsed_s);
        SonicFrame measured;
        measured.dof_pos = measured_dof_pos_;
        measured.dof_vel.assign(model_dof_count_, 0.0F);
        measured.root_quat = last_robot_quat_;
        return measured;
    }

    // Stops following the latent or the human pose; auxiliary joints a latent moved return
    // to their default positions over the catalog transition.
    void LeaveLatent(double elapsed_s) {
        smpl_active_ = false;
        if (!latent_active_) return;
        latent_active_ = false;
        if (aux_target_.empty()) return;
        aux_release_source_ = aux_target_;
        aux_release_start_s_ = elapsed_s;
        aux_releasing_ = true;
    }

    std::size_t LatentRow(double elapsed_s) const {
        const double row = std::floor((elapsed_s - latent_start_s_) * latent_fps_ + 1.0e-6);
        return static_cast<std::size_t>(std::clamp(row, 0.0, static_cast<double>(latent_rows_ - 1)));
    }

    void UpdateAuxiliaryTargets(double elapsed_s, bool simulation) {
        const auto &joints = config_.auxiliary_joints;
        const std::size_t count = joints.Count();
        // Request the default hand pose during startup, before the planner needs its first observation.
        const bool use_tool = planner_ &&
            (simulation ? planner_->Engaged() : planner_->Status().phase == robot_base::PlannerStatus::Phase::RUNNING) &&
            std::any_of(config_.planners.planners.begin(), config_.planners.planners.end(),
                [&](const auto &p) { return p.requires_auxiliary && p.name == planner_->Status().planner; });
        if (use_tool) tool_attached_ = true;
        if (latent_active_ && latent_aux_dim_ > 0) {
            const float *row = latent_aux_.data() + LatentRow(elapsed_s) * count;
            aux_target_.resize(count);
            for (std::size_t i = 0; i < count; ++i) {
                const double target = row[i];
                aux_target_[i] = joints.lower.empty() ? target
                    : std::clamp(target, joints.lower[i], joints.upper[i]);
            }
            return;
        }
        if (!aux_releasing_) {
            // Keep the tool attached through standby between instructions. A returning
            // hand must finish its release before the simulator detaches it.
            if (use_tool) {
                aux_target_ = joints.default_pos;
            } else if (tool_attached_) {
                tool_attached_ = false;
                aux_target_.clear();
            }
            return;
        }
        const double duration = config_.reference_motion_catalog.transition_duration;
        const double alpha = duration <= 0.0 ? 1.0
            : SmoothStep01((elapsed_s - aux_release_start_s_) / duration);
        for (std::size_t i = 0; i < count; ++i) {
            aux_target_[i] = (1.0 - alpha) * aux_release_source_[i] + alpha * joints.default_pos[i];
        }
        aux_releasing_ = alpha < 1.0;
    }

    // Progress of the action or finite trajectory the planner selected.
    motion_planner::PlaybackState Playback(double elapsed_s) const override {
        motion_planner::PlaybackState state;
        const auto &clip = ActiveClip();
        const double duration = clip.frames.size() /
            (clip.config.motion_fps * clip.config.playback_speed);
        double elapsed = PlaybackElapsed(elapsed_s);
        if (clip.config.loop) {
            elapsed = std::fmod(elapsed, duration + clip.config.loop_pause);
        } else {
            state.finished = elapsed >= duration;
        }
        state.progress = duration <= 0.0
            ? 1.0F : static_cast<float>(std::clamp(elapsed / duration, 0.0, 1.0));
        return state;
    }

    static std::vector<SonicFrame> ConvertTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
            const std::vector<int> &mapping) {
        const std::size_t dof = static_cast<std::size_t>(trajectory.num_dof);
        std::vector<SonicFrame> frames(trajectory.FrameCount());
        for (std::size_t index = 0; index < frames.size(); ++index) {
            auto &frame = frames[index];
            frame.dof_pos.resize(mapping.size());
            frame.dof_vel.resize(mapping.size());
            for (std::size_t joint = 0; joint < mapping.size(); ++joint) {
                const std::size_t source = index * dof + mapping[joint];
                frame.dof_pos[joint] = trajectory.joint_pos[source];
                frame.dof_vel[joint] = trajectory.joint_vel[source];
            }
            const float *quat = &trajectory.root_quat[index * 4];
            frame.root_quat = Eigen::Quaternionf(quat[0], quat[1], quat[2], quat[3]).normalized();
        }
        return frames;
    }

    // The interaction status describes catalog actions started by the operator;
    // it is cleared when the planner first takes the reference.
    void TakePlannerReference() {
        if (planner_owned_) return;
        planner_owned_ = true;
        status_.phase = robot_base::InteractionStatus::Phase::IDLE;
        status_.progress = 0.0F;
        status_.action.clear();
    }

    void ValidateConfig() const {
        if (model_dof_count_ <= 0) {
            throw std::runtime_error(
                "[policy_adapter] SONIC 模型关节数必须大于 0");
        }
        if (config_.future_frames <= 0 || config_.future_step <= 0) {
            throw std::runtime_error(
                "[policy_adapter] SONIC future_frames 和 future_step "
                "必须大于 0");
        }
        if (!std::isfinite(
                config_.reference_motion_catalog.transition_duration) ||
            config_.reference_motion_catalog.transition_duration < 0.0) {
            throw std::runtime_error(
                "[policy_adapter] SONIC transition_duration 不能小于 0");
        }
    }

    std::size_t ReferenceObsDim() const {
        const std::size_t future_frames =
            static_cast<std::size_t>(config_.future_frames);
        const std::size_t model_dof_count =
            static_cast<std::size_t>(model_dof_count_);
        const std::size_t shared = kEncoderModeDim +
            2 * future_frames * model_dof_count +
            kOrientationDim +
            kOrientationDim * future_frames +
            2 * kLowerBodyDofCount * future_frames +
            kVrPositionDim + kVrOrientationDim +
            kSmplJointCount * kPositionDim * future_frames +
            kOrientationDim * future_frames +
            kWristPositionDim * future_frames;
        // The release layout also carries the root height of every frame and of the current one.
        return heading_layout_ ? shared : shared + future_frames + 1;
    }

    std::vector<std::vector<double>> LoadCsv(
        const fs::path &path,
        int minimum_columns,
        bool exact_columns) const {
        std::ifstream input(path);
        if (!input) {
            throw std::runtime_error(
                "[policy_adapter] 无法打开 SONIC 参考 CSV: " +
                path.string());
        }

        std::string line;
        if (!std::getline(input, line)) {
            throw std::runtime_error(
                "[policy_adapter] SONIC 参考 CSV 为空: " + path.string());
        }

        std::vector<std::vector<double>> rows;
        int line_number = 1;
        while (std::getline(input, line)) {
            ++line_number;
            if (line.empty() || line[0] == '#') {
                continue;
            }
            std::vector<double> values = ParseCsvRow(line);
            const bool valid_columns = exact_columns
                ? static_cast<int>(values.size()) == minimum_columns
                : static_cast<int>(values.size()) >= minimum_columns;
            if (!valid_columns) {
                throw std::runtime_error(
                    "[policy_adapter] SONIC 参考 CSV " + path.string() +
                    " 第 " + std::to_string(line_number) +
                    " 行列数错误: 实际=" +
                    std::to_string(values.size()) +
                    (exact_columns ? ", 期望=" : ", 至少需要=") +
                    std::to_string(minimum_columns));
            }
            rows.push_back(std::move(values));
        }
        if (rows.empty()) {
            throw std::runtime_error(
                "[policy_adapter] SONIC 参考 CSV 没有数据帧: " +
                path.string());
        }
        return rows;
    }

    std::vector<SonicFrame> LoadReference(
        const ReferenceMotionConfig &reference) {
        if (reference.file.empty()) {
            throw std::runtime_error(
                "[policy_adapter] SONIC 参考动作路径不能为空");
        }
        if (!std::isfinite(reference.motion_fps) ||
            reference.motion_fps <= 0.0 ||
            !std::isfinite(reference.playback_speed) ||
            reference.playback_speed <= 0.0 ||
            !std::isfinite(reference.loop_pause) ||
            reference.loop_pause < 0.0) {
            throw std::runtime_error(
                "[policy_adapter] SONIC 参考动作播放参数非法: " +
                reference.name);
        }
        const fs::path reference_dir(reference.file);
        const auto joint_pos = LoadCsv(
            reference_dir / "joint_pos.csv", model_dof_count_, true);
        const auto joint_vel = LoadCsv(
            reference_dir / "joint_vel.csv", model_dof_count_, true);
        const auto body_quat = LoadCsv(
            reference_dir / "body_quat.csv", 4, false);
        if (joint_pos.size() != joint_vel.size() ||
            joint_pos.size() != body_quat.size()) {
            throw std::runtime_error(
                "[policy_adapter] SONIC joint_pos、joint_vel 和 body_quat "
                "帧数不一致");
        }

        std::vector<SonicFrame> motion;
        motion.reserve(joint_pos.size());
        for (std::size_t frame_index = 0;
            frame_index < joint_pos.size(); ++frame_index) {
            SonicFrame frame;
            frame.dof_pos.reserve(model_dof_count_);
            frame.dof_vel.reserve(model_dof_count_);
            for (int joint = 0; joint < model_dof_count_; ++joint) {
                frame.dof_pos.push_back(static_cast<float>(
                    joint_pos[frame_index][joint]));
                frame.dof_vel.push_back(static_cast<float>(
                    joint_vel[frame_index][joint]));
            }
            const auto &quat = body_quat[frame_index];
            frame.root_quat = Eigen::Quaternionf(
                static_cast<float>(quat[0]),
                static_cast<float>(quat[1]),
                static_cast<float>(quat[2]),
                static_cast<float>(quat[3]));
            if (frame.root_quat.norm() < 1.0e-6F) {
                throw std::runtime_error(
                    "[policy_adapter] SONIC body_quat 包含零四元数");
            }
            frame.root_quat.normalize();
            motion.push_back(std::move(frame));
        }
        std::cout << "[policy_adapter] SONIC: " << motion.size()
            << " 帧, model_dof=" << model_dof_count_
            << ", reference=" << reference.file << std::endl;
        return motion;
    }

    void LoadReferences() {
        const auto &catalog = config_.reference_motion_catalog;
        interactive_ = catalog.Enabled();
        if (interactive_) {
            for (const auto &reference : catalog.actions) {
                if (reference.name.empty() ||
                    clips_by_name_.find(reference.name) !=
                        clips_by_name_.end()) {
                    throw std::runtime_error(
                        "[policy_adapter] SONIC 动作名为空或重复: " +
                        reference.name);
                }
                SonicClip clip;
                clip.config = reference;
                clip.frames = LoadReference(reference);
                clips_by_name_[reference.name] = clips_.size();
                clips_.push_back(std::move(clip));
            }
            const auto default_clip = clips_by_name_.find(
                catalog.default_action);
            if (default_clip == clips_by_name_.end()) {
                throw std::runtime_error(
                    "[policy_adapter] SONIC default_action 不存在: " +
                    catalog.default_action);
            }
            default_clip_index_ = default_clip->second;
            return;
        }

        ReferenceMotionConfig reference;
        reference.file = config_.reference_file;
        reference.motion_fps = config_.motion_fps;
        reference.playback_speed = config_.playback_speed;
        reference.loop = config_.loop;
        reference.loop_pause = config_.loop_pause;
        SonicClip clip;
        clip.config = reference;
        clip.frames = LoadReference(reference);
        clips_.push_back(std::move(clip));
    }

    const SonicClip &ActiveClip() const {
        return clips_.at(active_clip_index_);
    }

    const SonicFrame &FrameAt(const SonicClip &clip, int index) const {
        return clip.frames[std::clamp(
            index, 0, static_cast<int>(clip.frames.size()) - 1)];
    }

    double PlaybackElapsed(double elapsed_s) const {
        return playback_active_
            ? std::max(0.0, elapsed_s - playback_start_elapsed_)
            : 0.0;
    }

    PlaybackSample ActiveSample(double elapsed_s) const {
        const auto &clip = ActiveClip();
        if (!interactive_ && handoff_.Ready()) {
            return SamplePlayback(static_cast<double>(clip.frames.size()) /
                (clip.config.motion_fps * clip.config.playback_speed),
                static_cast<int>(clip.frames.size()), clip.config.motion_fps,
                clip.config.playback_speed, false, 0.0);
        }
        return SamplePlayback(PlaybackElapsed(elapsed_s),
            static_cast<int>(clip.frames.size()), clip.config.motion_fps,
            clip.config.playback_speed, clip.config.loop,
            clip.config.loop_pause);
    }

    double TransitionAlpha(double elapsed_s) const {
        if (!transition_active_) return 1.0;
        const double duration =
            config_.reference_motion_catalog.transition_duration;
        return duration <= 0.0 ? 1.0 : SmoothStep01(
            (elapsed_s - transition_start_elapsed_) / duration);
    }

    SonicFrame CurrentReference(double elapsed_s) const {
        const auto &clip = ActiveClip();
        const PlaybackSample sample = ActiveSample(elapsed_s);
        const SonicFrame &frame0 = FrameAt(clip, sample.frame0);
        const SonicFrame &frame1 = FrameAt(clip, sample.frame1);
        const float alpha = sample.alpha;
        const double transition_alpha = TransitionAlpha(elapsed_s);

        SonicFrame current;
        current.dof_pos.resize(model_dof_count_);
        current.dof_vel.resize(model_dof_count_);
        for (int joint = 0; joint < model_dof_count_; ++joint) {
            const float position = (1.0F - alpha) *
                frame0.dof_pos[joint] + alpha * frame1.dof_pos[joint];
            const float velocity = !playback_active_ ||
                    sample.hold_last_frame
                ? 0.0F
                : ((1.0F - alpha) * frame0.dof_vel[joint] +
                    alpha * frame1.dof_vel[joint]) *
                    static_cast<float>(clip.config.playback_speed);
            current.dof_pos[joint] = transition_active_
                ? static_cast<float>((1.0 - transition_alpha) *
                    transition_source_.dof_pos[joint] +
                    transition_alpha * position)
                : position;
            current.dof_vel[joint] = transition_active_
                ? static_cast<float>((1.0 - transition_alpha) *
                    transition_source_.dof_vel[joint] +
                    transition_alpha * velocity)
                : velocity;
        }
        const Eigen::Quaternionf target =
            (heading_offset_ * frame0.root_quat.slerp(
                alpha, frame1.root_quat)).normalized();
        current.root_quat = transition_active_
            ? transition_source_.root_quat.slerp(
                static_cast<float>(transition_alpha), target).normalized()
            : target;
        return current;
    }

    void UpdateHeadingOffset() {
        const auto &first = ActiveClip().frames.front();
        heading_offset_ = YawQuaternion(
            QuaternionYaw(last_robot_quat_) -
            QuaternionYaw(first.root_quat));
        heading_offset_.normalize();
    }

    // Crossfades from `source` to the first frame of a clip. Leaves the
    // interaction status alone; BeginTransition adds it for catalog actions.
    void SwitchReference(const SonicFrame &source,
        std::size_t clip_index,
        double elapsed_s,
        bool start_playback) {
        transition_source_ = source;
        active_clip_index_ = clip_index;
        UpdateHeadingOffset();
        transition_start_elapsed_ = elapsed_s;
        playback_start_elapsed_ = elapsed_s +
            config_.reference_motion_catalog.transition_duration;
        transition_active_ =
            config_.reference_motion_catalog.transition_duration > 0.0;
        playback_active_ = start_playback;
        canceling_ = false;
        interaction_transition_ = false;
    }

    void BeginTransition(std::size_t clip_index,
        double elapsed_s,
        bool start_playback,
        bool canceling) {
        SwitchReference(CurrentReference(elapsed_s), clip_index, elapsed_s, start_playback);
        canceling_ = canceling;
        interaction_transition_ = true;
        status_.phase = canceling
            ? robot_base::InteractionStatus::Phase::BLEND_OUT
            : (transition_active_
                ? robot_base::InteractionStatus::Phase::BLEND_IN
                : robot_base::InteractionStatus::Phase::PLAYING);
        if (!transition_active_ && canceling_) {
            playback_active_ = false;
            canceling_ = false;
            status_.phase = robot_base::InteractionStatus::Phase::FINISHED;
            status_.progress = 1.0F;
        }
    }

    void UpdateInteractionStatus(double elapsed_s) {
        if (!interactive_) return;
        using Phase = robot_base::InteractionStatus::Phase;
        if (transition_active_) {
            if (interaction_transition_) status_.progress = 0.0F;
            if (TransitionAlpha(elapsed_s) < 1.0) return;
            transition_active_ = false;
            if (interaction_transition_) {
                if (canceling_) {
                    canceling_ = false;
                    playback_active_ = false;
                    status_.phase = Phase::FINISHED;
                    status_.progress = 1.0F;
                    return;
                }
                status_.phase = Phase::PLAYING;
            }
        }
        // Planner references report their progress through the planner status.
        if (!playback_active_ || planner_owned_) return;

        const auto &clip = ActiveClip();
        const double active_duration = clip.frames.size() /
            (clip.config.motion_fps * clip.config.playback_speed);
        const double elapsed = PlaybackElapsed(elapsed_s);
        if (!clip.config.loop && elapsed >= active_duration) {
            status_.phase = Phase::FINISHED;
            status_.progress = 1.0F;
            return;
        }
        if (clip.config.loop) {
            const double cycle_duration =
                active_duration + clip.config.loop_pause;
            const double cycle_elapsed = std::fmod(elapsed, cycle_duration);
            status_.phase = cycle_elapsed >= active_duration
                ? Phase::HOLDING : Phase::PLAYING;
            status_.progress = active_duration <= 0.0
                ? 1.0F
                : static_cast<float>(std::clamp(
                    cycle_elapsed / active_duration, 0.0, 1.0));
            return;
        }
        status_.phase = Phase::PLAYING;
        status_.progress = active_duration <= 0.0
            ? 1.0F
            : static_cast<float>(std::clamp(
                elapsed / active_duration, 0.0, 1.0));
    }

    void AppendFutureDof(const PlaybackSample &sample,
        bool velocity,
        double transition_alpha,
        std::vector<float> &output) const {
        const auto &clip = ActiveClip();
        for (int future = 0; future < config_.future_frames; ++future) {
            const int offset = playback_active_
                ? future * config_.future_step : 0;
            const auto &frame0 = FrameAt(clip, sample.frame0 + offset);
            const auto &frame1 = FrameAt(clip, sample.frame1 + offset);
            const auto &value0 = velocity ? frame0.dof_vel : frame0.dof_pos;
            const auto &value1 = velocity ? frame1.dof_vel : frame1.dof_pos;
            for (int joint = 0; joint < model_dof_count_; ++joint) {
                float value = (1.0F - sample.alpha) * value0[joint] +
                    sample.alpha * value1[joint];
                if (velocity) {
                    value = !playback_active_ || sample.hold_last_frame
                        ? 0.0F
                        : value * static_cast<float>(
                            clip.config.playback_speed);
                }
                if (transition_active_) {
                    const float source = velocity
                        ? transition_source_.dof_vel[joint]
                        : transition_source_.dof_pos[joint];
                    value = static_cast<float>(
                        (1.0 - transition_alpha) * source +
                        transition_alpha * value);
                }
                output.push_back(value);
            }
        }
    }

    void AppendFutureOrientation(const robot_base::RobotData &robot,
        const PlaybackSample &sample,
        double transition_alpha,
        std::vector<float> &output) const {
        const Eigen::Quaternionf robot_quat = RobotQuaternion(robot);
        // release: relative to the body frame; v1_1: relative to the robot heading only.
        const Eigen::Quaternionf frame_quat = heading_layout_
            ? YawQuaternion(QuaternionYaw(robot_quat)) : robot_quat;
        const auto &clip = ActiveClip();
        for (int future = 0; future < config_.future_frames; ++future) {
            const int offset = playback_active_
                ? future * config_.future_step : 0;
            Eigen::Quaternionf reference =
                FrameAt(clip, sample.frame0 + offset).root_quat.slerp(
                    sample.alpha,
                    FrameAt(clip, sample.frame1 + offset).root_quat);
            reference = (heading_offset_ * reference).normalized();
            if (transition_active_) {
                reference = transition_source_.root_quat.slerp(
                    static_cast<float>(transition_alpha), reference)
                        .normalized();
            }
            const Eigen::Matrix3f rotation =
                (frame_quat.conjugate() * reference)
                    .normalized()
                    .toRotationMatrix();
            output.push_back(rotation(0, 0));
            output.push_back(rotation(0, 1));
            output.push_back(rotation(1, 0));
            output.push_back(rotation(1, 1));
            output.push_back(rotation(2, 0));
            output.push_back(rotation(2, 1));
        }
    }

    Config config_;
    int model_dof_count_ = 0;
    bool heading_layout_ = false;  // Encoder input in the v1_1 layout.
    std::unique_ptr<ReferenceEncoder> encoder_;
    std::unique_ptr<SonicAppliedReference> applied_reference_;
    std::vector<std::pair<std::size_t, double>> fixed_joints_;  // Robot joint and its default position.
    std::vector<std::size_t> fixed_actions_;
    std::vector<float> applied_action_;  // The previous action, zero for the fixed joints.
    std::vector<SonicClip> clips_;
    std::unordered_map<std::string, std::size_t> clips_by_name_;
    std::size_t default_clip_index_ = 0;
    std::size_t active_clip_index_ = 0;
    bool interactive_ = false;
    ReferenceHandoff handoff_;
    bool playback_active_ = false;
    bool transition_active_ = false;
    bool canceling_ = false;
    double playback_start_elapsed_ = 0.0;
    double transition_start_elapsed_ = 0.0;
    uint64_t last_request_sequence_ = 0;
    robot_base::InteractionStatus status_;
    SonicFrame transition_source_;
    bool interaction_transition_ = false;  // Active transition belongs to a catalog action.
    robot_base::Command latest_command_;
    bool switch_requested_ = false;
    std::unique_ptr<motion_planner::PlannerBinding> planner_;
    std::vector<int> model_to_robot_;     // Model joint -> robot joint, for planner trajectories.
    std::size_t planner_clip_index_ = 0;  // Extra clip filled from planner trajectories.
    bool planner_owned_ = false;          // The active clip was selected by the planner.
    bool planner_continuous_ = false;     // Following a realtime trajectory on the RL timeline.
    bool latent_active_ = false;          // The decoder input comes from a planner's latent.
    int latent_rows_ = 0;
    int latent_aux_dim_ = 0;
    double latent_fps_ = 50.0;
    double latent_start_s_ = 0.0;         // RL time of row 0.
    std::vector<float> latent_values_;    // Rows x latent dimension.
    std::vector<float> latent_aux_;       // Rows x auxiliary joints; empty without targets.
    bool smpl_active_ = false;            // The encoder input comes from a planner's human pose window.
    std::vector<float> smpl_joints_;      // Frames x joints x 3.
    std::vector<float> smpl_root_quat_;   // Frames x wxyz.
    std::vector<float> measured_dof_pos_;  // Latest joint positions in model joint order.
    std::vector<double> aux_target_;      // Auxiliary targets of this step; empty: not commanded.
    std::vector<double> aux_release_source_;  // Targets when the latent was handed back.
    double aux_release_start_s_ = 0.0;
    bool tool_attached_ = false;         // Only planners requesting a detachable tool own its lifetime.
    bool aux_releasing_ = false;          // Auxiliary joints are returning to their defaults.
    Eigen::Quaternionf last_robot_quat_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf heading_offset_ = Eigen::Quaternionf::Identity();
};

std::string ReadReferenceField(const robot_base::YamlFile &yaml,
    const std::string &base,
    const std::string &robot_dir) {
    const auto reference = yaml.Read<std::string>(base + ".reference_file");
    if (!reference || reference->empty()) {
        throw std::runtime_error(
            "[policy_adapter] 缺少 " + base + ".reference_file");
    }
    return ResolvePath(robot_dir, *reference).string();
}

// Depends on a backend that reports takeover, which only the simulation does.
void LoadExternalTakeover(const robot_base::YamlFile &yaml, const std::string &adapter_base, Config *config) {
    const std::string reference = adapter_base + ".applied_reference";
    config->applied_reference.enabled = yaml.Read<bool>(reference + ".enabled").value_or(false);
    if (!config->applied_reference.enabled) return;
    if (config->type != "sonic" || yaml.Read<std::string>("driver.backend").value_or("") != "mujoco") {
        throw std::invalid_argument("[policy_adapter] " + adapter_base +
            ": applied_reference requires sonic and the mujoco backend");
    }
    const auto names = [&yaml](const std::string &key) {
        return yaml.Read<std::vector<std::string>>(key).value_or(std::vector<std::string>{});
    };
    config->applied_reference.joint_names = names("robot_base.joint_names");
    config->applied_reference.allowed_joints = names(reference + ".allowed_joints");
}

}  // namespace

std::string ResolveActionReference(const std::string &robot_dir, const std::string &file) {
    const auto root = fs::weakly_canonical(fs::absolute(robot_dir));
    const auto path = ResolvePath(root.string(), file);
    const auto relative = path.lexically_relative(root);
    if (file.empty() || relative.empty() || relative == "." || *relative.begin() == "..")
        throw std::runtime_error("action reference_file must be inside the robot directory: " + file);
    // A simulation-only policy may not be installed on the hardware profile.
    if (fs::exists(path) && !fs::is_regular_file(path))
        throw std::runtime_error("action reference_file is not a regular file: " + file);
    return path.string();
}

Config LoadConfig(const std::string &yaml_path,
    const std::string &policy_name,
    const std::string &robot_dir) {
    const robot_base::YamlFile yaml = robot_base::YamlFile::Load(yaml_path);
    const std::string policy_base =
        "rl_policy.onnx_infer.policies." + policy_name;
    std::string adapter_base = policy_base + ".policy_adapter";

    Config config;
    if (yaml.Contains(policy_base + ".perception_input")) {
        auto &p = config.perceptive;
        p.config_path = yaml_path;
        p.robot_dir = robot_dir;
        p.adapter_base = policy_base + ".perception_input";
        p.stream = yaml.Read<std::string>(p.adapter_base + ".stream").value();
        p.endpoint = yaml.Read<std::string>(p.stream + ".endpoint").value();
        p.clock = yaml.Read<std::string>(p.stream + ".clock").value();
        p.timeout_s = yaml.Read<double>(p.stream + ".timeout_s").value();
        p.dt = yaml.Read<double>("rl_policy.rl_dt").value_or(.02) *
            yaml.Read<int>(policy_base + ".infer_decimation").value_or(1);
        const double expected = yaml.Read<double>(p.adapter_base + ".frequency_hz").value();
        if (!std::isfinite(expected) || expected <= 0 || !std::isfinite(p.dt) || std::abs(p.dt * expected - 1) > 1e-6)
            throw std::runtime_error("perceptive policy frequency differs from the configured inference rate");
    }
    auto type = yaml.Read<std::string>(adapter_base + ".type");
    if (!type) {
        // 兼容迁移期间已有的 tracker 节点。
        adapter_base = policy_base + ".tracker";
        type = yaml.Read<std::string>(adapter_base + ".type");
    }
    if (type) {
        config.type = *type;
        const auto *entry = FindAdapter(config.type);
        if (!entry) throw std::runtime_error("[policy_adapter] 不支持的 type: " + config.type);
        if (!entry->supports_planners &&
            (yaml.Contains(adapter_base + ".planners") || yaml.Contains(adapter_base + ".auto_planner"))) {
            throw std::runtime_error("[policy_adapter] " + config.type + " does not support planners");
        }
        if (entry->settings == AdapterType::Settings::Common) {
            config.motion_fps = yaml.Read<double>(adapter_base + ".motion_fps").value_or(50.0);
            config.auxiliary_joints = robot_base::AuxiliaryJoints::FromYaml(yaml);
            if (entry->supports_planners)
                config.planners = motion_planner::LoadHostConfig(yaml_path, policy_name, robot_dir, config.motion_fps);
            if (entry->load) entry->load(yaml, adapter_base, robot_dir, config);
            return config;
        }
        if (config.type == "instinctmj") {
            auto &cfg = config.instinct;
            if (!config.HasPerception()) throw std::runtime_error("InstinctMJ requires perception_input");
            const auto signs = yaml.Read<std::vector<double>>(adapter_base + ".joint_signs").value();
            cfg.signs.assign(signs.begin(), signs.end());
            cfg.waist = yaml.Read<std::vector<int>>(adapter_base + ".waist_yaw_roll_pitch").value();
            if (yaml.Contains(adapter_base + ".planners"))
                cfg.waist_offset = yaml.Read<std::vector<double>>(adapter_base + ".waist_offset").value();
            const auto gate = adapter_base + ".handoff.";
            cfg.knees = yaml.Read<std::vector<int>>(gate + "knees").value();
            cfg.tilt = yaml.Read<double>(gate + "max_tilt").value();
            cfg.knee = yaml.Read<double>(gate + "max_knee").value();
            cfg.height = yaml.Read<double>(gate + "min_height").value();
            cfg.gyro = yaml.Read<double>(gate + "max_gyro").value();
            cfg.settle = yaml.Read<double>(gate + "settle_s").value();
            cfg.timeout = yaml.Read<double>(gate + "timeout_s").value();
            for (double v : {cfg.tilt, cfg.knee, cfg.height, cfg.gyro, cfg.settle, cfg.timeout})
                if (!std::isfinite(v) || v <= 0) throw std::runtime_error("invalid handoff parameters");
            const auto dt = yaml.Read<double>("rl_policy.rl_dt").value() *
                yaml.Read<int>(policy_base + ".infer_decimation").value_or(1);
            if (std::abs(dt - .02) > 1e-8) throw std::runtime_error("InstinctMJ requires 50 Hz");
        }
        if (config.type == "supermimic") {
            config.supermimic = LoadSupermimicConfig(yaml_path, adapter_base);
        }
        if (config.type == "history_actor") {
            config.history_actor = LoadHistoryActorConfig(yaml_path, adapter_base, robot_dir);
            return config;
        }
        if (config.type == "bfm_zero") {
            auto &b = config.bfm_zero;
            b.latent_term = yaml.Read<std::string>(adapter_base + ".latent_term").value();
            b.previous_action_term = yaml.Read<std::string>(adapter_base + ".previous_action_term").value();
            b.action_multiplier = yaml.Read<double>(adapter_base + ".action_multiplier").value();
            b.handoff_max_tilt = yaml.Read<double>(adapter_base + ".handoff_max_tilt").value();
            b.handoff_max_gyro = yaml.Read<double>(adapter_base + ".handoff_max_gyro").value();
            b.handoff_settle_s = yaml.Read<double>(adapter_base + ".handoff_settle_s").value();
            const auto limits = adapter_base + ".sim_only_action_limits";
            if (yaml.Contains(limits)) {
                const auto roll = yaml.Read<double>(limits + ".max_roll").value_or(0);
                const auto pitch = yaml.Read<double>(limits + ".max_pitch").value_or(0);
                b.recovery_timeout_s = yaml.Read<double>(limits + ".recovery_timeout_s").value_or(0);
                for (double value : {roll, pitch, b.recovery_timeout_s}) {
                    if (!std::isfinite(value) || value <= 0)
                        throw std::invalid_argument(limits + " requires positive roll, pitch and recovery timeout");
                }
                b.sim_only_action_limits = std::array<double, 2>{roll, pitch};
            }
            const auto key = adapter_base + ".velocity_smoothing_joint";
            if (yaml.Contains(key)) {
                const auto name = yaml.Read<std::string>(key);
                const auto joints = yaml.Read<std::vector<std::string>>("robot_base.joint_names");
                if (!name || name->empty() || !joints ||
                    std::count(joints->begin(), joints->end(), *name) != 1)
                    throw std::invalid_argument(key + " must name one unique robot joint");
                b.velocity_smoothing_joint = std::find(joints->begin(), joints->end(), *name) - joints->begin();
            }
        }
        if (config.type == "stance_motion") {
            config.stance_motion = LoadStanceMotionConfig(yaml_path, adapter_base, robot_dir);
            if (!yaml.Read<std::string>(adapter_base + ".joint_trajectory.catalog")) return config;
        }
        if (config.type == "joint_trajectory" || config.type == "stance_motion") {
            const std::string trajectory_base = config.type == "stance_motion"
                ? adapter_base + ".joint_trajectory" : adapter_base;
            const std::string catalog_base = yaml.Read<std::string>(
                trajectory_base + ".catalog").value_or(trajectory_base);
            auto &trajectory = config.joint_trajectory;
            trajectory.applied_action_term = yaml.Read<std::string>(
                trajectory_base + ".applied_action_term").value_or(
                    config.type == "stance_motion" ? "" : "applied_action");
            trajectory.blend_in_duration = yaml.Read<double>(
                trajectory_base + ".blend_in_duration").value_or(
                    yaml.Read<double>(catalog_base + ".blend_in_duration")
                        .value_or(0.25));
            trajectory.blend_out_duration = yaml.Read<double>(
                trajectory_base + ".blend_out_duration").value_or(
                    yaml.Read<double>(catalog_base + ".blend_out_duration")
                        .value_or(0.25));
            trajectory.measured_entry_max_velocity = yaml.Read<double>(
                trajectory_base + ".measured_entry_max_velocity").value_or(
                    yaml.Read<double>(catalog_base + ".measured_entry_max_velocity").value_or(0.0));
            trajectory.linear_blend = yaml.Read<bool>(
                trajectory_base + ".linear_blend").value_or(
                    yaml.Read<bool>(catalog_base + ".linear_blend").value_or(false));
            const double default_fps = yaml.Read<double>(
                catalog_base + ".motion_fps").value_or(50.0);
            const double default_speed = yaml.Read<double>(
                catalog_base + ".playback_speed").value_or(1.0);
            const bool default_hold = yaml.Read<bool>(
                catalog_base + ".hold_last_frame").value_or(false);
            const auto action_names = yaml.Read<std::vector<std::string>>(
                catalog_base + ".action_names")
                    .value_or(std::vector<std::string>{});
            for (const auto &name : action_names) {
                const std::string action_base =
                    catalog_base + ".actions." + name;
                JointTrajectoryActionConfig action;
                action.name = name;
                const auto file = yaml.Read<std::string>(
                    action_base + ".file");
                if (!file || file->empty()) {
                    throw std::runtime_error(
                        "[policy_adapter] 缺少 " + action_base + ".file");
                }
                action.file = ResolvePath(robot_dir, *file).string();
                action.joint_indices = yaml.Read<std::vector<int>>(
                    action_base + ".joint_indices")
                        .value_or(std::vector<int>{});
                action.motion_fps = yaml.Read<double>(
                    action_base + ".motion_fps").value_or(default_fps);
                action.playback_speed = yaml.Read<double>(
                    action_base + ".playback_speed").value_or(default_speed);
                action.hold_last_frame = yaml.Read<bool>(
                    action_base + ".hold_last_frame").value_or(default_hold);
                action.max_hold_duration = yaml.Read<double>(
                    action_base + ".max_hold_duration").value_or(0.0);
                for (const auto *key : {"kp", "kd"}) {
                    auto &gains = std::string(key) == "kp" ? action.kp : action.kd;
                    gains = yaml.Read<std::vector<double>>(action_base + "." + key).value_or(
                        yaml.Read<std::vector<double>>(catalog_base + "." + key)
                            .value_or(std::vector<double>{}));
                }
                trajectory.actions.push_back(std::move(action));
            }
            return config;
        }
        LoadExternalTakeover(yaml, adapter_base, &config);
        config.motion_fps =
            yaml.Read<double>(adapter_base + ".motion_fps").value_or(50.0);
        config.playback_speed = yaml.Read<double>(
            adapter_base + ".playback_speed").value_or(1.0);
        config.loop =
            yaml.Read<bool>(adapter_base + ".loop").value_or(false);
        config.loop_pause = yaml.Read<double>(
            adapter_base + ".loop_pause").value_or(0.0);
        const std::string encoder_base = adapter_base + ".encoder";
        const auto encoder_model = yaml.Read<std::string>(encoder_base + ".model_path");
        if (encoder_model && !encoder_model->empty()) {
            if (config.type != "sonic" && config.type != "supermimic" && config.type != "bfm_zero") {
                throw std::runtime_error("[policy_adapter] encoder requires sonic, supermimic or bfm_zero");
            }
            auto &encoder = config.encoder;
            encoder.model_path = ResolvePath(robot_dir, *encoder_model).string();
            encoder.observation_term = yaml.Read<std::string>(
                encoder_base + ".observation_term").value_or("sonic_latent");
            encoder.latent_dim = yaml.Read<int>(encoder_base + ".latent_dim").value_or(
                config.type == "bfm_zero" ? 0 : (config.type == "supermimic" ? 32 : 64));
            encoder.layout = yaml.Read<std::string>(encoder_base + ".layout").value_or("release");
            if (encoder.layout != "release" && encoder.layout != "v1_1") {
                throw std::runtime_error("[policy_adapter] " + encoder_base +
                    ".layout 只支持 release 和 v1_1");
            }
            encoder.latent_space = yaml.Read<std::string>(encoder_base + ".latent_space").value_or("");
            encoder.runtime.provider = yaml.Read<std::string>(
                encoder_base + ".runtime.provider").value_or("cpu");
            encoder.runtime.threads = yaml.Read<int>(encoder_base + ".runtime.threads").value_or(1);
            encoder.runtime.affinity = yaml.Read<std::string>(
                encoder_base + ".runtime.affinity").value_or("");
            encoder.runtime.worker_sched = yaml.Read<std::string>(
                encoder_base + ".runtime.worker_sched").value_or("");
            encoder.runtime.worker_priority = yaml.Read<int>(
                encoder_base + ".runtime.worker_priority").value_or(0);
            encoder.runtime.ort_spinning = yaml.Read<bool>(
                encoder_base + ".runtime.ort_spinning").value_or(false);
            encoder.runtime.warmup_runs = yaml.Read<int>(
                encoder_base + ".runtime.warmup_runs").value_or(0);
            encoder.runtime.ep_dump_subgraphs = yaml.Read<bool>(
                encoder_base + ".runtime.ep_dump_subgraphs").value_or(false);
            encoder.runtime.ep_profile_prefix = yaml.Read<std::string>(
                encoder_base + ".runtime.ep_profile_prefix").value_or("");
            encoder.runtime.ep_options = yaml.Read<std::map<std::string, std::string>>(
                encoder_base + ".runtime.ep_options").value_or(std::map<std::string, std::string>{});
        }
        if (yaml.Read<std::string>(adapter_base + ".planner.model_path") ||
            yaml.Read<bool>(adapter_base + ".planner.enabled")) {
            throw std::runtime_error("[policy_adapter] " + adapter_base +
                ".planner 已不再支持：请在顶层 motion_planners 下登记规划器，并在 " +
                adapter_base + ".planners 中引用");
        }
        config.planners = motion_planner::LoadHostConfig(
            yaml_path, policy_name, robot_dir, config.motion_fps);
        if (config.type == "bfm_zero" && config.planners.Enabled()) {
            auto &bfm = config.bfm_zero;
            const auto skeleton = yaml.Read<std::string>(encoder_base + ".skeleton");
            if (!config.encoder.Enabled() || !skeleton || skeleton->empty())
                throw std::runtime_error("[policy_adapter] BFM-Zero planners require encoder.model_path and skeleton");
            bfm.skeleton = ResolvePath(robot_dir, *skeleton).string();
            bfm.frames = yaml.Read<int>(encoder_base + ".frames").value_or(0);
            bfm.window = yaml.Read<int>(encoder_base + ".window_size").value_or(0);
            const auto tracking = adapter_base + ".straight_tracking";
            if (yaml.Contains(tracking)) {
                std::vector<bool> used(config.planners.planners.front().context.num_dof);
                auto pair = [&](const std::string &key) {
                    const auto indices = yaml.Read<std::vector<int>>(tracking + "." + key);
                    if (!indices || indices->size() != 2)
                        throw std::invalid_argument(tracking + "." + key + " requires left and right indices");
                    for (int i : *indices) {
                        if (i < 0 || static_cast<size_t>(i) >= used.size() || used[i])
                            throw std::invalid_argument("Invalid or duplicate joint in " + tracking);
                        used[i] = true;
                    }
                    return std::array<int, 2>{indices->front(), indices->back()};
                };
                bfm.straight_tracking = Config::BfmZeroConfig::StraightTracking{
                    pair("hip_pitch"), pair("knee"), pair("hip_yaw")};
            }
        }
        config.auxiliary_joints = robot_base::AuxiliaryJoints::FromYaml(yaml);
        const auto catalog = yaml.Read<std::string>(
            adapter_base + ".catalog");
        if (config.planners.Enabled() && (!catalog || catalog->empty())) {
            throw std::runtime_error("[policy_adapter] " + adapter_base +
                ".planners 需要同时配置 catalog 提供待命参考");
        }
        if (entry->supports_planners && catalog && !catalog->empty()) {
            const std::string catalog_base = *catalog;
            auto &motion_catalog = config.reference_motion_catalog;
            motion_catalog.transition_duration = yaml.Read<double>(
                adapter_base + ".transition_duration").value_or(
                    yaml.Read<double>(
                        catalog_base + ".transition_duration")
                            .value_or(0.25));
            const double default_fps = yaml.Read<double>(
                catalog_base + ".motion_fps").value_or(config.motion_fps);
            const double default_speed = yaml.Read<double>(
                catalog_base + ".playback_speed").value_or(
                    config.playback_speed);
            const bool default_loop = yaml.Read<bool>(
                catalog_base + ".loop").value_or(config.loop);
            const double default_loop_pause = yaml.Read<double>(
                catalog_base + ".loop_pause").value_or(config.loop_pause);
            auto action_names = yaml.Read<std::vector<std::string>>(
                catalog_base + ".action_names")
                    .value_or(std::vector<std::string>{});
            if (action_names.empty()) {
                throw std::runtime_error(
                    "[policy_adapter] 动作目录不能为空: " +
                    catalog_base);
            }
            motion_catalog.default_action = yaml.Read<std::string>(
                adapter_base + ".default_action").value_or(
                    yaml.Read<std::string>(
                        catalog_base + ".default_action")
                            .value_or(action_names.front()));
            const auto standby_path = catalog_base + ".actions." + motion_catalog.default_action + ".enabled_in";
            // The operator menu need not offer the internal goal used on reset and cancel.
            if (config.type == "bfm_zero" && std::find(action_names.begin(), action_names.end(),
                    motion_catalog.default_action) == action_names.end())
                action_names.push_back(motion_catalog.default_action);
            if (!robot_base::EnvironmentSet::FromYaml(yaml, standby_path).Covers(
                    robot_base::EnvironmentSet::FromYaml(yaml, policy_base + ".enabled_in"))) {
                throw std::runtime_error(standby_path + " must cover every environment of " + policy_name);
            }
            // The operator service starts these through their planner; they have no motion file.
            const auto planner_actions = runtime_config::LoadActionPlanners(yaml, catalog_base);
            if (planner_actions.count(motion_catalog.default_action)) {
                throw std::runtime_error("[policy_adapter] 待命动作必须使用动作文件，不能由规划器执行: " +
                    catalog_base + ".actions." + motion_catalog.default_action);
            }
            for (const auto &name : action_names) {
                if (planner_actions.count(name)) continue;
                const std::string action_base =
                    catalog_base + ".actions." + name;
                ReferenceMotionConfig action;
                action.name = name;
                if (config.bfm_zero.sim_only_action_limits && name != motion_catalog.default_action) {
                    const auto env = robot_base::EnvironmentSet::FromYaml(yaml, action_base + ".enabled_in");
                    if (env.simulation && !env.real) config.bfm_zero.sim_only_actions.insert(name);
                }
                const auto file = yaml.Read<std::string>(
                    action_base + ".file");
                if (!file || file->empty()) {
                    throw std::runtime_error(
                        "[policy_adapter] 缺少 " + action_base + ".file");
                }
                action.file = ResolvePath(robot_dir, *file).string();
                action.motion_fps = yaml.Read<double>(
                    action_base + ".motion_fps").value_or(default_fps);
                action.playback_speed = yaml.Read<double>(
                    action_base + ".playback_speed").value_or(default_speed);
                action.loop = yaml.Read<bool>(
                    action_base + ".loop").value_or(default_loop);
                action.loop_pause = yaml.Read<double>(
                    action_base + ".loop_pause").value_or(
                        default_loop_pause);
                action.cancel_transition_duration = yaml.Read<double>(
                    action_base + ".cancel_transition_duration");
                if (config.type == "bfm_zero" && yaml.Contains(action_base + ".hold_duration_s")) {
                    action.hold_duration_s = yaml.Read<double>(action_base + ".hold_duration_s").value_or(-1);
                    if (!std::isfinite(action.hold_duration_s) || action.hold_duration_s <= 0 ||
                        action.name == motion_catalog.default_action)
                        throw std::invalid_argument("Invalid " + action_base + ".hold_duration_s");
                }
                if (action.name == motion_catalog.default_action) {
                    config.reference_file = action.file;
                }
                motion_catalog.actions.push_back(std::move(action));
            }
            if (config.reference_file.empty()) {
                throw std::runtime_error(
                    "[policy_adapter] default_action 不在动作目录中: " +
                    motion_catalog.default_action);
            }
        } else if ((config.type != "supermimic" && config.type != "instinctmj") ||
            yaml.Read<std::string>(adapter_base + ".reference_file")) {
            // InstinctMJ may receive its reference from a menu action at switch time.
            config.reference_file =
                ReadReferenceField(yaml, adapter_base, robot_dir);
        }
        const auto start_mode = yaml.Read<std::string>(
            adapter_base + ".start_mode").value_or("auto");
        if (start_mode != "auto" && start_mode != "manual") {
            throw std::runtime_error(
                "[policy_adapter] start_mode 必须为 auto 或 manual");
        }
        config.manual_start = start_mode == "manual";
        config.anchor_body_index = yaml.Read<int>(
            adapter_base + ".anchor_body_index").value_or(-1);
        config.anchor_waist_joint_indices = yaml.Read<std::vector<int>>(
            adapter_base + ".anchor_waist_joint_indices")
                .value_or(std::vector<int>{});
        config.anchor_yaw_align = yaml.Read<bool>(
            adapter_base + ".anchor_yaw_align").value_or(true);
        config.anchor_xy_align = yaml.Read<bool>(
            adapter_base + ".anchor_xy_align").value_or(false);
        config.future_frames = yaml.Read<int>(
            adapter_base + ".future_frames").value_or(0);
        config.future_step = yaml.Read<int>(
            adapter_base + ".future_step").value_or(1);
        config.future_steps = yaml.Read<std::vector<int>>(
            adapter_base + ".future_steps").value_or(std::vector<int>{});
        config.reference_action.joint_indices =
            yaml.Read<std::vector<int>>(
                adapter_base + ".reference_action.joint_indices")
                .value_or(std::vector<int>{});
        config.reference_action.residual_scale = yaml.Read<double>(
            adapter_base + ".reference_action.residual_scale")
                .value_or(0.0);
        config.reference_action.residual_clip = yaml.Read<double>(
            adapter_base + ".reference_action.residual_clip")
                .value_or(1.0);
        return config;
    }

    // 兼容原有 unitree_rl_mjlab 平铺字段；新配置统一使用 policy_adapter。
    const auto motion_file =
        yaml.Read<std::string>(policy_base + ".motion_file");
    if (!motion_file || motion_file->empty()) {
        return config;
    }
    config.type = "mjlab";
    config.reference_file = ResolvePath(robot_dir, *motion_file).string();
    config.motion_fps =
        yaml.Read<double>(policy_base + ".motion_fps").value_or(50.0);
    config.playback_speed = yaml.Read<double>(
        policy_base + ".motion_playback_speed").value_or(1.0);
    config.loop =
        yaml.Read<bool>(policy_base + ".motion_loop").value_or(false);
    config.loop_pause = yaml.Read<double>(
        policy_base + ".motion_loop_pause").value_or(0.0);
    config.anchor_body_index = yaml.Read<int>(
        policy_base + ".anchor_body_index").value_or(-1);
    config.anchor_waist_joint_indices = yaml.Read<std::vector<int>>(
        policy_base + ".anchor_waist_joint_indices")
            .value_or(std::vector<int>{});
    config.anchor_yaw_align = yaml.Read<bool>(
        policy_base + ".anchor_yaw_align").value_or(true);
    config.anchor_xy_align = yaml.Read<bool>(
        policy_base + ".anchor_xy_align").value_or(false);
    return config;
}

namespace {

const bool registered = [] {
    const auto builtin = [](const char *name, AdapterType::Factory create, bool supports_planners = false) {
        RegisterAdapter(name, {std::move(create), {}, supports_planners, AdapterType::Settings::Legacy});
    };
    builtin("instinctmj", [](const Config &cfg, const rl_policy::PolicyExecutorConfig &policy)
            -> std::unique_ptr<PolicyAdapter> {
#ifdef HAS_PERCEPTIVE_POLICY
        return CreateInstinctMJPolicyAdapter(cfg, policy);
#else
        (void)cfg;
        (void)policy;
        throw std::runtime_error("InstinctMJ requires perception support");
#endif
    }, true);
    builtin("supermimic", [](const auto &cfg, const auto &policy) {
        return std::make_unique<SupermimicPolicyAdapter>(cfg, policy);
    }, true);
    builtin("bfm_zero", CreateBfmZeroAdapter, true);
    builtin("stance_motion", CreateStanceMotionPolicyAdapter);
    builtin("history_actor", CreateHistoryActorPolicyAdapter);
    const auto tracking = [](AdapterType::Factory factory) {
        return [factory](const Config &config, const rl_policy::PolicyExecutorConfig &policy) {
            if (config.manual_start)
                throw std::runtime_error("[policy_adapter] manual start 当前仅支持 MJLab 参考播放");
            if (config.reference_action.Enabled())
                throw std::runtime_error("[policy_adapter] reference_action 仅适用于 MJLab adapter");
            return factory(config, policy);
        };
    };
    builtin("joint_trajectory", tracking(CreateJointTrajectoryPolicyAdapter));
    for (const auto *name : {"mjlab", "mjlab_tracking"}) {
        builtin(name, [](const auto &cfg, const auto &policy) {
            return std::make_unique<MjlabPolicyAdapter>(cfg, policy);
        });
    }
    builtin("protomotions", tracking([](const auto &cfg, const auto &policy) {
        return std::make_unique<ProtomotionsPolicyAdapter>(cfg, policy);
    }));
    builtin("sonic", tracking([](const auto &cfg, const auto &policy) {
        return std::make_unique<SonicPolicyAdapter>(cfg, policy);
    }), true);
    return true;
}();

std::unique_ptr<PolicyAdapter> CreateBehavior(const Config &config,
        const rl_policy::PolicyExecutorConfig &policy_config) {
    if (config.type.empty()) return nullptr;
    const auto *entry = FindAdapter(config.type);
    if (!entry) throw std::runtime_error("[policy_adapter] 不支持的 type: " + config.type);
    return entry->create(config, policy_config);
}

}  // namespace

std::unique_ptr<PolicyAdapter> Create(const Config &config, const rl_policy::PolicyExecutorConfig &policy_config) {
    auto behavior = CreateBehavior(config, policy_config);
    if (!config.HasPerception()) return behavior;
#ifdef HAS_PERCEPTIVE_POLICY
    return CreatePerceptivePolicyAdapter(config, policy_config, std::move(behavior));
#else
    throw std::runtime_error("perception_input is disabled in this build");
#endif
}
}  // namespace policy_adapter
}  // namespace behavior_manager
