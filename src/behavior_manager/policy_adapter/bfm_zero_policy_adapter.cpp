/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file bfm_zero_policy_adapter.cpp
 * @brief Catalog of behavior latents and model-specific action feedback.
 */
#include "bfm_zero_policy_adapter.h"
#include "bfm_reference_encoder.h"
#include "motion_planner/planner_binding.h"

#include <Eigen/Core>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace behavior_manager {
namespace policy_adapter {
namespace {
using Status = robot_base::InteractionStatus;
using Request = robot_base::InteractionRequest;

class BfmZeroAdapter final : public PolicyAdapter, private motion_planner::ReferenceSink {
public:
    BfmZeroAdapter(const Config &cfg, const rl_policy::PolicyExecutorConfig &policy)
        : cfg_(cfg.bfm_zero), standby_(cfg.reference_motion_catalog.default_action),
            width_(policy.custom_array_dims.at(cfg_.latent_term)), previous_(policy.action_joint_index.size()) {
        const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
        if (width_ <= 0 || previous_.empty() || cfg_.previous_action_term == cfg_.latent_term ||
            policy.custom_array_dims.at(cfg_.previous_action_term) != static_cast<int>(previous_.size()) ||
            policy.action_blend_ratio != 1 || policy.clip_actions.empty() || !positive(cfg_.action_multiplier) ||
            !positive(cfg_.handoff_max_tilt) || cfg_.handoff_max_tilt >= std::acos(-1.0) / 2 ||
            !positive(cfg_.handoff_max_gyro) || !positive(cfg_.handoff_settle_s))
            throw std::runtime_error("Invalid BFM observation, action or handoff configuration");
        if (cfg_.velocity_smoothing_joint &&
            std::find(policy.action_joint_index.begin(), policy.action_joint_index.end(),
                *cfg_.velocity_smoothing_joint) == policy.action_joint_index.end())
            throw std::invalid_argument("BFM velocity smoothing joint is absent from the policy");
        for (const auto &entry : cfg.reference_motion_catalog.actions) {
            std::ifstream file(entry.file, std::ios::binary | std::ios::ate);
            const std::streamoff bytes = file.tellg();
            const size_t stride = sizeof(float) * static_cast<size_t>(width_);
            if (bytes <= 0 || bytes % stride || bytes > 256 * 1024 * 1024)
                throw std::runtime_error("Invalid BFM latent file: " + entry.file);
            if (entry.hold_duration_s > 0) {
                if (static_cast<size_t>(bytes) != stride || entry.name == standby_)
                    throw std::invalid_argument("Only fixed BFM actions support hold_duration_s");
                durations_.emplace(entry.name, entry.hold_duration_s);
            }
            auto &data = clips_[entry.name];
            data.resize(bytes / sizeof(float));
            file.seekg(0);
            if (!file.read(reinterpret_cast<char *>(data.data()), bytes) ||
                !std::all_of(data.begin(), data.end(), [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("Invalid BFM latent data: " + entry.file);
        }
        if (!clips_.count(standby_) || clips_.at(standby_).size() != static_cast<size_t>(width_))
            throw std::runtime_error("BFM standby requires a fixed goal");
        if (cfg.planners.Enabled()) {
            if (policy.rl_default_pos.size() != previous_.size() || !positive(cfg.motion_fps) ||
                !std::isfinite(cfg.reference_motion_catalog.transition_duration) ||
                cfg.reference_motion_catalog.transition_duration < 0)
                throw std::invalid_argument("Invalid BFM planner timing or joint count");
            for (size_t i = 0; i < previous_.size(); ++i) {
                if (policy.action_joint_index[i] != static_cast<int>(i))
                    throw std::invalid_argument("BFM planner requires robot joint order");
            }
            for (const auto &item : cfg.planners.planners) {
                if (item.category != motion_planner::Category::REALTIME ||
                    item.context.num_dof != static_cast<int>(previous_.size()))
                    throw std::invalid_argument("BFM requires real-time robot trajectories");
            }
            fade_duration_ = cfg.reference_motion_catalog.transition_duration;
            current_.resize(width_);
            source_.resize(width_);
            auto host = cfg.planners;
            // Keep catalog-only operation independent of the optional planner assets.
            host.prepare_trajectory = [this, cfg, policy](const motion_planner::ReferenceTrajectory &traj) {
                if (!encoder_) encoder_ = std::make_unique<BfmReferenceEncoder>(cfg, policy);
                auto frames = Encode(traj);
                return [this, frames = std::move(frames)]() mutable { planned_.swap(frames); };
            };
            motion_planner::ReferenceSink &sink = *this;
            planner_ = std::make_unique<motion_planner::PlannerBinding>(std::move(host), sink);
        }
    }

    const char *Type() const override { return "bfm_zero"; }
    void Reset(const robot_base::RobotData &) override {
        velocity_samples_ = 0;
        heading_locked_ = false;
        steering_.store(0);
        std::fill(previous_.begin(), previous_.end(), 0.f);
        status_ = {};
        recovering_until_ = 0;
        Select(standby_);
        if (planner_) {
            planner_->Reset();
            switching_ = false;
            fading_ = false;
            command_ = {};
            current_ = clips_.at(standby_);
        }
    }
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
    std::optional<std::array<double, 2>> SimulationActionLimits() const override {
        return simulation_goal_ || recovering_until_ > 0 ? cfg_.sim_only_action_limits : std::nullopt;
    }
    void OnInferenceStopped() override {
        if (planner_) planner_->Suspend();
    }
    void FilterObservationVelocity(double time_s, double period_s, std::vector<double> &velocity) override {
        if (!cfg_.velocity_smoothing_joint) return;
        double &value = velocity.at(*cfg_.velocity_smoothing_joint);
        const double raw = value;
        if (!std::isfinite(raw) || !std::isfinite(time_s))
            throw std::invalid_argument("Non-finite BFM velocity sample or timestamp");
        // Start a new window on restart or a missed tick. Keep raw samples, not filtered outputs.
        if (time_s <= velocity_time_ || time_s - velocity_time_ > 1.5 * period_s)
            velocity_samples_ = 0;
        if (velocity_samples_ == 2)
            value = 0.25 * raw + 0.5 * last_velocity_ + 0.25 * older_velocity_;
        else if (velocity_samples_ == 1)
            value = 0.5 * (raw + last_velocity_);
        older_velocity_ = last_velocity_;
        last_velocity_ = raw;
        velocity_time_ = time_s;
        velocity_samples_ = std::min(2, velocity_samples_ + 1);
    }
    void PrepareInputs(const robot_base::RobotData &r, double elapsed, rl_policy::PolicyExecutor &policy) override {
        if (!std::isfinite(elapsed) || elapsed < 0) throw std::invalid_argument("Invalid BFM time");
        if (duration_ > 0) {
            status_.progress = std::clamp((elapsed - started_) / duration_, 0., 1.);
            if (elapsed - started_ >= duration_) FinishGoal(elapsed);
        }
        if (planner_) {
            steering_.store(Steering(r, elapsed), std::memory_order_relaxed);
            planner_->Step(r, command_, elapsed,
                switching_ || active_ != standby_ || recovering_until_ > 0 || (fading_ && !planner_->Following()));
        }
        const auto &data = clips_.at(active_);
        const float *latent = data.data() + cursor_;
        if (planner_) latent = Reference(elapsed, latent);
        policy.SetCustomArray(cfg_.latent_term, latent, width_);
        policy.SetCustomArray(cfg_.previous_action_term, previous_.data(), previous_.size());
        const double up = std::cos(r.rpy[0]) * std::cos(r.rpy[1]);
        const bool stable = !Busy() && active_ == standby_ && up >= std::cos(cfg_.handoff_max_tilt) &&
            std::hypot(r.gyro[0], r.gyro[1], r.gyro[2]) <= cfg_.handoff_max_gyro;
        if (!stable) stable_since_ = -1;
        else if (stable_since_ < 0) stable_since_ = elapsed;
        ready_ = stable && elapsed - stable_since_ >= cfg_.handoff_settle_s;
        if (recovering_until_ > 0 && (ready_ || elapsed >= recovering_until_)) {
            recovering_until_ = 0;
            status_.phase = Status::Phase::FINISHED;
        }
        simulation_goal_ = r.environment == robot_base::RuntimeEnvironment::SIMULATION &&
            !Busy() && cfg_.sim_only_actions.count(active_) != 0;
        if (data.size() > static_cast<size_t>(width_)) {
            cursor_ += width_;
            status_.progress = static_cast<float>(cursor_) / data.size();
            if (cursor_ == data.size()) {
                FinishGoal(elapsed);
            }
        }
    }
    void OnAction(std::vector<double> &action) override {
        if (action.size() != previous_.size()) throw std::runtime_error("BFM action dimension mismatch");
        for (size_t i = 0; i < action.size(); ++i) {
            action[i] *= cfg_.action_multiplier;  // PolicyExecutor applied the configured clip.
            previous_[i] = action[i];
        }
    }
    void HandleInteractionRequest(const Request &request, double elapsed) override {
        if (request.operation == Request::Operation::NONE || request.sequence <= status_.sequence) return;
        status_.sequence = request.sequence;
        if (recovering_until_ > 0) {
            status_.request_accepted = request.operation == Request::Operation::CANCEL;
            return;  // Preserve the original recovery deadline on repeated cancels.
        }
        const auto &name = request.operation == Request::Operation::CANCEL ? standby_ : request.action;
        status_.request_accepted = !Busy() && clips_.count(name) != 0;
        status_.action = request.operation == Request::Operation::CANCEL ? active_ : request.action;
        if (!status_.request_accepted) {
            status_.phase = Status::Phase::REJECTED;
            return;
        }
        if (request.operation == Request::Operation::CANCEL) {
            FinishGoal(elapsed);
            return;
        }
        Select(name);
        started_ = elapsed;
        status_.progress = 0;
        status_.phase = HoldingGoal() ? Status::Phase::HOLDING : Status::Phase::PLAYING;
    }
    void PreparePolicySwitch(bool requested, double elapsed) override {
        switching_ = requested;
        if (requested && planner_) planner_->RequestRelease();
        if (requested && active_ != standby_) FinishGoal(elapsed);
    }
    bool ReadyForPolicySwitch() const override { return !Busy() && ready_; }
    Status GetInteractionStatus() const override { return status_; }

private:
    // Only pure forward input defines a line. Release it on any manual turn,
    // stop or discontinuity so the next straight starts at the new pose.
    float Steering(const robot_base::RobotData &r, double time) {
        const double x = r.base_pos[0], y = r.base_pos[1], yaw = r.rpy[2];
        if (!cfg_.straight_tracking || !planner_->Engaged() || switching_ || command_.vx < .1F ||
            command_.vy != 0 || command_.wz != 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
            heading_locked_ = false;
            return 0;
        }
        if (!heading_locked_ || time < last_time_ || time - last_time_ > .2) {
            heading_locked_ = true;
            start_x_ = x;
            start_y_ = y;
            heading_ = yaw;
            last_time_ = time;
            error_ = 0;
        }
        const double dt = time - last_time_;
        last_time_ = time;
        const double delta = std::remainder(heading_ - yaw, 2 * std::acos(-1.0));
        error_ += dt / (.20 + dt) * (delta - error_);
        const double lateral = (x - start_x_) * std::sin(heading_) - (y - start_y_) * std::cos(heading_);
        // Aim back toward the line, limiting the change in desired course to
        // 0.28 rad and the reference hip adjustment to 0.25 rad per leg.
        const double course = std::clamp(lateral, -.28, .28);  // 1 rad/m
        return static_cast<float>(std::clamp(1.6 * (error_ + course), -.25, .25));
    }

    std::vector<float> Encode(const motion_planner::ReferenceTrajectory &traj) {
        const float turn = steering_.load(std::memory_order_relaxed);
        if (turn == 0 || !cfg_.straight_tracking) return encoder_->Encode(traj);
        // BFM removes world yaw. Steer the feet in the reference before computing
        // local features and velocities, leaving the shared gait and motor output intact.
        const auto &leg = *cfg_.straight_tracking;
        auto ref = traj;
        if (ref.num_dof != static_cast<int>(previous_.size()))
            throw std::invalid_argument("BFM straight tracking requires robot joint order");
        const size_t count = std::min(ref.FrameCount(), static_cast<size_t>(cfg_.frames) + 1);
        for (size_t f = 0; f < count; ++f) {
            float *q = ref.joint_pos.data() + f * ref.num_dof;
            // Approximate fore-aft foot separation from hip pitch and knee flexion.
            const float stride = q[leg.hip_pitch[1]] - q[leg.hip_pitch[0]] +
                .45F * (q[leg.knee[1]] - q[leg.knee[0]]);
            const float offset = turn * std::clamp(1.55F * stride, -1.F, 1.F);
            q[leg.hip_yaw[0]] += offset;
            q[leg.hip_yaw[1]] -= offset;
        }
        return encoder_->Encode(ref);
    }

    bool Busy() const { return fading_ || (planner_ && planner_->Engaged()); }

    std::string FollowAction(const std::string &, double) override {
        return "BFM requires an explicit trajectory";
    }
    motion_planner::PlaybackState Playback(double) const override { return {}; }

    std::string FollowTrajectory(const motion_planner::ReferenceTrajectory &trajectory,
        const motion_planner::InstallReference &install, bool finite, bool replace, double elapsed) override {
        if (finite || !install) return "BFM requires a prepared continuous trajectory";
        install();
        plan_start_ = trajectory.start_time_s;
        fps_ = trajectory.fps;
        if (!replace) StartFade(elapsed);
        return {};
    }
    void FollowStandby(double elapsed) override { StartFade(elapsed); }

    void StartFade(double elapsed) {
        source_ = current_;
        fade_start_ = elapsed;
        fading_ = fade_duration_ > 0;
    }

    const float *Reference(double elapsed, const float *target) {
        if (planner_->Following()) {
            // Preserve planner time across delayed publications and replans.
            const double index = std::round((elapsed - plan_start_) * fps_);
            const double last = planned_.size() / width_ - 1;
            target = planned_.data() + static_cast<size_t>(std::clamp(index, 0., last)) * width_;
        }
        if (!fading_ || elapsed - fade_start_ >= fade_duration_) {
            fading_ = false;
            std::copy_n(target, width_, current_.data());
        } else {
            const float t = std::clamp((elapsed - fade_start_) / fade_duration_, 0., 1.);
            Eigen::Map<Eigen::VectorXf> z(current_.data(), width_);
            z = (1 - t) * Eigen::Map<const Eigen::VectorXf>(source_.data(), width_) +
                t * Eigen::Map<const Eigen::VectorXf>(target, width_);
            if (z.squaredNorm() > 1e-12F) z *= std::sqrt(static_cast<float>(width_)) / z.norm();
            else std::copy_n(target, width_, current_.data());
        }
        return current_.data();
    }

    bool HoldingGoal() const {
        return duration_ == 0 && clips_.at(active_).size() == static_cast<size_t>(width_);
    }

    void FinishGoal(double elapsed) {
        // A held ground pose can still be far outside the standing envelope on cancel.
        if (simulation_goal_ && HoldingGoal())
            recovering_until_ = elapsed + cfg_.recovery_timeout_s;
        Select(standby_);
        status_.phase = recovering_until_ > 0 ? Status::Phase::BLEND_OUT : Status::Phase::FINISHED;
        status_.progress = 1;
    }

    void Select(const std::string &name) {
        simulation_goal_ = false;
        active_ = name;
        const auto duration = durations_.find(name);
        duration_ = duration == durations_.end() ? 0.0 : duration->second;
        cursor_ = 0;
        ready_ = false;
        stable_since_ = -1;
    }
    Config::BfmZeroConfig cfg_;
    std::string standby_, active_;
    int width_;
    std::vector<float> previous_;
    int velocity_samples_ = 0;
    double velocity_time_ = 0, last_velocity_ = 0, older_velocity_ = 0;
    std::map<std::string, std::vector<float>> clips_;
    std::map<std::string, double> durations_;
    double started_ = 0, duration_ = 0;
    bool simulation_goal_ = false;
    double recovering_until_ = 0;
    size_t cursor_ = 0;
    bool ready_ = false;
    double stable_since_ = -1;
    Status status_;
    motion_planner::MotionCommand command_;
    bool heading_locked_ = false;
    double start_x_ = 0, start_y_ = 0, heading_ = 0, last_time_ = 0, error_ = 0;
    std::atomic<float> steering_{0};  // Latest correction for the planner worker.
    bool switching_ = false, fading_ = false;
    double fade_duration_ = 0, fade_start_ = 0, plan_start_ = 0, fps_ = 0;
    std::vector<float> planned_, source_, current_;
    std::unique_ptr<BfmReferenceEncoder> encoder_;
    // Destroy the worker before the buffers and encoder used by its callback.
    std::unique_ptr<motion_planner::PlannerBinding> planner_;
};
}  // namespace

std::unique_ptr<PolicyAdapter> CreateBfmZeroAdapter(const Config &config,
    const rl_policy::PolicyExecutorConfig &policy) {
    return std::make_unique<BfmZeroAdapter>(config, policy);
}
}  // namespace policy_adapter
}  // namespace behavior_manager
