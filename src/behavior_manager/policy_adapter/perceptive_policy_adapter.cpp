/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file perceptive_policy_adapter.cpp
 * @brief Bind sensor observations and transformed robot state to registered policy input terms.
 */
#include "perceptive_policy_adapter.h"
#include "observation_input.h"
#include "height_map/height_map.h"
#include <filesystem>  // NOLINT(build/c++17): the SDK requires C++17.
#include <set>
#include "runtime_logger.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <openssl/evp.h>
#include <sstream>
#include <stdexcept>

namespace behavior_manager::policy_adapter {
namespace {
void VerifyModel(const std::string &path, const std::string &expected) {
    if (expected.size() != 64 || !std::all_of(expected.begin(), expected.end(), [](char c) {
            return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
        }))
        throw std::runtime_error("policy needs a lowercase SHA256 digest for: " + path);
    std::ifstream file(path, std::ios::binary);
    if (!file)
        throw std::runtime_error("policy model missing: " + path);
    auto context =
        std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)>(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    if (!context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1)
        throw std::runtime_error("policy SHA256 initialization failed");
    char data[65536];
    while (file.read(data, sizeof(data)) || file.gcount())
        if (EVP_DigestUpdate(context.get(), data, file.gcount()) != 1)
            throw std::runtime_error("policy SHA256 failed");
    if (!file.eof())
        throw std::runtime_error("policy model read failed: " + path);
    unsigned char hash[EVP_MAX_MD_SIZE];
    unsigned int length = 0;
    if (EVP_DigestFinal_ex(context.get(), hash, &length) != 1)
        throw std::runtime_error("policy SHA256 failed");
    std::ostringstream value;
    value << std::hex << std::setfill('0');
    for (unsigned int i = 0; i < length; ++i)
        value << std::setw(2) << int(hash[i]);
    if (expected != value.str())
        throw std::runtime_error("policy model SHA256 mismatch: " + path);
}
class Perceptive final : public PolicyAdapter {
public:
    Perceptive(const Config &cfg, const rl_policy::PolicyExecutorConfig &p, std::unique_ptr<PolicyAdapter> behavior)
        : behavior_(std::move(behavior)), cfg_(cfg.perceptive), yaml_(robot_base::YamlFile::Load(cfg_.config_path)),
        receiver_(cfg_.endpoint, cfg_.timeout_s, perception::LoadObservationSpec(yaml_, cfg_.stream, cfg_.adapter_base)),
        map_(p.action_joint_index),
        defaults_(p.rl_default_pos), scale_(p.action_scale) {
        const auto &b = cfg_.adapter_base;
        if (cfg_.clock != "robot" && cfg_.clock != "sim") throw std::invalid_argument("invalid perception clock domain");
        if (auto sha = yaml_.Read<std::string>(b + ".actor_sha256")) VerifyModel(p.model_path, *sha);
        const auto n = map_.size();
        const auto signs = yaml_.Read<std::vector<double>>(b + ".joint_signs").value_or(std::vector<double>(n, 1));
        signs_.assign(signs.begin(), signs.end());
        if (!n || signs_.size() != n || scale_.size() != n)
            throw std::invalid_argument("invalid policy action mapping");
        const std::set<int> unique(map_.begin(), map_.end());
        if (unique.size() != n || *unique.begin() < 0 || size_t(*unique.rbegin()) >= defaults_.size())
            throw std::invalid_argument("invalid policy joint indices");
        clip_.assign(n, std::numeric_limits<float>::max());
        if (!p.clip_actions.empty() && p.clip_actions.size() != 1 && p.clip_actions.size() != n)
            throw std::invalid_argument("invalid action clipping dimensions");
        for (size_t i = 0; i < n; ++i) {
            if (std::abs(signs_[i]) != 1 || !std::isfinite(scale_[i]) || (p.custom_array_dims.count("applied_action") && scale_[i] == 0) ||
                !std::isfinite(defaults_[map_[i]])) throw std::invalid_argument("invalid policy action scale/default");
            if (!p.clip_actions.empty()) clip_[i] = p.clip_actions[p.clip_actions.size() == 1 ? 0 : i];
        }
        previous_.resize(n);
        model_zero_.resize(n);
        for (size_t i = 0; i < n; ++i) model_zero_[i] = signs_[i] * defaults_[map_[i]];
        pos_.resize(n);
        vel_.resize(n);
        chain_ = yaml_.Read<std::vector<int>>(b + ".imu_chain.joints").value_or(std::vector<int>{});
        const auto axes = yaml_.Read<std::vector<std::string>>(b + ".imu_chain.axes").value_or(std::vector<std::string>{});
        if (axes.size() != chain_.size()) throw std::invalid_argument("IMU chain joint/axis count mismatch");
        for (size_t i = 0; i < axes.size(); ++i) {
            if (chain_[i] < 0 || size_t(chain_[i]) >= defaults_.size()) throw std::invalid_argument("invalid IMU joint index");
            const auto &key = axes[i];
            const auto axis = std::string("xyz").find(key.empty() ? '?' : key.back());
            if (axis == std::string::npos || !(key.size() == 1 || (key.size() == 2 && key.front() == '-')))
                throw std::invalid_argument("IMU chain axis must be x, y, z or a negative axis");
            axes_.push_back((key.size() == 1 ? 1.0 : -1.0) * Eigen::Vector3d::Unit(axis));
        }
        gyro_scale_ = p.ang_vel_scale;
        vel_scale_ = p.dof_vel_scale;
        pos_scale_ = p.dof_pos_scale;
        if (p.custom_array_dims.count("applied_action") && p.action_blend_ratio != 1)
            throw std::invalid_argument("applied_action requires unblended joint targets");
        const auto path = yaml_.Read<std::string>(b + ".encoder.path");
        const int input_size = receiver_.Size();
        sensor_term_ = yaml_.Read<std::string>(b + ".term").value();
        const auto dim = p.custom_array_dims.find(sensor_term_);
        if (dim == p.custom_array_dims.end() || dim->second <= 0 || (!path && dim->second != input_size))
            throw std::invalid_argument("invalid perception observation dimension: " + sensor_term_);
        if (path) {
            rl_policy::PolicyExecutorConfig enc;
            enc.model_path = (std::filesystem::path(cfg_.robot_dir) / *path).string();
            if (auto sha = yaml_.Read<std::string>(b + ".encoder.sha256")) VerifyModel(enc.model_path, *sha);
            enc.runtime = p.runtime;
            const int count = dim->second;
            enc.action_scale = {1};
            enc.action_blend_ratio = 1;
            enc.rl_default_pos.assign(count, 0);
            enc.clip_actions = {1e9};
            enc.action_joint_index.resize(count);
            std::iota(enc.action_joint_index.begin(), enc.action_joint_index.end(), 0);
            enc.custom_array_dims["sensor"] = input_size;
            rl_policy::ObsSegmentConfig segment;
            segment.terms = {"sensor"};
            enc.obs_segments = {segment};
            rl_policy::ModelInputBindingConfig in;
            in.name = yaml_.Read<std::string>(b + ".encoder.input").value();
            in.source = rl_policy::ModelInputSource::OBSERVATION;
            enc.model_io.inputs = {in};
            rl_policy::ModelOutputBindingConfig out;
            out.name = yaml_.Read<std::string>(b + ".encoder.output").value();
            out.target = rl_policy::ModelOutputTarget::ACTION;
            enc.model_io.outputs = {out};
            encoder_ = std::make_unique<rl_policy::PolicyExecutor>();
            encoder_->Init(enc);
            if (encoder_->ObsDim() != input_size || encoder_->ActionDim() != count)
                throw std::invalid_argument("perception encoder dimensions disagree with its configured input/output");
            scratch_.resize(input_size);
            zeros_.resize(count);
            runtime_logging::RecordArtifact("policy_aux_model", "perception_encoder", enc.model_path);
        }
        std::map<std::string, size_t> dimensions{{"link_angular_velocity", 3}, {"link_gravity", 3}, {"mapped_joint_position", n},
            {"mapped_joint_velocity", n}, {"applied_action", n}};
        if (!dimensions.emplace(sensor_term_, size_t(dim->second)).second)
            throw std::invalid_argument("perception observation conflicts with a robot state term: " + sensor_term_);
        for (const auto &[term, stream] : yaml_.Read<std::map<std::string, std::string>>(b + ".additional_streams")
                .value_or(std::map<std::string, std::string>{})) {
            const auto binding = b + ".inputs." + term;
            const auto endpoint = yaml_.Read<std::string>(stream + ".endpoint").value();
            auto input = std::make_unique<perception::ObservationInput>(cfg_.clock == "sim" ?
                yaml_.Read<std::string>(stream + ".sim_endpoint").value_or(endpoint) : endpoint,
                yaml_.Read<double>(stream + ".timeout_s").value_or(cfg_.timeout_s),
                perception::LoadObservationSpec(yaml_, stream, binding));
            if (!dimensions.emplace(term, input->Size()).second)
                throw std::invalid_argument("duplicate perception term: " + term);
            inputs_.emplace(term, std::move(input));
        }
        std::set<std::string> used;
        for (const auto &seg : p.obs_segments) {
            for (const auto &term : seg.terms) {
                used.insert(term);
                const auto declared = p.custom_array_dims.find(term);
                if (!dimensions.count(term)) {
                    if (declared != p.custom_array_dims.end() && !behavior_)
                        throw std::invalid_argument("no provider for observation term: " + term);
                    continue;  // An RL built-in or an input from the underlying behavior.
                }
                if (declared == p.custom_array_dims.end() ||
                    size_t(declared->second) != dimensions.at(term)) throw std::invalid_argument("invalid input term: " + term);
                bound_.insert(term);
            }
            if (!seg.mode.empty() && seg.mode != "none") history_ = std::max(history_, seg.length);
        }
        if (!used.count(sensor_term_)) throw std::invalid_argument("observation does not consume: " + sensor_term_);
        for (const auto &input : inputs_)
            if (!used.count(input.first)) throw std::invalid_argument("unused perception term: " + input.first);
        region_output_ = yaml_.Read<std::string>(b + ".sim_region_output").value_or("");
        if (!region_output_.empty() && cfg_.clock == "sim" && yaml_.Read<bool>("simulation.mujoco.viewer").value_or(false)) {
            if (std::none_of(p.model_io.outputs.begin(), p.model_io.outputs.end(), [&](const auto &out) {
                return out.target == rl_policy::ModelOutputTarget::EXPOSE &&
                    (out.key.empty() ? out.name : out.key) == region_output_;
            })) throw std::invalid_argument("missing exposed simulation region output: " + region_output_);
            const auto endpoint = yaml_.Read<std::string>(cfg_.stream + ".sim_regions_endpoint").value();
            try {
                regions_ = std::make_unique<perception::height_map::RegionPublisher>(endpoint);
            } catch (const std::runtime_error &e) {
                runtime_logging::Log(runtime_logging::Level::kWarning, std::string("MuJoCo foothold overlay disabled: ") + e.what());
            }
        }
        const auto seed = yaml_.Read<std::string>(b + ".history_init").value_or("executor");
        if (seed == "executor") history_ = 1;
        else if (seed != "repeat_first") throw std::invalid_argument("unknown history_init: " + seed);
        if (history_ > 128) throw std::invalid_argument("observation history exceeds supported length");
    }

    const char *Type() const override { return behavior_ ? behavior_->Type() : "perceptive"; }
    void EnableHeldInput() override { hold_ = true; if (behavior_) behavior_->EnableHeldInput(); }
    robot_base::PolicyInputStatus InputStatus() const override {
        const auto sensor = status_.load(std::memory_order_relaxed);
        const auto other = behavior_ ? behavior_->InputStatus() : robot_base::PolicyInputStatus{};
        return {std::max(sensor.frame_age_s, other.frame_age_s), std::max(sensor.history_delay_s, other.history_delay_s)};
    }
    std::string EntryError(const robot_base::RobotData &r) const override {
        auto error = receiver_.Error(r.time, cfg_.clock);
        for (const auto &entry : inputs_) {
            if (!error.empty()) break;
            error = entry.second->Error(r.time, cfg_.clock);
        }
        return error.empty() && behavior_ ? behavior_->EntryError(r) : error;
    }
    std::string PrepareEntry(const robot_base::RobotData &r) override {
        auto error = hold_ ? receiver_.PrimeHeldInput(r.time, cfg_.clock) : receiver_.Error(r.time, cfg_.clock);
        for (const auto &entry : inputs_) {
            if (!error.empty()) break;
            error = hold_ ? entry.second->PrimeHeldInput(r.time, cfg_.clock) : entry.second->Error(r.time, cfg_.clock);
        }
        return error.empty() && behavior_ ? behavior_->PrepareEntry(r) : error;
    }
    void Reset(const robot_base::RobotData &r) override {
        if (behavior_) behavior_->Reset(r);
        ResetObservation();
    }
    void ResetObservation() {
        std::fill(previous_.begin(), previous_.end(), 0);
        status_.store({}, std::memory_order_relaxed);
        first_ = true;
        last_time_ = -1;
    }
    void ResetForHandoff(const robot_base::RobotData &r, const std::vector<double> &targets) override {
        if (behavior_) behavior_->ResetForHandoff(r, targets);
        ResetObservation();
        if (!bound_.count("applied_action")) return;
        if (targets.size() != defaults_.size()) throw std::invalid_argument("handoff joint count mismatch");
        for (size_t i = 0; i < map_.size(); ++i) {
            const auto action = (targets[map_[i]] - defaults_[map_[i]]) / scale_[i];
            if (!std::isfinite(action)) throw std::invalid_argument("non-finite handoff target");
            previous_[i] = std::clamp(action, -clip_[i], clip_[i]);
        }
    }
    rl_policy::PolicyExecutor &SelectExecutor(const std::array<double, 3> &cmd, rl_policy::PolicyExecutor &p) override {
        command_ = cmd;
        if (behavior_ && &behavior_->SelectExecutor(cmd, p) != &p)
            throw std::runtime_error("perception_input bindings require the configured primary executor");
        return p;
    }
    void PrepareInputs(const robot_base::RobotData &r, double elapsed, rl_policy::PolicyExecutor &p) override {
        if (!std::isfinite(r.time) || r.time < last_time_ || r.joint_pos.size() != defaults_.size() ||
            r.joint_vel.size() != r.joint_pos.size()) throw std::runtime_error("invalid perceptive policy state");
        last_time_ = r.time;
        if (behavior_) behavior_->PrepareInputs(r, elapsed, p);
        auto sensor = receiver_.Observe(r.time, cfg_.clock, hold_, regions_ ? &region_stamp_ : nullptr);
        if (regions_) region_executor_ = &p;
        for (const auto &[term, input] : inputs_) {
            const auto obs = input->Observe(r.time, cfg_.clock, hold_);
            p.SetCustomArray(term, obs.stack.data(), obs.stack.size());
            sensor.frame_age_s = std::max(sensor.frame_age_s, obs.frame_age_s);
            sensor.history_delay_s = std::max(sensor.history_delay_s, obs.history_delay_s);
        }
        status_.store({sensor.frame_age_s, sensor.history_delay_s}, std::memory_order_relaxed);
        if (encoder_) {
            encoder_->SetCustomArray("sensor", sensor.stack.data(), sensor.stack.size());
            encoder_->AssembleObs({}, {}, 0, 0, 0, zeros_, zeros_, {1, 0, 0, 0}, {}, cfg_.dt, scratch_);
            encoder_->Infer(scratch_, latent_);
            features_.assign(latent_.begin(), latent_.end());
            p.SetCustomArray(sensor_term_, features_.data(), features_.size());
        } else {
            p.SetCustomArray(sensor_term_, sensor.stack.data(), sensor.stack.size());
        }
        if (bound_.count("link_gravity") || bound_.count("link_angular_velocity")) {
            const Eigen::Quaterniond base(r.base_quat[0], r.base_quat[1], r.base_quat[2], r.base_quat[3]);
            if (!base.coeffs().allFinite() || base.norm() < 1e-9) throw std::runtime_error("invalid IMU quaternion");
            Eigen::Matrix3d relative = Eigen::Matrix3d::Identity();
            Eigen::Vector3d omega(r.gyro[0], r.gyro[1], r.gyro[2]);
            for (size_t i = 0; i < chain_.size(); ++i) {
                omega += relative * axes_[i] * r.joint_vel[chain_[i]];
                relative *= Eigen::AngleAxisd(r.joint_pos[chain_[i]], axes_[i]).toRotationMatrix();
            }
            const Eigen::Vector3f gyro = (relative.transpose() * omega * gyro_scale_).cast<float>();
            const Eigen::Vector3f gravity = (-(base.normalized().toRotationMatrix() * relative).row(2)).cast<float>();
            if (bound_.count("link_angular_velocity")) p.SetCustomArray("link_angular_velocity", gyro.data(), 3);
            if (bound_.count("link_gravity")) p.SetCustomArray("link_gravity", gravity.data(), 3);
        }
        for (size_t i = 0; i < map_.size(); ++i) {
            pos_[i] = (signs_[i] * r.joint_pos[map_[i]] - model_zero_[i]) * pos_scale_;
            vel_[i] = signs_[i] * r.joint_vel[map_[i]] * vel_scale_;
        }
        if (bound_.count("mapped_joint_position")) p.SetCustomArray("mapped_joint_position", pos_.data(), pos_.size());
        if (bound_.count("mapped_joint_velocity")) p.SetCustomArray("mapped_joint_velocity", vel_.data(), vel_.size());
        if (bound_.count("applied_action")) p.SetCustomArray("applied_action", previous_.data(), previous_.size());
        // On entry the training observation repeats the first live frame; use the RL
        // assembler itself to seed history without advancing phase or running inference.
        if (first_) {
            for (int i = 1; i < history_; ++i)
                p.AssembleObs(r.gyro, r.rpy, command_[0], command_[1], command_[2], r.joint_pos,
                    r.joint_vel, r.base_quat, {r.base_vel[0], r.base_vel[1], r.base_vel[2]}, 0, prime_);
            first_ = false;
        }
    }
    void OnAction(std::vector<double> &action) override {
        if (action.size() != previous_.size()) throw std::runtime_error("policy action size mismatch");
        std::copy(action.begin(), action.end(), previous_.begin());
        if (behavior_) behavior_->OnAction(action);
        if (region_executor_) regions_->Send(region_stamp_, region_executor_->GetModelOutput(region_output_));
    }
    bool ReadyForPolicySwitch() const override {
        if (behavior_) return behavior_->ReadyForPolicySwitch();
        return std::abs(command_[0]) + std::abs(command_[1]) + std::abs(command_[2]) < .01;
    }
    void RequestInferenceTermination() override {
        if (encoder_) encoder_->RequestInferenceTermination();
        if (behavior_) behavior_->RequestInferenceTermination();
    }
    std::string ActiveModelName() const override { return behavior_ ? behavior_->ActiveModelName() : std::string{}; }
    void PreparePolicySwitch(bool b, double t) override { if (behavior_) behavior_->PreparePolicySwitch(b, t); }
    bool CanCancelPlayback() const override { return !behavior_ || behavior_->CanCancelPlayback(); }
    bool PlaybackFinished() const override { return behavior_ && behavior_->PlaybackFinished(); }
    bool StartPlayback(double t) override { return behavior_ && behavior_->StartPlayback(t); }
    double InteractionWeight() const override { return behavior_ ? behavior_->InteractionWeight() : 0.; }
    void ApplyJointGains(std::vector<double> &kp, std::vector<double> &kd) const override {
        if (behavior_) behavior_->ApplyJointGains(kp, kd);
    }
    void HandleInteractionRequest(const robot_base::InteractionRequest &r, double t) override {
        if (behavior_) behavior_->HandleInteractionRequest(r, t);
    }
    robot_base::InteractionStatus GetInteractionStatus() const override {
        return behavior_ ? behavior_->GetInteractionStatus() : robot_base::InteractionStatus{};
    }
    void HandlePlannerRequest(const robot_base::PlannerRequest &r) override { if (behavior_) behavior_->HandlePlannerRequest(r); }
    const robot_base::PlannerStatus *PlannerStatus() const override { return behavior_ ? behavior_->PlannerStatus() : nullptr; }
    void OnInferenceStopped() override { if (behavior_) behavior_->OnInferenceStopped(); }

private:
    std::unique_ptr<PolicyAdapter> behavior_;
    Config::PerceptiveConfig cfg_;
    robot_base::YamlFile yaml_;
    perception::ObservationInput receiver_;
    std::map<std::string, std::unique_ptr<perception::ObservationInput>> inputs_;
    std::unique_ptr<rl_policy::PolicyExecutor> encoder_;
    std::string sensor_term_, region_output_;
    perception::FrameStamp region_stamp_;
    std::unique_ptr<perception::height_map::RegionPublisher> regions_;
    rl_policy::PolicyExecutor *region_executor_ = nullptr;
    std::set<std::string> bound_;
    std::vector<int> map_, chain_;
    std::vector<Eigen::Vector3d> axes_;
    std::vector<float> signs_, model_zero_, previous_, pos_, vel_, features_;
    std::vector<double> defaults_, scale_, clip_, zeros_, latent_;
    double gyro_scale_ = 1, vel_scale_ = 1, pos_scale_ = 1;
    Eigen::VectorXf scratch_, prime_;
    bool hold_ = false, first_ = true;
    int history_ = 1;
    double last_time_ = -1;
    std::atomic<robot_base::PolicyInputStatus> status_{};
    std::array<double, 3> command_{};
};
}  // namespace
std::unique_ptr<PolicyAdapter> CreatePerceptivePolicyAdapter(const Config &cfg,
        const rl_policy::PolicyExecutorConfig &policy, std::unique_ptr<PolicyAdapter> behavior) {
    return std::make_unique<Perceptive>(cfg, policy, std::move(behavior));
}
}  // namespace behavior_manager::policy_adapter
