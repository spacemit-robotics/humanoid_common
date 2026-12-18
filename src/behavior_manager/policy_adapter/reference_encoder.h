/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file reference_encoder.h
 * @brief Single-input reference encoders shared by motion trackers.
 */
#ifndef REFERENCE_ENCODER_H
#define REFERENCE_ENCODER_H

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "policy_adapter.h"
#include "runtime_logger.h"

namespace behavior_manager {
namespace policy_adapter {

class ReferenceEncoder {
public:
    ReferenceEncoder(const Config::EncoderConfig &settings, std::size_t width,
        const char *input_name, const char *output_name, const char *artifact)
        : observation_(width) {
        if (settings.latent_dim <= 0) throw std::runtime_error("invalid encoder latent dimension");
        rl_policy::PolicyExecutorConfig enc;
        enc.model_path = settings.model_path;
        enc.runtime = settings.runtime;
        enc.rl_default_pos.assign(settings.latent_dim, 0.0);
        enc.action_scale = {1.0};
        enc.strict_obs_dim_check = true;
        enc.custom_array_dims[input_name] = static_cast<int>(width);
        enc.obs_segments = {{{input_name}}};
        enc.model_io.inputs = {{input_name, rl_policy::ModelInputSource::OBSERVATION}};
        enc.model_io.outputs = {{output_name, rl_policy::ModelOutputTarget::ACTION}};
        executor_.Init(enc);
        if (executor_.ActionDim() != settings.latent_dim || executor_.ObsDim() != observation_.size())
            throw std::runtime_error("incompatible encoder dimensions: " + settings.model_path);
        latent_.resize(settings.latent_dim);
        action_.reserve(settings.latent_dim);
        runtime_logging::RecordArtifact("policy_aux_model", artifact, settings.model_path);
        const auto runtime = executor_.GetRuntimeInfo();
        runtime_logging::Log(runtime_logging::Level::kInfo, std::string(artifact) +
            " ready: provider=" + runtime.initialized_provider + ", workers=" + runtime.worker_threads, false);
    }

    void Encode(const std::vector<float> &values) {
        if (values.size() != static_cast<std::size_t>(observation_.size()))
            throw std::runtime_error("incorrect encoder input width");
        std::copy(values.begin(), values.end(), observation_.data());
        executor_.Infer(observation_, action_);
        for (std::size_t i = 0; i < latent_.size(); ++i) {
            latent_[i] = static_cast<float>(action_[i]);
            if (!std::isfinite(latent_[i])) throw std::runtime_error("non-finite encoder output");
        }
    }

    const std::vector<float> &Latent() const { return latent_; }
    void RequestInferenceTermination() { executor_.RequestInferenceTermination(); }
    void ClearInferenceTermination() { executor_.ClearInferenceTermination(); }

private:
    rl_policy::PolicyExecutor executor_;
    Eigen::VectorXf observation_;
    std::vector<double> action_;
    std::vector<float> latent_;
};

}  // namespace policy_adapter
}  // namespace behavior_manager
#endif  // REFERENCE_ENCODER_H
