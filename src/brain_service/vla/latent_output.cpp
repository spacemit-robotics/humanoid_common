/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file latent_output.cpp
 * @brief 将 VLA 的命名字段映射为隐变量参考和附属关节目标
 */

#include "vla_bridge.h"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

#include "motion_planner/reference/latent.h"

namespace vla_runtime {
namespace {

struct AuxiliaryField {
    std::string field;
    std::vector<int> joints;
};

struct Mapping {
    double fps = 50.0;
    std::string latent_field;
    std::string latent_space;
    std::vector<AuxiliaryField> auxiliary;
    int dim = 0;
    int aux_dim = 0;
};

motion_reference::Reference Convert(const Mapping &config, const ModelOutput &output) {
    motion_reference::Latent chunk;
    const std::size_t steps = output.steps;
    if (steps == 0 || steps > static_cast<std::size_t>(motion_reference::Latent::kMaxRows)) {
        throw std::runtime_error("the model returned " + std::to_string(steps) + " steps");
    }
    const auto latent = output.fields.find(config.latent_field);
    if (latent == output.fields.end() || latent->second.empty() || latent->second.size() % steps != 0) {
        throw std::runtime_error("the model output has no field " + config.latent_field + " with whole rows");
    }
    if (latent->second.size() / steps > motion_reference::Latent::kMaxDim)
        throw std::runtime_error("latent field is too wide");
    chunk.fps = config.fps;
    chunk.space = config.latent_space;
    chunk.dim = static_cast<int>(latent->second.size() / steps);
    if (config.dim && chunk.dim != config.dim) throw std::runtime_error("model latent dimension mismatch");
    chunk.values = latent->second;
    chunk.aux_dim = config.aux_dim;
    chunk.aux_target_pos.assign(steps * static_cast<std::size_t>(config.aux_dim), 0.0F);
    for (const AuxiliaryField &entry : config.auxiliary) {
        const auto field = output.fields.find(entry.field);
        const std::size_t channels = entry.joints.size();
        if (field == output.fields.end() || field->second.size() != steps * channels) {
            throw std::runtime_error("the model output has no field " + entry.field + " with " +
                std::to_string(channels) + " values per step");
        }
        for (std::size_t row = 0; row < steps; ++row) {
            for (std::size_t channel = 0; channel < channels; ++channel) {
                chunk.aux_target_pos[row * config.aux_dim + entry.joints[channel]] =
                    field->second[row * channels + channel];
            }
        }
    }
    return motion_reference::Reference::Make(std::move(chunk));
}

OutputMapper Load(const robot_base::YamlFile &yaml, const std::string &base, int num_aux,
        motion_reference::Parameters &parameters) {
    Mapping config;
    config.fps = Positive(yaml, base + ".action.fps", config.fps);
    config.latent_field = Required(yaml, base + ".action.latent.field");
    config.latent_space = Required(yaml, base + ".action.latent.space");
    parameters["space"] = config.latent_space;
    const auto dim = base + ".action.latent.dim";
    if (yaml.Contains(dim)) {
        config.dim = yaml.Read<int>(dim).value_or(0);
        if (config.dim < 1 || config.dim > motion_reference::Latent::kMaxDim) Invalid(dim, "invalid width");
        parameters["dim"] = std::to_string(config.dim);
    }
    std::vector<int> covered;
    for (std::size_t i = 0; yaml.Contains(base + ".action.auxiliary[" + std::to_string(i) + "]"); ++i) {
        const std::string path = base + ".action.auxiliary[" + std::to_string(i) + "]";
        AuxiliaryField entry;
        entry.field = Required(yaml, path + ".field");
        if (num_aux == 0) Invalid(path, "需要 robot_base.auxiliary_joints");
        entry.joints = Indices(yaml, path + ".joints", num_aux);
        covered.insert(covered.end(), entry.joints.begin(), entry.joints.end());
        config.auxiliary.push_back(std::move(entry));
    }
    if (!covered.empty()) {
        std::sort(covered.begin(), covered.end());
        for (int joint = 0; joint < num_aux; ++joint) {
            if (static_cast<int>(covered.size()) != num_aux || covered[joint] != joint) {
                Invalid(base + ".action.auxiliary", "须把 " + std::to_string(num_aux) +
                    " 个附属关节各覆盖一次");
            }
        }
        config.aux_dim = num_aux;
        parameters["aux_dim"] = std::to_string(num_aux);
    }
    return [config = std::move(config)](const ModelOutput &output) { return Convert(config, output); };
}

const bool registered = [] {
    RegisterOutput(motion_reference::Latent::kType, Load);
    return true;
}();

}  // namespace
}  // namespace vla_runtime
