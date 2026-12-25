/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file action_models.cpp
 * @brief VLA 推理库和动作段回放两种动作模型
 */

#include "action_models.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17)
#include <map>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "cnpy.h"

#ifdef HAS_LIBVLA
#include "vla_service.h"
#endif

namespace vla_runtime {
namespace {

class ReplayModel final : public ActionModel {
public:
    ReplayModel(const std::string &npz_path, double latency_ms) : latency_ms_(latency_ms) {
        if (!std::isfinite(latency_ms) || latency_ms < 0.0) {
            throw std::runtime_error("[vla_runtime] 回放延迟必须为非负有限数");
        }
        if (!std::filesystem::is_regular_file(npz_path)) {
            throw std::runtime_error("[vla_runtime] 回放文件不存在: " + npz_path);
        }
        for (auto &[name, array] : cnpy::npz_load(npz_path)) {
            if (array.word_size != sizeof(float) || array.shape.size() != 3 || array.fortran_order ||
                array.shape[0] == 0 || array.shape[1] == 0 || array.shape[2] == 0) {
                throw std::runtime_error("[vla_runtime] 回放文件的数组 " + name +
                    " 须为 [段数, 步数, 通道数] 的 float32");
            }
            if (fields_.empty()) {
                chunks_ = array.shape[0];
                steps_ = array.shape[1];
            } else if (array.shape[0] != chunks_ || array.shape[1] != steps_) {
                throw std::runtime_error("[vla_runtime] 回放文件各数组的段数和步数须相同: " + name);
            }
            const float *data = array.data<float>();
            for (std::size_t i = 0; i < array.num_vals; ++i) {
                if (!std::isfinite(data[i])) {
                    throw std::runtime_error("[vla_runtime] 回放文件的数组 " + name + " 含非有限值");
                }
            }
            fields_[name] = {array.shape[2], std::vector<float>(data, data + array.num_vals)};
        }
        if (fields_.empty()) throw std::runtime_error("[vla_runtime] 回放文件没有数组: " + npz_path);
    }

    ModelOutput Predict(const ModelInput &) override {
        if (next_ >= chunks_) throw std::runtime_error("the replay has no more chunks");
        if (latency_ms_ > 0.0) {
            std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(latency_ms_));
        }
        ModelOutput output;
        output.steps = steps_;
        for (const auto &[name, field] : fields_) {
            const std::size_t size = steps_ * field.channels;
            const auto begin = field.values.begin() + static_cast<std::ptrdiff_t>(next_ * size);
            output.fields[name].assign(begin, begin + static_cast<std::ptrdiff_t>(size));
        }
        ++next_;
        return output;
    }

    bool Finished() const override { return next_ >= chunks_; }

private:
    struct Field {
        std::size_t channels = 0;
        std::vector<float> values;  // [chunks, steps, channels]
    };

    double latency_ms_ = 0.0;
    std::size_t chunks_ = 0;
    std::size_t steps_ = 0;
    std::size_t next_ = 0;
    std::map<std::string, Field> fields_;
};

#ifdef HAS_LIBVLA
class InferenceModel final : public ActionModel {
public:
    explicit InferenceModel(const vla::ModelConfig &config) : policy_(vla::LoadPolicy(config)) {}

    ModelOutput Predict(const ModelInput &input) override {
        vla::Observation observation;
        observation.cameras[input.camera] = {input.frame.rgb.data(), input.frame.rgb.size(),
            input.frame.width, input.frame.height};
        observation.state = input.state;
        observation.instruction = input.instruction;
        vla::ActionChunk chunk = policy_->Predict(observation);
        ModelOutput output;
        output.steps = chunk.steps;
        output.fields = std::move(chunk.fields);
        return output;
    }

private:
    std::unique_ptr<vla::Policy> policy_;
};
#endif

}  // namespace

bool HasInferenceLibrary() {
#ifdef HAS_LIBVLA
    return true;
#else
    return false;
#endif
}

bool WarmupInferenceModel(const robot_base::YamlFile &yaml, const BridgeConfig &config, ActionModel &model) {
    const std::string base = "vla_runtime.model.warmup";
    if (!yaml.Contains(base)) return false;
    perception::CameraFrame frame;
    frame.width = yaml.Read<int>(base + ".width").value_or(0);
    frame.height = yaml.Read<int>(base + ".height").value_or(0);
    if (frame.width <= 0 || frame.height <= 0 ||
        static_cast<std::size_t>(frame.width) > perception::kCameraMaxPixels / frame.height)
        throw std::runtime_error("[vla_runtime] invalid warmup image size");
    const auto instruction = yaml.Read<std::string>(base + ".instruction").value_or("");
    if (instruction.empty() || instruction.size() > brain_link::kMaxInstructionBytes)
        throw std::runtime_error("[vla_runtime] invalid warmup instruction");
    frame.rgb.resize(3U * frame.width * frame.height);
    brain_link::RobotStateSample sample;
    sample.joint_pos.resize(brain_link::kMaxJoints);
    sample.aux_joint_pos.resize(brain_link::kMaxAuxiliaryJoints);
    std::map<std::string, std::vector<float>> state;
    BuildModelState(config, sample, state);
    const auto discarded = config.convert(model.Predict({frame, config.model_camera, state, instruction}));
    const auto error = discarded.Validate();
    if (!error.empty()) throw std::runtime_error(error);
    return true;
}

std::unique_ptr<ActionModel> LoadInferenceModel(const robot_base::YamlFile &yaml) {
#ifdef HAS_LIBVLA
    const std::string base = "vla_runtime.model";
    const auto backend = yaml.Read<std::string>(base + ".backend").value_or("");
    if (backend.empty()) throw std::runtime_error("[vla_runtime] " + base + ".backend 不能为空");
    const std::filesystem::path robot_dir =
        yaml.ToAbsPath(yaml.Read<std::string>("robot_base.robot_dir").value_or("."));
    const auto model_file = [&](const std::string &key) {
        const auto path = yaml.Read<std::string>(key).value_or("");
        if (path.empty()) throw std::runtime_error("[vla_runtime] " + key + " 不能为空");
        const auto file = (robot_dir / path).lexically_normal();
        if (!std::filesystem::is_regular_file(file)) {
            throw std::runtime_error("[vla_runtime] " + key + " 需要模型文件: " + file.string());
        }
        return file.string();
    };
    vla::ModelConfig config;
    config.backend = backend;
    config.assets = model_file(base + ".assets");
    config.auxiliary = model_file(base + ".auxiliary");
    if (std::filesystem::equivalent(config.assets, config.auxiliary)) {
        throw std::runtime_error("[vla_runtime] " + base + ".assets 和 auxiliary 不能指向同一文件");
    }
    if (const auto seed = yaml.Read<int>(base + ".noise_seed")) {
        if (*seed < 0) throw std::runtime_error("[vla_runtime] " + base + ".noise_seed 不能为负");
        config.noise_seed = static_cast<uint32_t>(*seed);
    }
    return std::make_unique<InferenceModel>(config);
#else
    (void)yaml;
    throw std::runtime_error("[vla_runtime] 当前构建未链接 VLA 推理库（components/model_zoo/vla），"
        "只能用 --replay 回放动作段");
#endif
}

std::unique_ptr<ActionModel> LoadReplayModel(const std::string &npz_path, double latency_ms) {
    return std::make_unique<ReplayModel>(npz_path, latency_ms);
}

}  // namespace vla_runtime
