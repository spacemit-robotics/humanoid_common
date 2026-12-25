/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file vla_bridge.cpp
 * @brief VLA 图像配对与模型推理
 */

#include "vla_bridge.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "runtime_logger.h"
#include "action_models.h"

namespace vla_runtime {
namespace {

using Clock = std::chrono::steady_clock;

constexpr const char *kBase = "vla_runtime";
constexpr double kFrameWaitS = 0.5;          // How long a frame waits for the state stream to catch up.

std::map<std::string, MapperFactory> &Mappers() {
    static std::map<std::string, MapperFactory> factories;
    return factories;
}

}  // namespace

void RegisterOutput(const std::string &type, MapperFactory factory) {
    if (type.empty() || !factory || !Mappers().emplace(type, std::move(factory)).second)
        throw std::invalid_argument("duplicate or invalid VLA mapping: " + type);
}

[[noreturn]] void Invalid(const std::string &path, const std::string &what) {
    throw std::runtime_error("[vla_runtime] " + path + " " + what);
}

std::string Required(const robot_base::YamlFile &yaml, const std::string &path) {
    const std::string value = yaml.Read<std::string>(path).value_or("");
    if (value.empty()) Invalid(path, "未配置");
    return value;
}

double Positive(const robot_base::YamlFile &yaml, const std::string &path, double fallback) {
    const double value = yaml.Read<double>(path).value_or(fallback);
    if (!std::isfinite(value) || value <= 0.0) Invalid(path, "必须为正的有限数");
    return value;
}

std::vector<int> Indices(const robot_base::YamlFile &yaml, const std::string &path, int limit) {
    const auto values = yaml.Read<std::vector<int>>(path).value_or(std::vector<int>{});
    if (values.empty()) Invalid(path, "不能为空");
    for (const int value : values) {
        if (value < 0 || value >= limit) {
            Invalid(path, "的序号须在 0 到 " + std::to_string(limit - 1) + " 之间");
        }
    }
    return values;
}

std::string Fixed(double value, int digits) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(digits) << value;
    return text.str();
}

double Seconds(Clock::duration duration) { return std::chrono::duration<double>(duration).count(); }

BridgeConfig BridgeConfig::FromYaml(const robot_base::YamlFile &yaml) {
    const std::string base = kBase;
    if (!yaml.Contains(base)) Invalid(base, "节点未配置");
    BridgeConfig config;
    config.camera_endpoint = Required(yaml, base + ".camera.endpoint");
    config.model_camera = Required(yaml, base + ".camera.model_input");
    static_cast<brain_runtime::SessionConfig &>(config) =
        brain_runtime::SessionConfig::FromYaml(yaml, base, motion_reference::LegacySchema().id);
    config.pair_tolerance_s = Positive(yaml, base + ".pair_tolerance", config.pair_tolerance_s);

    const int num_dof = yaml.Read<int>("robot_base.num_dof").value_or(0);
    if (num_dof <= 0 || num_dof > brain_link::kMaxJoints) {
        Invalid("robot_base.num_dof", "须在 1 到 " + std::to_string(brain_link::kMaxJoints) + " 之间");
    }
    const int num_aux = static_cast<int>(robot_base::AuxiliaryJoints::FromYaml(yaml).Count());

    std::set<std::string> names;
    for (std::size_t i = 0; yaml.Contains(base + ".state[" + std::to_string(i) + "]"); ++i) {
        const std::string path = base + ".state[" + std::to_string(i) + "]";
        StateGroup group;
        group.name = Required(yaml, path + ".name");
        if (!names.insert(group.name).second) Invalid(path + ".name", "重复: " + group.name);
        const std::string source = Required(yaml, path + ".source");
        if (source == "joint_pos") {
            group.source = StateGroup::Source::JOINT_POS;
            group.indices = Indices(yaml, path + ".indices", num_dof);
        } else if (source == "aux_joint_pos") {
            group.source = StateGroup::Source::AUX_JOINT_POS;
            if (num_aux == 0) Invalid(path + ".source", "需要 robot_base.auxiliary_joints");
            group.indices = Indices(yaml, path + ".indices", num_aux);
        } else if (source == "projected_gravity") {
            group.source = StateGroup::Source::PROJECTED_GRAVITY;
        } else {
            Invalid(path + ".source", "只支持 joint_pos、aux_joint_pos、projected_gravity");
        }
        config.state.push_back(std::move(group));
    }
    if (config.state.empty()) Invalid(base + ".state", "不能为空");

    const auto mapper = Mappers().find(config.reference_type);
    if (mapper == Mappers().end()) Invalid(base + ".reference_type", "no mapper for " + config.reference_type);
    config.convert = mapper->second(yaml, base, num_aux, config.reference_parameters);
    return config;
}

void BuildModelState(const BridgeConfig &config,
        const brain_link::RobotStateSample &sample,
        std::map<std::string, std::vector<float>> &state) {
    for (const StateGroup &group : config.state) {
        std::vector<float> &values = state[group.name];
        values.clear();
        if (group.source == StateGroup::Source::PROJECTED_GRAVITY) {
            const auto &q = sample.base_quat;  // (w, x, y, z), base to world.
            const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (!(norm > 1.0e-9)) throw std::runtime_error("the robot state carries a zero base quaternion");
            const double w = q[0] / norm, x = q[1] / norm, y = q[2] / norm, z = q[3] / norm;
            // World down (0, 0, -1) expressed in the base frame.
            values = {static_cast<float>(-2.0 * (x * z - w * y)),
                static_cast<float>(-2.0 * (y * z + w * x)),
                static_cast<float>(-(1.0 - 2.0 * (x * x + y * y)))};
            continue;
        }
        const std::vector<double> &source = group.source == StateGroup::Source::JOINT_POS
            ? sample.joint_pos : sample.aux_joint_pos;
        for (const int index : group.indices) {
            if (static_cast<std::size_t>(index) >= source.size()) {
                throw std::runtime_error("state group " + group.name + " needs joint " + std::to_string(index) +
                    ", the robot state has " + std::to_string(source.size()));
            }
            values.push_back(static_cast<float>(source[index]));
        }
    }
}

namespace {

struct VlaSource final : brain_runtime::Source {
    VlaSource(BridgeConfig settings, std::unique_ptr<ActionModel> action_model)
        : config(std::move(settings)), model(std::move(action_model)), camera(config.camera_endpoint) {
        if (!model) throw std::runtime_error("[vla_runtime] no action model");
    }

    bool Finished() const override { return model->Finished(); }

    void Reset() override {
        frame.reset();
        frame_seen_at = paired_at = Clock::now();
    }

    // At most one warning every two seconds per call site.
    void Warn(Clock::time_point &last, const std::string &message) {
        const auto now = Clock::now();
        if (last != Clock::time_point{} && now - last < std::chrono::seconds(2)) return;
        last = now;
        runtime_logging::Log(runtime_logging::Level::kWarning, "vla: " + message);
    }

    void Poll() override {
        try {
            perception::CameraFrame next;
            if (!camera.Read(next)) return;
            frame = std::move(next);
            frame_at = Clock::now();
        } catch (const std::exception &error) {
            Warn(warned_frame, std::string("discarded a camera frame: ") + error.what());
        }
    }

    // The state closest in time to the frame; null while the state stream has to catch up.
    const brain_link::RobotStateSample *Pair(const brain_runtime::History &history, bool &wait) const {
        wait = false;
        const brain_link::RobotStateSample *best = nullptr;
        for (const auto &sample : history) {
            if (!best || std::abs(sample.time - frame->time) < std::abs(best->time - frame->time)) best = &sample;
        }
        if (std::abs(best->time - frame->time) <= config.pair_tolerance_s) return best;
        wait = best == &history.back() && frame->time > best->time &&
            Seconds(Clock::now() - frame_at) < kFrameWaitS;
        return nullptr;
    }

    std::optional<brain_runtime::Prediction> Predict(const brain_runtime::History &history) override {
        const auto now = Clock::now();
        if (!frame) {
            if (Seconds(now - frame_seen_at) > 2.0) {
                Warn(warned_camera, "robot states arrive but no camera frame on " + config.camera_endpoint);
            }
            return std::nullopt;
        }
        frame_seen_at = now;
        const brain_link::RobotStateSample &latest = history.back();
        if (frame->session == used_session && frame->time <= used_time) {
            frame.reset();
            return std::nullopt;
        }
        if (frame->clock != latest.clock) {
            Warn(warned_clock, "camera frames use the " + frame->clock + " clock, robot states " + latest.clock);
            frame.reset();
            return std::nullopt;
        }
        // An image queued before the instruction can still fall inside
        // pair_tolerance. It has no matching state in this interval.
        if (frame->time < history.front().time) {
            frame.reset();
            return std::nullopt;
        }
        bool wait = false;
        const brain_link::RobotStateSample *paired = Pair(history, wait);
        if (!paired) {
            if (wait) {
                if (Seconds(now - paired_at) > 2.0) {
                    Warn(warned_pair, "robot states lag the camera frames by " +
                        Fixed(frame->time - latest.time, 3) + " s");
                }
                return std::nullopt;
            }
            Warn(warned_pair, "no robot state within " + Fixed(config.pair_tolerance_s, 3) +
                " s of the camera frame at " + Fixed(frame->time, 3) + " s");
            frame.reset();
            return std::nullopt;
        }
        paired_at = now;
        auto input_frame = std::move(*frame);
        frame.reset();
        used_session = input_frame.session;
        used_time = input_frame.time;
        last_pair_gap_s = paired->time - input_frame.time;
        BuildModelState(config, *paired, model_state);
        const ModelInput input{input_frame, config.model_camera, model_state, latest.instruction};
        return brain_runtime::Prediction{input_frame.time, config.convert(model->Predict(input))};
    }

    void OnPublished(const brain_link::ActionChunk &chunk) override {
        std::ostringstream row;
        row << std::fixed << std::setprecision(6) << chunk.observation_time << ','
            << chunk.observation_time + last_pair_gap_s << ',' << last_pair_gap_s
            << ',' << std::setprecision(3) << chunk.inference_ms << ',' << chunk.reference.Schedule().samples
            << ',' << chunk.sequence << ',' << chunk.instruction_sequence;
        runtime_logging::RecordCsv("vla_chunks",
            "frame_time_s,state_time_s,pair_gap_s,inference_ms,steps,chunk_sequence,instruction_sequence",
            row.str());
    }

    double last_pair_gap_s = 0;
    BridgeConfig config;
    std::unique_ptr<ActionModel> model;
    perception::CameraInput camera;
    std::optional<perception::CameraFrame> frame;
    Clock::time_point frame_at;
    Clock::time_point frame_seen_at = Clock::now(), paired_at = Clock::now();
    std::string used_session;
    double used_time = 0.0;
    std::map<std::string, std::vector<float>> model_state;
    Clock::time_point warned_frame, warned_camera, warned_clock, warned_pair;
};

const bool registered = [] {
    brain_runtime::RegisterSource("vla", [](const auto &yaml, const auto &options) {
        std::string replay;
        double replay_latency_ms = 0.0;
        bool latency_given = false;
        for (std::size_t i = 0; i < options.size(); ++i) {
            const std::string option = options[i];
            if (option == "--replay" && i + 1 < options.size() && replay.empty()) {
                replay = options[++i];
            } else if (option == "--replay-latency" && i + 1 < options.size() && !latency_given) {
                std::size_t parsed = 0;
                const std::string value = options[++i];
                replay_latency_ms = std::stod(value, &parsed);
                if (parsed != value.size()) throw std::runtime_error("invalid --replay-latency: " + value);
                latency_given = true;
            } else {
                throw std::runtime_error("unexpected option: " + option);
            }
        }
        if (latency_given && replay.empty()) throw std::runtime_error("--replay-latency needs --replay");

        auto config = BridgeConfig::FromYaml(yaml);
        auto model = replay.empty() ? LoadInferenceModel(yaml)
            : LoadReplayModel(replay, replay_latency_ms);
        if (replay.empty()) WarmupInferenceModel(yaml, config, *model);
        return MakeSource(std::move(config), std::move(model));
    }, "[--replay FILE.npz [--replay-latency MS]]");
    return true;
}();

}  // namespace

brain_runtime::Setup MakeSource(BridgeConfig config, std::unique_ptr<ActionModel> model) {
    return {config, std::make_unique<VlaSource>(std::move(config), std::move(model))};
}

}  // namespace vla_runtime
