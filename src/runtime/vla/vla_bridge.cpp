/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file vla_bridge.cpp
 * @brief 大脑进程的主循环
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
#include "zmq_channel.h"

namespace vla_runtime {
namespace {

using Clock = std::chrono::steady_clock;

constexpr const char *kBase = "vla_runtime";
constexpr std::size_t kHistoryLength = 512;  // Robot states kept for pairing with a frame.
constexpr double kFrameWaitS = 0.5;          // How long a frame waits for the state stream to catch up.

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

}  // namespace

BridgeConfig BridgeConfig::FromYaml(const robot_base::YamlFile &yaml) {
    const std::string base = kBase;
    if (!yaml.Contains(base)) Invalid(base, "节点未配置");
    BridgeConfig config;
    config.camera_endpoint = Required(yaml, base + ".camera.endpoint");
    config.model_camera = Required(yaml, base + ".camera.model_input");
    config.state_endpoint = Required(yaml, base + ".state_endpoint");
    config.action_endpoint = Required(yaml, base + ".action_endpoint");
    config.request_gap_s = yaml.Read<double>(base + ".request_gap").value_or(config.request_gap_s);
    if (!std::isfinite(config.request_gap_s) || config.request_gap_s < 0.0) {
        Invalid(base + ".request_gap", "必须为非负有限数");
    }
    config.pair_tolerance_s = Positive(yaml, base + ".pair_tolerance", config.pair_tolerance_s);
    config.state_timeout_s = Positive(yaml, base + ".state_timeout", config.state_timeout_s);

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

    config.fps = Positive(yaml, base + ".action.fps", config.fps);
    config.latent_field = Required(yaml, base + ".action.latent.field");
    config.latent_space = Required(yaml, base + ".action.latent.space");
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
    }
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

void FillChunk(const BridgeConfig &config, const ModelOutput &output, brain_link::ActionChunk &chunk) {
    const std::size_t steps = output.steps;
    if (steps == 0 || steps > static_cast<std::size_t>(brain_link::kMaxRows)) {
        throw std::runtime_error("the model returned " + std::to_string(steps) + " steps");
    }
    const auto latent = output.fields.find(config.latent_field);
    if (latent == output.fields.end() || latent->second.empty() || latent->second.size() % steps != 0) {
        throw std::runtime_error("the model output has no field " + config.latent_field + " with whole rows");
    }
    chunk.fps = config.fps;
    chunk.latent_space = config.latent_space;
    chunk.latent_dim = static_cast<int>(latent->second.size() / steps);
    chunk.latent = latent->second;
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
}

struct Bridge::Impl {
    Impl(BridgeConfig settings, std::unique_ptr<ActionModel> action_model)
        : config(std::move(settings)), model(std::move(action_model)),
            camera(config.camera_endpoint),
            states(config.state_endpoint, brain_link::RobotStateMaxBytes(), false),
            actions(config.action_endpoint) {}

    // At most one warning every two seconds per call site.
    void Warn(Clock::time_point &last, const std::string &message) {
        const auto now = Clock::now();
        if (last != Clock::time_point{} && now - last < std::chrono::seconds(2)) return;
        last = now;
        runtime_logging::Log(runtime_logging::Level::kWarning, "vla: " + message);
    }

    void ReceiveStates(int wait_ms) {
        int timeout_ms = wait_ms;
        while (states.Receive(message, timeout_ms)) {
            timeout_ms = 0;
            try {
                auto sample = brain_link::DecodeRobotState(message.data(), message.size());
                // Never pair the new instruction with an observation from the previous one.
                if (history.empty() || history.back().session != sample.session ||
                    history.back().instruction_sequence != sample.instruction_sequence) {
                    history.clear();
                    frame.reset();
                    replied = false;
                    frame_seen_at = paired_at = Clock::now();
                }
                history.push_back(std::move(sample));
                if (history.size() > kHistoryLength) history.pop_front();
                last_state_at = Clock::now();
            } catch (const std::exception &error) {
                Warn(warned_state, std::string("discarded a robot state: ") + error.what());
            }
        }
    }

    void ReceiveFrame() {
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
    const brain_link::RobotStateSample *Pair(bool &wait) const {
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

    void Spin(int wait_ms) {
        ReceiveStates(wait_ms);
        ReceiveFrame();
        const auto now = Clock::now();
        if (history.empty() || !history.back().active ||
            Seconds(now - last_state_at) > config.state_timeout_s) {
            return;
        }
        if (replied && Seconds(now - last_reply_at) < config.request_gap_s) return;
        if (!frame) {
            if (Seconds(now - frame_seen_at) > 2.0) {
                Warn(warned_camera, "robot states arrive but no camera frame on " + config.camera_endpoint);
            }
            return;
        }
        frame_seen_at = now;
        const brain_link::RobotStateSample &latest = history.back();
        if (frame->session == used_session && frame->time <= used_time) {
            frame.reset();
            return;
        }
        if (frame->clock != latest.clock) {
            Warn(warned_clock, "camera frames use the " + frame->clock + " clock, robot states " + latest.clock);
            frame.reset();
            return;
        }
        // An image queued before the instruction can still fall inside
        // pair_tolerance. It has no matching state in this interval.
        if (frame->time < history.front().time) {
            ++stats.unpaired;
            frame.reset();
            return;
        }
        bool wait = false;
        const brain_link::RobotStateSample *paired = Pair(wait);
        if (!paired) {
            if (wait) {
                if (Seconds(now - paired_at) > 2.0) {
                    Warn(warned_pair, "robot states lag the camera frames by " +
                        Fixed(frame->time - latest.time, 3) + " s");
                }
                return;
            }
            ++stats.unpaired;
            Warn(warned_pair, "no robot state within " + Fixed(config.pair_tolerance_s, 3) +
                " s of the camera frame at " + Fixed(frame->time, 3) + " s");
            frame.reset();
            return;
        }
        paired_at = now;
        Infer(*paired, latest);
        used_session = frame->session;
        used_time = frame->time;
        frame.reset();
        last_reply_at = Clock::now();
        replied = true;
    }

    void Infer(const brain_link::RobotStateSample &paired, const brain_link::RobotStateSample &latest) {
        try {
            BuildModelState(config, paired, model_state);
            const ModelInput input{*frame, config.model_camera, model_state, latest.instruction};
            const auto started = Clock::now();
            const ModelOutput output = model->Predict(input);
            const double inference_ms = 1000.0 * Seconds(Clock::now() - started);

            brain_link::ActionChunk chunk;
            chunk.clock = frame->clock;
            chunk.session = latest.session;
            chunk.sequence = ++sequence;
            chunk.instruction_sequence = latest.instruction_sequence;
            chunk.observation_time = frame->time;
            chunk.inference_ms = inference_ms;
            FillChunk(config, output, chunk);
            brain_link::Encode(chunk, packet);
            actions.Send(packet.data(), packet.size());

            ++stats.chunks;
            stats.last_inference_ms = inference_ms;
            stats.last_pair_gap_s = paired.time - frame->time;
            std::ostringstream row;
            row << std::fixed << std::setprecision(6) << frame->time << ',' << paired.time << ','
                << stats.last_pair_gap_s << ',' << std::setprecision(3) << inference_ms << ','
                << output.steps << ',' << chunk.sequence << ',' << chunk.instruction_sequence;
            runtime_logging::RecordCsv("vla_chunks",
                "frame_time_s,state_time_s,pair_gap_s,inference_ms,steps,chunk_sequence,instruction_sequence",
                row.str());
            if (stats.chunks == 1) {
                runtime_logging::Log(runtime_logging::Level::kInfo, "vla: first action chunk, " +
                    std::to_string(output.steps) + " steps, inference " + Fixed(inference_ms, 1) +
                    " ms, instruction: " + latest.instruction);
            }
        } catch (const std::exception &error) {
            ++stats.failures;
            Warn(warned_model, std::string("inference failed: ") + error.what());
        }
    }

    BridgeConfig config;
    std::unique_ptr<ActionModel> model;
    perception::CameraInput camera;
    brain_link::Subscriber states;
    brain_link::Publisher actions;
    BridgeStats stats;

    std::deque<brain_link::RobotStateSample> history;  // One instruction, oldest first.
    std::optional<perception::CameraFrame> frame;      // Newest frame not used yet.
    Clock::time_point frame_at;
    Clock::time_point last_state_at;
    Clock::time_point last_reply_at;
    Clock::time_point frame_seen_at = Clock::now();  // A frame was last available for inference.
    Clock::time_point paired_at = Clock::now();      // A frame was last paired with a state.
    bool replied = false;
    std::string used_session;  // Frame of the previous inference.
    double used_time = 0.0;
    uint64_t sequence = 0;
    std::vector<unsigned char> message;
    std::vector<unsigned char> packet;
    std::map<std::string, std::vector<float>> model_state;
    Clock::time_point warned_state, warned_frame, warned_camera, warned_clock, warned_pair, warned_model;
};

Bridge::Bridge(BridgeConfig config, std::unique_ptr<ActionModel> model)
    : impl_(std::make_unique<Impl>(std::move(config), std::move(model))) {
    if (!impl_->model) throw std::runtime_error("[vla_runtime] no action model");
}

Bridge::~Bridge() = default;

void Bridge::Spin(int wait_ms) { impl_->Spin(wait_ms); }

const BridgeStats &Bridge::Stats() const { return impl_->stats; }

int Bridge::Run(const std::function<bool()> &keep_running) {
    auto reported_at = Clock::now();
    uint64_t reported_chunks = 0;
    while (keep_running()) {
        impl_->Spin(5);
        const BridgeStats &stats = impl_->stats;
        if (impl_->model->Finished()) {
            runtime_logging::Log(runtime_logging::Level::kInfo,
                "vla: the action model has no more output after " + std::to_string(stats.chunks) + " chunks");
            return 0;
        }
        const auto now = Clock::now();
        if (now - reported_at >= std::chrono::seconds(10)) {
            if (stats.chunks != reported_chunks) {
                runtime_logging::Log(runtime_logging::Level::kInfo, "vla: " + std::to_string(stats.chunks) +
                    " chunks, " + Fixed((stats.chunks - reported_chunks) / Seconds(now - reported_at), 2) +
                    " per second, last inference " + Fixed(stats.last_inference_ms, 1) + " ms, pair gap " +
                    Fixed(1000.0 * stats.last_pair_gap_s, 1) + " ms, failures " +
                    std::to_string(stats.failures));
            }
            reported_at = now;
            reported_chunks = stats.chunks;
        }
    }
    return 0;
}

}  // namespace vla_runtime
