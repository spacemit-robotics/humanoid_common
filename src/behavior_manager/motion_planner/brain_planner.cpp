/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_planner.cpp
 * @brief 大脑规划器：将另一进程发布的有类型参考交给跟踪策略
 *
 * 规划器向大脑进程发布机器人状态和任务指令，接收它推理出的动作段。动作段的第 0 行
 * 对应观测采集时刻，这里换算到 RL 时间轴后发布，跟踪策略据此跳过推理期间已过期的行。
 * 收发在规划器自己的工作线程进行，推理线程只交换最新状态和已转换好的发布。
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include "brain_link.h"
#include "motion_planner/motion_planner.h"
#include "robot_base.h"
#include "runtime_logger.h"
#include "channel.h"

namespace behavior_manager {
namespace motion_planner {
namespace {

struct Preset {
    std::string key;
    std::string instruction;
};

struct Settings {
    const brain_link::Transport *transport = nullptr;
    const motion_reference::Schema *schema = nullptr;
    motion_reference::Parameters reference_parameters;
    std::string state_endpoint;   // Bound here; the brain process connects.
    std::string action_endpoint;  // Bound by the brain process; connected here.
    double max_latency_s = 1.0;
    double first_chunk_timeout_s = 10.0;
    double hold_timeout_s = 0.5;
    bool instruction_mode = false;
    std::vector<Preset> presets;
    std::string instruction;  // Used when a start request carries no argument.
};

void CheckInstruction(const std::string &instruction, const std::string &path) {
    if (instruction.empty() || instruction.size() > brain_link::kMaxInstructionBytes) {
        throw std::runtime_error("[motion_planner] " + path + " 须为 1 到 " +
            std::to_string(brain_link::kMaxInstructionBytes) + " 字节的任务指令");
    }
}

Settings LoadSettings(const PlannerContext &context) {
    const robot_base::YamlFile yaml = robot_base::YamlFile::Load(context.yaml_path);
    const std::string &base = context.config_base;
    Settings settings;
    settings.transport = &brain_link::GetTransport(yaml.Read<std::string>(base + ".transport").value_or("zmq"));
    const auto type = yaml.Read<std::string>(base + ".reference_type");
    settings.reference_parameters = context.reference_parameters;
    settings.schema = type ? &motion_reference::Lookup(*type) : &motion_reference::LegacySchema();
    settings.state_endpoint = yaml.Read<std::string>(base + ".state_endpoint").value_or("");
    settings.action_endpoint = yaml.Read<std::string>(base + ".action_endpoint").value_or("");
    if (settings.state_endpoint.empty() || settings.action_endpoint.empty()) {
        throw std::runtime_error("[motion_planner] " + base +
            " 需要配置 state_endpoint 和 action_endpoint");
    }
    const auto positive = [&](const char *key, double fallback) {
        const double value = yaml.Read<double>(base + "." + key).value_or(fallback);
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::runtime_error("[motion_planner] " + base + "." + key + " 必须为正的有限数");
        }
        return value;
    };
    settings.max_latency_s = positive("max_latency", settings.max_latency_s);
    settings.first_chunk_timeout_s = positive("first_chunk_timeout", settings.first_chunk_timeout_s);
    settings.hold_timeout_s = positive("hold_timeout", settings.hold_timeout_s);

    settings.instruction_mode = yaml.Read<bool>(base + ".command.instruction_mode").value_or(false);
    const std::string presets = base + ".command.presets";
    for (std::size_t i = 0; yaml.Contains(presets + "[" + std::to_string(i) + "]"); ++i) {
        const std::string path = presets + "[" + std::to_string(i) + "]";
        Preset preset;
        preset.key = yaml.Read<std::string>(path + ".key").value_or("");
        preset.instruction = yaml.Read<std::string>(path + ".instruction").value_or("");
        CheckInstruction(preset.instruction, path + ".instruction");
        settings.presets.push_back(std::move(preset));
    }
    if (settings.instruction_mode && settings.presets.empty())
        throw std::runtime_error("[motion_planner] instruction mode requires presets");
    settings.instruction = yaml.Read<std::string>(base + ".instruction").value_or("");
    if (!settings.instruction.empty()) CheckInstruction(settings.instruction, base + ".instruction");
    return settings;
}

// Robot state handed from the inference thread to the worker.
struct Snapshot {
    uint64_t sequence = 0;  // Updates since the planner started; 0: none yet.
    double rl_time = 0.0;
    double robot_time = 0.0;
    bool simulation = false;
    bool stopping = false;
    uint64_t argument_sequence = 0;
    std::string argument;
    std::vector<double> joint_pos;
    std::vector<double> joint_vel;
    std::vector<double> aux_joint_pos;
    std::array<double, 4> base_quat{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> gyro{};

    void Reserve() {
        argument.reserve(robot_base::kPlannerArgumentMaxLength);
        joint_pos.reserve(brain_link::kMaxJoints);
        joint_vel.reserve(brain_link::kMaxJoints);
        aux_joint_pos.reserve(brain_link::kMaxAuxiliaryJoints);
    }
};

class BrainPlanner final : public RealtimePlanner {
public:
    explicit BrainPlanner(const PlannerContext &context)
        : name_(context.name), settings_(LoadSettings(context)), thread_(context.thread),
            publisher_(settings_.transport->publish(settings_.state_endpoint)),
            subscriber_(settings_.transport->subscribe(settings_.action_endpoint, brain_link::ActionChunkMaxBytes())) {
        mailbox_.Reserve();
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "brain planner " + name_ + ": robot state on " + settings_.state_endpoint +
            ", action chunks from " + settings_.action_endpoint, false);
    }

    ~BrainPlanner() override { Stop(); }

    void Start(const robot_base::RobotData &, double time_s) override {
        Stop();
        static std::atomic<uint64_t> counter{0};
        session_ = std::to_string(::getpid()) + "-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()) + "-" + std::to_string(++counter);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            mailbox_.sequence = 0;
            mailbox_.argument_sequence = 0;
            mailbox_.argument.clear();
            output_.reset();
            failure_.clear();
        }
        tracker_output_.reset();
        requested_ = 0;
        waiting_ = false;
        tracker_failure_.clear();
        retired_.clear();
        started_s_ = time_s;
        now_s_ = time_s;
        stopping_ = false;
        accepted_.store(0, std::memory_order_release);
        inference_ms_.store(0.0, std::memory_order_release);
        stop_.store(false, std::memory_order_release);
        worker_ = std::thread(&BrainPlanner::Run, this);
    }

    void Update(const PlannerInput &input) override {
        now_s_ = input.time_s;
        stopping_ = input.stopping;
        // Withdraw the previous reference on this very step, even if the worker is busy.
        if (requested_ != input.argument_sequence) {
            requested_ = input.argument_sequence;
            waiting_ = settings_.instruction_mode && input.argument.empty();
            tracker_output_.reset();
            started_s_ = now_s_;
        }
        // The worker holds the lock for one copy at a time; a missed step is retried next step.
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return;
        Snapshot &box = mailbox_;
        ++box.sequence;
        box.rl_time = input.time_s;
        box.robot_time = input.robot.time;
        box.simulation = input.robot.environment == robot_base::RuntimeEnvironment::SIMULATION;
        box.stopping = input.stopping;
        if (box.argument_sequence != input.argument_sequence) {
            box.argument_sequence = input.argument_sequence;
            box.argument.assign(input.argument);
            if (settings_.instruction_mode) {
                accepted_.store(0, std::memory_order_release);
                inference_ms_.store(0.0, std::memory_order_release);
            }
        }
        box.joint_pos.assign(input.robot.joint_pos.begin(), input.robot.joint_pos.end());
        box.joint_vel.assign(input.robot.joint_vel.begin(), input.robot.joint_vel.end());
        box.aux_joint_pos.assign(input.robot.aux_joint_pos.begin(), input.robot.aux_joint_pos.end());
        box.base_quat = input.robot.base_quat;
        box.gyro = input.robot.gyro;
        if (output_sequence_ == requested_ && tracker_output_ != output_) tracker_output_ = output_;
        if (tracker_failure_.empty() && !failure_.empty()) tracker_failure_ = failure_;
    }

    std::shared_ptr<const PlannerOutput> Output() override {
        if (!tracker_failure_.empty()) throw std::runtime_error(tracker_failure_);
        if (waiting_) return nullptr;
        if (stopping_) return tracker_output_;
        if (!tracker_output_) {
            if (now_s_ - started_s_ > settings_.first_chunk_timeout_s) {
                throw std::runtime_error("no action chunk arrived within " +
                    Seconds(settings_.first_chunk_timeout_s) + " s; is the brain process running?");
            }
            return nullptr;
        }
        const auto &ref = tracker_output_->reference;
        const double overdue_s = now_s_ - (ref.start_time_s + ref.Schedule().duration);
        if (overdue_s > settings_.hold_timeout_s) {
            throw std::runtime_error("action chunks stopped arriving: the last one ended " +
                Seconds(overdue_s) + " s ago");
        }
        return tracker_output_;
    }

    void Stop() override {
        stop_.store(true, std::memory_order_release);
        if (worker_.joinable()) worker_.join();
    }

    PlannerStats Stats() const override {
        PlannerStats stats;
        stats.plan_count = accepted_.load(std::memory_order_acquire);
        stats.last_plan_ms = inference_ms_.load(std::memory_order_acquire);
        return stats;
    }

private:
    static std::string Seconds(double value) {
        std::ostringstream text;
        text << std::fixed << std::setprecision(2) << value;
        return text.str();
    }

    // In instruction mode only a preset key can activate the stream.
    std::string Instruction(const std::string &argument) const {
        if (settings_.instruction_mode && argument.empty()) return {};
        if (!settings_.presets.empty()) {
            if (argument.empty()) return settings_.presets.front().instruction;
            for (const Preset &preset : settings_.presets) {
                if (preset.key == argument) return preset.instruction;
            }
            throw std::runtime_error("unknown instruction preset: " + argument);
        }
        const std::string &instruction = argument.empty() ? settings_.instruction : argument;
        if (instruction.empty()) throw std::runtime_error("the start request carries no instruction");
        if (instruction.size() > brain_link::kMaxInstructionBytes) {
            throw std::runtime_error("the instruction is longer than " +
                std::to_string(brain_link::kMaxInstructionBytes) + " bytes");
        }
        return instruction;
    }

    void Fail(const std::string &reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (failure_.empty()) failure_ = reason;
    }

    // At most one warning a second; the count of the ones in between is appended.
    void Warn(const std::string &message) {
        ++suppressed_;
        const auto now = std::chrono::steady_clock::now();
        if (now - last_warning_ < std::chrono::seconds(1)) return;
        last_warning_ = now;
        runtime_logging::Log(runtime_logging::Level::kWarning, "brain planner " + name_ + ": " +
            message + (suppressed_ > 1 ? " (" + std::to_string(suppressed_) + " since the last report)" : ""),
            false);
        suppressed_ = 0;
    }

    void Run() {
        thread_.Apply();
        Snapshot state;
        state.Reserve();
        brain_link::RobotStateSample sample;
        sample.session = session_;
        sample.reference_type = settings_.schema->id;
        sample.reference_parameters = settings_.reference_parameters;
        std::vector<unsigned char> packet;
        std::vector<unsigned char> message;
        uint64_t instruction_sequence = 0;
        bool instruction_valid = false;
        double last_observation_s = -std::numeric_limits<double>::infinity();
        last_warning_ = std::chrono::steady_clock::time_point{};
        suppressed_ = 0;

        while (!stop_.load(std::memory_order_acquire)) {
            bool fresh = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (mailbox_.sequence != state.sequence) {
                    state = mailbox_;
                    fresh = true;
                }
            }
            if (fresh) {
                if (state.argument_sequence != instruction_sequence) {
                    instruction_sequence = state.argument_sequence;
                    last_observation_s = -std::numeric_limits<double>::infinity();
                    try {
                        sample.instruction = Instruction(state.argument);
                        instruction_valid = true;
                    } catch (const std::exception &error) {
                        instruction_valid = false;
                        Fail(error.what());
                    }
                }
                if (instruction_valid) Publish(state, instruction_sequence, sample, packet);
            }
            if (subscriber_->Receive(message, 2) && state.sequence != 0 && instruction_valid) {
                try {
                    auto chunk = brain_link::DecodeActionChunk(message.data(), message.size());
                    if (sample.active || !chunk.rejection.empty())
                        Accept(std::move(chunk), state, sample.clock, instruction_sequence, last_observation_s);
                } catch (const std::exception &error) {
                    Warn(std::string("discarded an action chunk: ") + error.what());
                }
            }
            // Outputs the tracker no longer references are released here, not on its thread.
            while (!retired_.empty() && retired_.front().use_count() == 1) retired_.pop_front();
        }
        // Tells the brain process to stop inferring for this run.
        if (sample.sequence != 0) {
            state.stopping = true;
            Publish(state, instruction_sequence, sample, packet);
        }
    }

    void Publish(const Snapshot &state,
            uint64_t instruction_sequence,
            brain_link::RobotStateSample &sample,
            std::vector<unsigned char> &packet) {
        sample.clock = state.simulation ? "sim" : "robot";
        ++sample.sequence;
        sample.time = state.robot_time;
        sample.active = !state.stopping && !sample.instruction.empty();
        sample.instruction_sequence = instruction_sequence;
        sample.joint_pos = state.joint_pos;
        sample.joint_vel = state.joint_vel;
        sample.aux_joint_pos = state.aux_joint_pos;
        sample.base_quat = state.base_quat;
        sample.gyro = state.gyro;
        try {
            brain_link::Encode(sample, packet);
            publisher_->Send(packet.data(), packet.size());
        } catch (const std::exception &error) {
            Fail(std::string("cannot publish the robot state: ") + error.what());
        }
    }

    void Accept(brain_link::ActionChunk chunk,
            const Snapshot &state,
            const std::string &clock,
            uint64_t instruction_sequence,
            double &last_observation_s) {
        // Chunks computed for an earlier run or instruction are expected right after a change.
        if (chunk.session != session_ || chunk.instruction_sequence != instruction_sequence) return;
        if (chunk.clock != clock) {
            Warn("discarded an action chunk stamped with the " + chunk.clock + " clock; robot state uses " + clock);
            return;
        }
        if (chunk.observation_time <= last_observation_s) return;
        if (!chunk.rejection.empty() || chunk.reference.Type() != settings_.schema) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (mailbox_.argument_sequence != instruction_sequence || mailbox_.stopping) return;
            failure_ = !chunk.rejection.empty() ? chunk.rejection :
                "reference_type mismatch: expected " + settings_.schema->id + ", got " + chunk.reference.Type()->id;
            return;
        }
        // Row 0 belongs to the observation; rows before the current robot time have expired.
        const double age_s = state.robot_time - chunk.observation_time;
        const auto timing = chunk.reference.Schedule();
        if (age_s < -kFutureToleranceS) {
            Warn("discarded an action chunk observed " + Seconds(-age_s) + " s after the latest robot state");
            return;
        }
        if (age_s > std::min(settings_.max_latency_s, timing.max_age)) {
            Warn("discarded an action chunk that arrived " + Seconds(age_s) + " s after its observation");
            return;
        }
        last_observation_s = chunk.observation_time;

        uint64_t accepted;
        const auto rows = timing.samples;
        const double inference_ms = chunk.inference_ms;
        const uint64_t chunk_sequence = chunk.sequence;
        const double observation_s = chunk.observation_time;
        auto output = std::make_shared<PlannerOutput>();
        output->reference = std::move(chunk.reference);
        output->reference.start_time_s = observation_s + (state.rl_time - state.robot_time);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (mailbox_.argument_sequence != instruction_sequence || mailbox_.stopping) return;
            if (output_) retired_.push_back(std::move(output_));
            output_sequence_ = instruction_sequence;
            output_ = std::move(output);
            accepted = accepted_.fetch_add(1, std::memory_order_acq_rel) + 1;
            inference_ms_.store(inference_ms, std::memory_order_release);
        }

        std::ostringstream row;
        row << std::fixed << std::setprecision(6) << state.rl_time << ',' << state.robot_time << ','
            << observation_s << ',' << age_s << ',' << std::setprecision(3) << inference_ms << ','
            << rows << ',' << accepted << ',' << chunk_sequence << ',' << instruction_sequence;
        runtime_logging::RecordCsv("control_brain",
            "rl_time_s,robot_time_s,observation_time_s,latency_s,inference_ms,rows,accepted,"
            "chunk_sequence,instruction_sequence",
            row.str());
        if (accepted == 1) {
            runtime_logging::Log(runtime_logging::Level::kInfo, "brain planner " + name_ +
                ": first action chunk, " + std::to_string(rows) + " rows, " + Seconds(age_s) +
                " s after its observation", false);
        }
    }

    // A frame may be captured shortly after the newest robot state the planner has sent.
    static constexpr double kFutureToleranceS = 0.1;

    const std::string name_;
    const Settings settings_;
    const robot_base::ThreadLoop thread_;
    // Worker thread only while it runs.
    std::unique_ptr<brain_link::Sender> publisher_;
    std::unique_ptr<brain_link::Receiver> subscriber_;
    std::string session_;
    std::deque<std::shared_ptr<const PlannerOutput>> retired_;
    std::chrono::steady_clock::time_point last_warning_;
    int suppressed_ = 0;

    std::thread worker_;
    std::atomic<bool> stop_{true};
    std::atomic<uint64_t> accepted_{0};
    std::atomic<double> inference_ms_{0.0};

    std::mutex mutex_;  // The inference thread only tries to lock.
    Snapshot mailbox_;
    uint64_t output_sequence_ = 0;
    std::shared_ptr<const PlannerOutput> output_;
    std::string failure_;

    // Inference thread only.
    uint64_t requested_ = 0;
    bool waiting_ = false;
    std::shared_ptr<const PlannerOutput> tracker_output_;
    std::string tracker_failure_;
    double started_s_ = 0.0;
    double now_s_ = 0.0;
    bool stopping_ = false;
};

const PlannerType kBrain{
    Category::REALTIME,
    Kind::MODEL,
    [](const PlannerContext &context) -> std::unique_ptr<Planner> {
        return std::make_unique<BrainPlanner>(context);
    },
    motion_reference::LegacySchema,
};

const PlannerTypeRegistration brain_type("brain", kBrain);
const PlannerTypeRegistration legacy_type("latent_stream", kBrain);

}  // namespace
}  // namespace motion_planner
}  // namespace behavior_manager
