/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_brain_planner.cpp
 * @brief Planner type latent_stream against a scripted brain process
 */

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "brain_link.h"
#include "motion_planner/reference/latent.h"
#include "motion_planner/motion_planner.h"
#include "robot_base.h"
#include "zmq_channel.h"

namespace {

using behavior_manager::motion_planner::FindPlannerType;
using behavior_manager::motion_planner::MotionCommand;
using behavior_manager::motion_planner::PlannerContext;
using behavior_manager::motion_planner::PlannerInput;
using behavior_manager::motion_planner::PlannerOutput;
using behavior_manager::motion_planner::PlaybackState;
using behavior_manager::motion_planner::RealtimePlanner;

constexpr int kDof = 5;
constexpr int kAux = 2;
constexpr double kClockOffset = 100.0;  // Robot time minus RL time.

void Require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

bool Near(double value, double expected) { return std::abs(value - expected) < 1.0e-9; }

std::string Endpoint(const std::string &name) {
    return "ipc:///tmp/humanoid_latent_stream_test_" + std::to_string(::getpid()) + "_" + name;
}

class TempYaml {
public:
    explicit TempYaml(const std::string &planner_body) {
        path_ = std::filesystem::temp_directory_path() /
            ("latent_stream_" + std::to_string(::getpid()) + "_" + std::to_string(++counter_) + ".yaml");
        std::ofstream file(path_);
        file << "motion_planners:\n  brain:\n    type: latent_stream\n    category: realtime\n" << planner_body;
    }
    ~TempYaml() { std::filesystem::remove(path_); }
    std::string Path() const { return path_.string(); }

private:
    static inline int counter_ = 0;
    std::filesystem::path path_;
};

std::string Endpoints(const std::string &tag) {
    return "    state_endpoint: " + Endpoint(tag + "_state") + "\n"
        "    action_endpoint: " + Endpoint(tag + "_action") + "\n";
}

std::unique_ptr<RealtimePlanner> Create(const TempYaml &yaml) {
    const auto *type = FindPlannerType("latent_stream");
    Require(type != nullptr, "planner type latent_stream is not registered");
    PlannerContext context;
    context.name = "brain";
    context.yaml_path = yaml.Path();
    context.config_base = "motion_planners.brain";
    context.num_dof = kDof;
    auto planner = type->factory(context);
    auto *realtime = dynamic_cast<RealtimePlanner *>(planner.get());
    Require(realtime != nullptr, "latent_stream must be a realtime planner");
    static_cast<void>(planner.release());
    return std::unique_ptr<RealtimePlanner>(realtime);
}

// The tracker side: one Update and Output per 20 ms of RL time, as fast as the test likes.
struct Tracker {
    explicit Tracker(RealtimePlanner &target) : planner(target) {
        robot = robot_base::RobotData::Create(kDof);
        robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
        robot.aux_joint_pos.assign(kAux, 0.0);
        robot.aux_joint_vel.assign(kAux, 0.0);
    }

    void Start() {
        planner.Start(robot, time_s);
        output.reset();
    }

    // Throws what the planner throws.
    void Step() {
        time_s += 0.02;
        robot.time = time_s + kClockOffset;
        for (int joint = 0; joint < kDof; ++joint) robot.joint_pos[joint] = 0.1 * joint + time_s;
        robot.aux_joint_pos = {0.5, -0.5};
        const PlannerInput input{robot, MotionCommand{}, time_s, PlaybackState{}, argument,
            argument_sequence, stopping};
        planner.Update(input);
        output = planner.Output();
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }

    bool Until(const std::function<bool()> &done, int steps = 400) {
        for (int index = 0; index < steps; ++index) {
            Step();
            if (done()) return true;
        }
        return false;
    }

    // Steps until the planner fails and returns the reason; empty when it keeps running.
    std::string Failure(int steps = 400) {
        try {
            for (int index = 0; index < steps; ++index) Step();
        } catch (const std::exception &error) {
            return error.what();
        }
        return {};
    }

    void Argument(const std::string &value) {
        argument = value;
        ++argument_sequence;
    }

    RealtimePlanner &planner;
    robot_base::RobotData robot;
    double time_s = 10.0;
    std::string argument;
    uint64_t argument_sequence = 1;
    bool stopping = false;
    int sleep_ms = 2;  // Wall time per 20 ms of RL time.
    std::shared_ptr<const PlannerOutput> output;
};

// The brain side: reads robot states and publishes scripted action chunks.
struct Brain {
    explicit Brain(const std::string &tag)
        : states(Endpoint(tag + "_state"), brain_link::RobotStateMaxBytes(), false),
            actions(Endpoint(tag + "_action")) {}

    // Newest robot state published so far, if any arrives within the wait.
    std::optional<brain_link::RobotStateSample> Latest(int wait_ms = 0) {
        std::optional<brain_link::RobotStateSample> latest;
        std::vector<unsigned char> message;
        while (states.Receive(message, latest ? 0 : wait_ms)) {
            latest = brain_link::DecodeRobotState(message.data(), message.size());
        }
        return latest;
    }

    brain_link::ActionChunk Chunk(const brain_link::RobotStateSample &state, float value) {
        brain_link::ActionChunk chunk;
        chunk.clock = state.clock;
        chunk.session = state.session;
        chunk.sequence = ++sequence;
        chunk.instruction_sequence = state.instruction_sequence;
        chunk.observation_time = state.time;
        chunk.inference_ms = 123.5;
        motion_reference::Latent payload;
        payload.fps = 50.0;
        payload.space = "space_a";
        payload.dim = 4;
        payload.aux_dim = kAux;
        payload.values.assign(16 * 4, value);
        payload.aux_target_pos.assign(16 * kAux, -value);
        chunk.reference = motion_reference::Reference::Make(std::move(payload));
        return chunk;
    }

    void Send(const brain_link::ActionChunk &chunk) {
        std::vector<unsigned char> packet;
        brain_link::Encode(chunk, packet);
        actions.Send(packet.data(), packet.size());
    }

    brain_link::Subscriber states;
    brain_link::Publisher actions;
    uint64_t sequence = 0;
};

// Steps the tracker until the brain has seen a state matching the condition.
brain_link::RobotStateSample WaitState(Tracker &tracker, Brain &brain,
        const std::function<bool(const brain_link::RobotStateSample &)> &accept,
        const std::string &what) {
    std::optional<brain_link::RobotStateSample> found;
    const bool ok = tracker.Until([&] {
        const auto state = brain.Latest();
        if (state && accept(*state)) found = state;
        return found.has_value();
    });
    Require(ok, "the brain never saw " + what);
    return *found;
}

// Sends a chunk until the planner publishes a new output; false when it never does.
// Five steps are 0.1 s of RL time, well inside the 16 rows of a chunk.
bool Deliver(Tracker &tracker, Brain &brain, const brain_link::ActionChunk &chunk, int steps = 5) {
    const auto before = tracker.output;
    for (int index = 0; index < steps; ++index) {
        brain.Send(chunk);
        tracker.Step();
        if (tracker.output != before) return true;
    }
    return false;
}

// One tracker step, then the newest state the brain has.
brain_link::RobotStateSample Fresh(Tracker &tracker, Brain &brain) {
    return WaitState(tracker, brain, [](const auto &) { return true; }, "a robot state");
}

// Offers chunks until the planner publishes one: both channels are connected afterwards.
void Connect(Tracker &tracker, Brain &brain) {
    for (int attempt = 0; attempt < 200; ++attempt) {
        if (Deliver(tracker, brain, brain.Chunk(Fresh(tracker, brain), 0.0F), 2)) return;
    }
    throw std::runtime_error("the planner never published a chunk");
}

// Restarts the planner and returns the first state of the new run.
brain_link::RobotStateSample Restart(RealtimePlanner &planner, Tracker &tracker, Brain &brain,
        const std::string &previous_session) {
    planner.Stop();
    tracker.Start();
    return WaitState(tracker, brain,
        [&](const auto &state) { return state.active && state.session != previous_session; },
        "a state of the new run");
}

const char *kPresets =
    "    command:\n"
    "      presets:\n"
    "        - {key: fridge, display_name: Fridge, instruction: open the fridge}\n"
    "        - {key: bottle, display_name: Bottle, instruction: pick up the bottle}\n";

void TestExchange() {
    // RL time runs faster than the wall clock here, so the timeouts are out of reach.
    const TempYaml yaml(Endpoints("exchange") + kPresets +
        "    max_latency: 0.5\n    first_chunk_timeout: 1000\n    hold_timeout: 1000\n");
    const auto planner = Create(yaml);
    Brain brain("exchange");
    Tracker tracker(*planner);
    tracker.Argument("fridge");
    tracker.Start();
    const auto warmup = Fresh(tracker, brain);
    Connect(tracker, brain);

    const auto first = Restart(*planner, tracker, brain, warmup.session);
    Require(!first.session.empty() && first.clock == "sim",
        "a running planner publishes active states on the simulation clock");
    Require(first.instruction == "open the fridge" && first.instruction_sequence == tracker.argument_sequence,
        "the preset key must be replaced by its instruction");
    Require(first.joint_pos.size() == kDof && first.joint_vel.size() == kDof && first.aux_joint_pos.size() == kAux,
        "the state carries body and auxiliary joints");
    Require(Near(first.joint_pos[1] - first.joint_pos[0], 0.1) && Near(first.aux_joint_pos[1], -0.5) &&
        Near(first.time - first.joint_pos[0], kClockOffset),
        "the state must carry the robot's values and time");
    Require(!tracker.output && planner->Stats().plan_count == 0,
        "a new run starts without an output and with fresh statistics");
    auto previous = brain.Chunk(Fresh(tracker, brain), 0.6F);
    previous.session = warmup.session;
    Require(!Deliver(tracker, brain, previous), "a chunk of the previous run must be ignored");

    // A chunk starts at its observation, expressed on the RL time axis.
    const auto chunk = brain.Chunk(Fresh(tracker, brain), 0.25F);
    Require(Deliver(tracker, brain, chunk), "the planner never published the chunk");
    const auto &latent = tracker.output->reference.Get<motion_reference::Latent>();
    Require(tracker.output->action.empty() && tracker.output->trajectory.joint_pos.empty(),
        "the publication is a latent only");
    Require(latent.space == "space_a" && latent.dim == 4 && latent.RowCount() == 16 && latent.aux_dim == kAux &&
        Near(latent.fps, 50.0) && latent.values[0] == 0.25F && latent.aux_target_pos[0] == -0.25F,
        "the latent must carry the chunk's content");
    Require(Near(tracker.output->reference.start_time_s, chunk.observation_time - kClockOffset),
        "row 0 must sit at the observation time on the RL time axis");
    Require(planner->Stats().plan_count == 1 && Near(planner->Stats().last_plan_ms, 123.5),
        "statistics report accepted chunks and the brain's inference time");

    // Chunks that do not belong to this run, instruction or moment are ignored.
    const auto accepted = tracker.output;
    const auto ignored = [&](const std::function<void(brain_link::ActionChunk &)> &change,
            const std::string &message) {
        auto other = brain.Chunk(Fresh(tracker, brain), 0.5F);
        change(other);
        Require(!Deliver(tracker, brain, other) && tracker.output == accepted, message);
    };
    ignored([](auto &other) { other.session = "another-run"; }, "a chunk of another run must be ignored");
    ignored([](auto &other) { other.instruction_sequence += 1; },
        "a chunk for another instruction must be ignored");
    ignored([](auto &other) {
        other.reference = {};
        other.rejection = "stale rejection";
        other.instruction_sequence += 1;
    }, "a rejection for another instruction must be ignored");
    ignored([](auto &other) { other.clock = "robot"; }, "a chunk on another clock must be ignored");
    ignored([&](auto &other) { other.observation_time = chunk.observation_time; },
        "a chunk that is not newer than the accepted one must be ignored");
    ignored([](auto &other) { other.observation_time += 1.0; },
        "a chunk observed after the robot's time must be ignored");
    Require(planner->Stats().plan_count == 1, "ignored chunks are not counted");

    // A newer chunk replaces the output; one that arrives after its rows expired does not.
    const auto newer = Fresh(tracker, brain);
    Require(Deliver(tracker, brain, brain.Chunk(newer, 0.75F)) && tracker.output->reference.Get<motion_reference::Latent>().values[0] == 0.75F &&
        planner->Stats().plan_count == 2, "a newer chunk must replace the output");
    const auto replaced = tracker.output;
    auto late = brain.Chunk(newer, 0.9F);
    late.observation_time = newer.time + 0.01;
    for (int index = 0; index < 20; ++index) tracker.Step();  // 0.4 s: beyond the 16 rows.
    Require(!Deliver(tracker, brain, late) && tracker.output == replaced,
        "a chunk whose rows have all expired must be ignored");

    // A new instruction invalidates chunks computed for the previous one.
    tracker.Argument("bottle");
    const auto renamed = WaitState(tracker, brain,
        [](const auto &state) { return state.instruction == "pick up the bottle"; }, "the new instruction");
    Require(renamed.instruction_sequence == tracker.argument_sequence && renamed.session == first.session,
        "an instruction change keeps the run and bumps the instruction sequence");
    auto stale = brain.Chunk(Fresh(tracker, brain), 0.3F);
    stale.instruction_sequence = first.instruction_sequence;
    Require(!Deliver(tracker, brain, stale), "a chunk for the previous instruction must be ignored");
    Require(Deliver(tracker, brain, brain.Chunk(Fresh(tracker, brain), 0.4F)) &&
        tracker.output->reference.Get<motion_reference::Latent>().values[0] == 0.4F, "a chunk for the new instruction must be accepted");

    // Releasing tells the brain to stop; stopping leaves an inactive state behind.
    tracker.stopping = true;
    const auto releasing = WaitState(tracker, brain, [](const auto &state) { return !state.active; },
        "an inactive state while the planner is released");
    Require(releasing.session == first.session, "releasing keeps the run");
    tracker.stopping = false;
    static_cast<void>(Fresh(tracker, brain));
    planner->Stop();
    std::optional<brain_link::RobotStateSample> last;
    for (int attempt = 0; attempt < 20 && !(last && !last->active); ++attempt) {
        if (const auto state = brain.Latest(50)) last = state;
    }
    Require(last && !last->active && last->session == first.session, "stopping must leave an inactive state behind");

    // An argument that is not a preset key fails the run.
    tracker.Argument("unknown");
    tracker.Start();
    const std::string unknown = tracker.Failure();
    Require(unknown.find("unknown instruction preset: unknown") != std::string::npos,
        "an unknown preset must fail the planner: " + unknown);
    planner->Stop();
}

// RL time follows the wall clock here.
void TestInstructionMode() {
    const TempYaml yaml(Endpoints("instructions") +
        "    command:\n      instruction_mode: true\n      presets:\n"
        "        - {key: fridge, display_name: Fridge, instruction: open the fridge}\n"
        "        - {key: close, display_name: Close, instruction: close the door}\n"
        "    first_chunk_timeout: 2.0\n    hold_timeout: 2.0\n");
    const auto planner = Create(yaml);
    Brain brain("instructions");
    Tracker tracker(*planner);
    tracker.Start();
    const auto start = Fresh(tracker, brain);
    Require(!start.active && start.instruction.empty(), "entering must not issue the first preset");
    tracker.time_s += 30.0;
    tracker.Step();
    Require(!tracker.output, "idle has no first-chunk deadline");
    tracker.Argument("fridge");
    const auto open = WaitState(tracker, brain, [](const auto &s) {
        return s.active && s.instruction == "open the fridge";
    }, "the selected preset");
    Connect(tracker, brain);
    tracker.Argument("close");
    tracker.Step();
    Require(!tracker.output, "a new instruction must immediately withdraw the previous reference");
    const auto close = WaitState(tracker, brain, [](const auto &s) {
        return s.active && s.instruction == "close the door";
    }, "the replacement instruction");
    Require(open.session == close.session && open.session == start.session, "instruction restarted the planner");
    Require(!Deliver(tracker, brain, brain.Chunk(open, 0.1F)), "late result crossed the instruction boundary");
    Connect(tracker, brain);
    tracker.Argument("");
    tracker.Step();
    Require(!tracker.output, "stop must immediately withdraw active motion");
    const auto idle = WaitState(tracker, brain, [](const auto &s) { return !s.active; }, "standby");
    Require(!Deliver(tracker, brain, brain.Chunk(idle, 0.2F)), "idle must ignore even matching chunks");
    tracker.time_s += 30.0;
    tracker.Step();
    tracker.Argument("close");
    const auto resumed = WaitState(tracker, brain, [](const auto &s) { return s.active; }, "resume");
    Require(resumed.session == close.session && resumed.instruction_sequence > close.instruction_sequence,
        "resume must request a fresh result from the same session");
    Connect(tracker, brain);
    planner->Stop();
}

void TestTimeouts() {
    const TempYaml yaml(Endpoints("timeouts") + kPresets +
        "    first_chunk_timeout: 1.0\n    hold_timeout: 0.2\n");
    const auto planner = Create(yaml);
    Brain brain("timeouts");
    Tracker tracker(*planner);
    tracker.sleep_ms = 20;
    tracker.Start();

    // Without a brain answering, the planner gives up.
    const double started_s = tracker.time_s;
    const std::string no_chunk = tracker.Failure();
    Require(no_chunk.find("no action chunk arrived within 1.00 s") != std::string::npos &&
        tracker.time_s > started_s + 1.0 && tracker.time_s < started_s + 1.1,
        "a planner without chunks must fail after the first-chunk timeout: " + no_chunk);

    // Chunks that stop arriving: the last row is held for hold_timeout only.
    planner->Stop();
    tracker.Start();
    Connect(tracker, brain);
    const double end_s = tracker.output->reference.start_time_s + tracker.output->reference.Schedule().duration;
    const std::string stopped = tracker.Failure();
    Require(stopped.find("action chunks stopped arriving") != std::string::npos &&
        tracker.time_s > end_s + 0.2 && tracker.time_s < end_s + 0.3,
        "a silent brain must fail the planner once the hold timeout passed: " + stopped);

    // A planner being released reports neither.
    planner->Stop();
    tracker.Start();
    tracker.stopping = true;
    Require(tracker.Failure(80).empty(), "a planner being released must not report missing chunks");
    planner->Stop();
}

void TestFreeText() {
    {
        const TempYaml yaml(Endpoints("text"));
        const auto planner = Create(yaml);
        Brain brain("text");
        Tracker tracker(*planner);
        tracker.Argument("wave at the camera");
        tracker.Start();
        const auto state = WaitState(tracker, brain, [](const auto &) { return true; }, "a robot state");
        Require(state.instruction == "wave at the camera", "without presets the argument is the instruction");
        planner->Stop();

        tracker.Argument("");
        tracker.Start();
        const std::string missing = tracker.Failure();
        Require(missing.find("carries no instruction") != std::string::npos,
            "a start without an instruction must fail: " + missing);
        planner->Stop();
    }
    {
        const TempYaml yaml(Endpoints("default") + "    instruction: stand still\n");
        const auto planner = Create(yaml);
        Brain brain("default");
        Tracker tracker(*planner);
        tracker.Argument("");
        tracker.Start();
        const auto state = WaitState(tracker, brain, [](const auto &) { return true; }, "a robot state");
        Require(state.instruction == "stand still", "the configured instruction serves a start without argument");
        planner->Stop();
    }
}

void TestConfiguration() {
    const auto rejected = [](const std::string &body, const std::string &message) {
        try {
            const TempYaml yaml(body);
            static_cast<void>(Create(yaml));
        } catch (const std::exception &) {
            return;
        }
        throw std::runtime_error(message);
    };
    rejected("    state_endpoint: " + Endpoint("only_state") + "\n", "both endpoints are required");
    rejected(Endpoints("timeout") + "    hold_timeout: 0\n", "timeouts must be positive");
    rejected(Endpoints("latency") + "    max_latency: -1\n", "the latency limit must be positive");
    rejected(Endpoints("preset") +
        "    command:\n      presets:\n        - {key: a, display_name: A}\n",
        "a preset needs an instruction");
    rejected(Endpoints("long") + "    instruction: " + std::string(256, 'x') + "\n",
        "an instruction longer than the message limit must be rejected");
    rejected("    state_endpoint: bad-address\n    action_endpoint: " + Endpoint("bad_action") + "\n",
        "an endpoint that cannot be bound must be rejected");
}

}  // namespace

int main() {
    try {
        TestExchange();
        TestInstructionMode();
        TestTimeouts();
        TestFreeText();
        TestConfiguration();
    } catch (const std::exception &error) {
        std::cerr << "test_brain_planner: FAIL - " << error.what() << "\n";
        return 1;
    }
    std::cout << "test_brain_planner: PASS\n";
    return 0;
}
