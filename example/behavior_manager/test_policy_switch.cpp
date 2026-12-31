/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_policy_switch.cpp
 * @brief Verify asynchronous policy results, rollback, FSM availability and driver tasks
 */

#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "behavior_manager.h"
#include "driver_task.h"
#include "rl_test_model.h"
#include "transport_packet.h"

namespace {
namespace fs = std::filesystem;
using Phase = robot_base::PolicySwitchStatus::Phase;
using State = behavior_manager::StateName;

void Require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

class Fixture {
public:
    // restricted: "other" and the catalog action "motion" are enabled in simulation only.
    // tasks: lines below behavior_manager.
    explicit Fixture(const std::string &initial = "good", bool restricted = false,
            const std::string &extra = "", const std::string &tasks = "") {
        const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
        directory_ = fs::temp_directory_path() / ("policy_switch_" + std::to_string(nonce));
        Require(fs::create_directory(directory_), "cannot create test directory");
        std::ofstream model(directory_ / "identity.onnx", std::ios::binary);
        const auto &bytes = behavior_manager::testing::kIdentityModel;
        model.write(reinterpret_cast<const char *>(bytes), sizeof(bytes));
        Require(model.good(), "cannot write test model");
        std::ofstream yaml(Path());
        yaml << "driver: {backend: mujoco}\n"
            "robot_base:\n"
            "  joint_names: [leg, arm, spare]\n"
            "  name: policy_switch_test\n"
            "  robot_dir: .\n"
            "  num_dof: 3\n"
            "  default_joint_pos: [0, 0, 0]\n"
            "  kp: [1, 1, 1]\n"
            "  kd: [0.1, 0.1, 0.1]\n"
            "behavior_manager:\n"
            "  safety: {max_roll: 0.7, max_pitch: 0.7}\n"
            "  damp_kd: [0.1, 0.1, 0.1]\n"
            "  home: {gain_ramp_duration: 0.01, move_duration: 0.01}\n"
            "  zero: {move_duration: 0.01, settle_duration: 0.01}\n"
            << tasks <<
            "rl_policy:\n"
            "  type: onnx_infer\n"
            "  rl_dt: 0.02\n"
            "  onnx_infer:\n"
            << "    default_policy: " << initial << "\n"
            "    policy_names: [good, missing, other, chain, finite, catalog]\n"
            "    policies:\n"
            "      catalog:\n"
            "        switch_group: locomotion\n"
            "        policy_actions:\n"
            "          idle_policy: good\n"
            "          action_names: [motion, tilted, broken]\n"
            "          actions:\n"
            << "            motion: {policy: clip" << (restricted ? ", enabled_in: [sim]" : "") << "}\n"
            "            tilted: {policy: clip, sim_attitude_limits: [1.3, 1.2]}\n"
            "            broken: {policy: clip_missing}\n";
        for (const std::string name : {"good", "missing", "other", "chain", "finite", "clip", "clip_missing"}) {
            yaml << "      " << name << ":\n"
                << "        model_path: " << (name == "missing" || name == "clip_missing"
                    ? "missing.onnx" : "identity.onnx") << "\n"
                << "        runtime: {provider: cpu}\n"
                "        model_io:\n"
                "          inputs: [{name: obs, source: observation}]\n"
                "          outputs: [{name: action, target: action}]\n"
                "        action_scale: [1.0]\n"
                "        rl_default_pos: [0, 0, 0]\n"
                "        switch_group: locomotion\n"
                "        policy_switch: {transition_duration: 0.1}\n"
                << "        kp: " << (name == "other" ? "[10, 10, 10]" : "[1, 1, 1]") << "\n"
                << "        kd: " << (name == "other" ? "[2, 2, 2]" : "[0.1, 0.1, 0.1]") << "\n"
                "        observation:\n"
                << "          segment_0_terms: " << (name == "finite" || name == "clip"
                    ? "[phase, ref_motion_phase]" : "[ang_vel]") << "\n";
            if (name == "chain") {
                yaml << "        prerequisite: {policy: good, duration: 0.1}\n";
            }
            if (name == "other")
                yaml << "        sim_use_policy_attitude_limits: true\n        max_roll: 2.0\n        max_pitch: 1.5\n";
            if (name == "finite") {
                yaml << "        motion_length: 0.1\n        return_policy: good\n";
            }
            if (name == "clip") yaml << "        motion_length: 0.4\n";
            if (restricted && name == "other") yaml << "        enabled_in: [sim]\n";
            if (name == "missing") yaml << extra;
        }
        Require(yaml.good(), "cannot write test config");
    }

    ~Fixture() {
        std::error_code error;
        fs::remove_all(directory_, error);
    }

    std::string Path() const { return (directory_ / "config.yaml").string(); }
    void Write(const std::string &name, const std::string &text) const {
        std::ofstream(directory_ / name) << text;
    }

private:
    fs::path directory_;
};

class Probe {
public:
    explicit Probe(const std::string &config) : manager(config) {
        manager.Init();
        sensor = robot_base::RobotData::FromYaml(config);
    }

    void Step() {
        sensor.time += 0.001;
        manager.SetSensorData(sensor);
        manager.SetCommand(command);
        manager.Step(0.001F, 0.02F);
        Require(!manager.CurrentFault().latched, "unexpected robot fault");
        Require(transport::CanEncodeInteractionStatus(manager.CurrentInteractionStatus()),
            "action status cannot be transmitted");
        const auto result = manager.CurrentPolicySwitchStatus();
        if (result.phase == Phase::IDLE)
            Require(result.sequence == 0 && result.policy.empty() && result.detail.empty(),
                "internal action handoff corrupted the idle policy-switch status");
    }

    void Request(const std::string &policy, uint64_t sequence) {
        command = {};
        command.switch_policy = policy;
        command.policy_request_sequence = sequence;
        Step();
    }

    void Wait(Phase phase) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (manager.CurrentPolicySwitchStatus().phase == Phase::PREPARING &&
            std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            Step();
        }
        Require(manager.CurrentPolicySwitchStatus().phase == phase, "unexpected switch result");
        Require(manager.CurrentPolicySwitchStatus().sequence == command.policy_request_sequence,
            "switch sequence mismatch");
        Require(manager.CurrentPolicySwitchStatus().policy == command.switch_policy,
            "switch target mismatch");
    }

    void Key(int key, State expected) {
        command = {};
        command.key = key;
        Step();
        Require(manager.CurrentState() == expected, "FSM request was blocked");
    }

    void Tick(int count) {
        for (int i = 0; i < count; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            Step();
        }
    }

    void EnterRl() {
        Key(1, State::DAMP);
        Key(4, State::HOME);
        command = {};
        Tick(30);
        Key(2, State::ZERO);
        command = {};
        Tick(30);
        Key(3, State::RL);
        command = {};
        Tick(50);
    }

    behavior_manager::BehaviorManagerClass manager;
    robot_base::Command command;
    robot_base::RobotData sensor;
};

void Run() {
    Fixture fixture;
    Probe probe(fixture.Path());
    probe.Request("good", 1);
    probe.Wait(Phase::READY);
    probe.Key(1, State::DAMP);

    probe.Request("missing", 2);
    probe.Wait(Phase::FAILED);
    Require(!probe.manager.CurrentPolicySwitchStatus().detail.empty(), "missing error detail");
    Require(probe.manager.CurrentPolicySwitchStatus().detail.find("missing.onnx") !=
        std::string::npos, "failure did not exercise the missing-model path");
    Require(probe.manager.CurrentPolicyName() == "good", "failure replaced the active policy");
    probe.Key(4, State::HOME);
    probe.Request("other", 3);
    probe.Wait(Phase::REJECTED);
    probe.Key(1, State::DAMP);

    probe.Request("missing", 4);
    probe.Wait(Phase::FAILED);
    // Same policy, new sequence: retry without needing an intervening empty heartbeat.
    probe.Request("missing", 5);
    probe.Wait(Phase::FAILED);
    probe.Request("chain", 6);
    probe.Wait(Phase::READY);
    Require(probe.manager.CurrentPolicyName() == "good", "prerequisite was not preserved");

    // Supersede a failing load before its future is polled.
    probe.Request("missing", 7);
    probe.Request("other", 8);
    probe.Wait(Phase::READY);
    Require(probe.manager.CurrentPolicyName() == "other", "new request was lost");

    probe.Request("missing", 9);
    probe.Key(-1, State::POWER_OFF);
    Require(!probe.manager.GetOutput().enable, "power-off retained actuation");
    // Also reject combined switch + power-off commands.
    probe.command.switch_policy = "good";
    probe.command.policy_request_sequence = 10;
    probe.Step();
    probe.Wait(Phase::REJECTED);
    Require(!probe.manager.GetOutput().enable, "rejected request enabled actuation");
    probe.Request("not_in_operator_catalog", 11);
    probe.Wait(Phase::REJECTED);
    Require(probe.manager.CurrentPolicyName() == "other", "hidden policy request changed active policy");
}

void TestTimedMotionStartsAtZero() {
    Fixture fixture("finite");
    Probe probe(fixture.Path());
    probe.Key(1, State::DAMP);
    probe.Key(4, State::HOME);
    probe.command = {};
    probe.Tick(30);
    probe.Key(2, State::ZERO);
    probe.command = {};
    probe.Tick(30);
    probe.Key(3, State::RL);
    probe.command = {};
    for (int i = 0; i < 200 && probe.manager.GetOutput().target_pos[1] == 0.0; ++i)
        probe.Tick(1);
    const auto output = probe.manager.GetOutput();
    Require(std::abs(output.target_pos[0]) < 1e-7 &&
        std::abs(output.target_pos[1] - 1.0) < 1e-7 &&
        std::abs(output.target_pos[2]) < 1e-7, "timed motion skipped frame zero");
    probe.Key(-1, State::POWER_OFF);
}

void TestLiveSwitch() {
    Fixture fixture;
    Probe probe(fixture.Path());
    probe.Request("good", 1);
    probe.Wait(Phase::READY);
    probe.EnterRl();
    probe.Request("other", 2);
    probe.Wait(Phase::READY);
    Require(probe.manager.CurrentState() == State::RL, "switch left RL");
    Require(probe.manager.CurrentPolicyName() == "other", "plain policy cannot hand off");
    Require(probe.manager.GetOutput().kp[0] == 1.0, "handoff jumped to new KP before first action");
    probe.Tick(50);
    Require(probe.manager.GetOutput().kp[0] > 1.0 && probe.manager.GetOutput().kp[0] < 10.0,
        "KP did not interpolate during handoff");
    Require(probe.manager.GetOutput().kd[0] > 0.1 && probe.manager.GetOutput().kd[0] < 2.0,
        "KD did not interpolate during handoff");
    probe.Tick(100);
    Require(std::abs(probe.manager.GetOutput().kp[0] - 10.0) < 1e-8,
        "handoff did not reach target gains");

    probe.Request("missing", 3);
    probe.Wait(Phase::FAILED);
    Require(probe.manager.CurrentState() == State::RL && probe.manager.GetOutput().enable &&
        probe.manager.CurrentPolicyName() == "other", "load failure interrupted active control");

    probe.Request("missing", 30);
    probe.Request("other", 31);
    probe.Wait(Phase::READY);
    probe.Tick(50);
    Require(probe.manager.CurrentPolicyName() == "other" &&
        probe.manager.CurrentPolicySwitchStatus().phase == Phase::READY,
        "returning to the active policy did not cancel an in-flight load");

    probe.Request("good", 32);
    probe.command = {};
    probe.Tick(120);
    Require(probe.manager.CurrentPolicyName() == "other" &&
        probe.manager.CurrentPolicySwitchStatus().phase == Phase::REJECTED,
        "a withdrawn numbered switch installed the pending policy");

    probe.Request("chain", 33);
    for (int i = 0; i < 2000 && probe.manager.CurrentPolicyName() != "good"; ++i) probe.Tick(1);
    Require(probe.manager.CurrentPolicyName() == "good" &&
        probe.manager.CurrentPolicySwitchStatus().phase == Phase::PREPARING,
        "did not enter the running prerequisite");
    probe.command = {};
    probe.command.vx = 0.25F;
    probe.Step();
    Require(probe.manager.CurrentVelocity()[0] == probe.command.vx &&
        probe.manager.CurrentPolicySwitchStatus().phase == Phase::REJECTED,
        "withdrawing a running prerequisite suppressed manual control");
    probe.Tick(120);
    Require(probe.manager.CurrentPolicyName() == "good", "a withdrawn chain reached the final policy");

    probe.Request("other", 34);
    probe.Wait(Phase::READY);
    probe.Request("chain", 4);
    int prerequisite_ticks = 0;
    for (int i = 0; i < 2000 && probe.manager.CurrentPolicyName() != "chain"; ++i) {
        if (probe.manager.CurrentPolicyName() == "good") ++prerequisite_ticks;
        probe.Tick(1);
    }
    Require(probe.manager.CurrentPolicyName() == "chain" && prerequisite_ticks >= 99,
        "prerequisite duration included preparation or previous-policy time");
    Require(probe.manager.CurrentState() == State::RL, "prerequisite handoff exited RL");
    probe.Request("finite", 5);
    probe.Wait(Phase::READY);
    Require(probe.manager.CurrentPolicyName() == "finite", "finite policy did not enter");
    for (int i = 0; i < 1000 && probe.manager.CurrentPolicyName() != "good"; ++i) probe.Tick(1);
    Require(probe.manager.CurrentPolicyName() == "good" && probe.manager.CurrentState() == State::RL,
        "finite motion did not return to the configured policy without leaving RL");
    probe.Key(-1, State::POWER_OFF);
}

void TestPolicyActions() {
    using ActionPhase = robot_base::InteractionStatus::Phase;
    using Operation = robot_base::InteractionRequest::Operation;
    Fixture fixture("catalog");
    Probe probe(fixture.Path());
    probe.EnterRl();
    probe.Tick(600);
    Require(probe.manager.CurrentPolicyName() == "catalog" &&
        probe.manager.CurrentInteractionStatus().phase == ActionPhase::IDLE,
        "selecting an action catalog started a motion automatically");
    probe.command.interaction = {100, Operation::CANCEL, ""};
    probe.Step();
    Require(probe.manager.CurrentInteractionStatus().phase == ActionPhase::IDLE,
        "cancelling idle mode created a phantom finished action");
    const auto action = [&](const std::string &key, uint64_t sequence) {
        probe.command = {};
        probe.command.interaction = {sequence, Operation::START, key};
        probe.Step();
    };
    const auto wait_policy = [&](const std::string &name) {
        for (int i = 0; i < 5000 && probe.manager.CurrentPolicyName() != name; ++i) probe.Tick(1);
        Require(probe.manager.CurrentPolicyName() == name, "action policy did not become active: " + name);
        Require(probe.manager.CurrentPolicySelectionName() == "catalog", "action changed selected mode");
    };
    action("unknown", 1);
    Require(!probe.manager.CurrentInteractionStatus().request_accepted, "unknown action accepted");
    action("motion", 2);
    wait_policy("clip");
    for (int i = 0; i < 1000 && probe.manager.CurrentInteractionStatus().progress == 0.0F; ++i)
        probe.Tick(1);
    const float progress = probe.manager.CurrentInteractionStatus().progress;
    Require(progress > 0.0F && progress < 1.0F, "action catalog did not forward motion progress");
    action("unknown", 20);
    Require(!probe.manager.CurrentInteractionStatus().request_accepted &&
        probe.manager.CurrentInteractionStatus().action == "motion", "rejected request replaced active action");
    Require(probe.manager.CurrentInteractionStatus().progress >= progress,
        "rejected request reset active motion progress");
    wait_policy("catalog");
    Require(probe.manager.CurrentInteractionStatus().phase == ActionPhase::FINISHED,
        "finite action did not return to idle");
    probe.Tick(600);  // Same request is repeated by the heartbeat, never replayed.
    Require(probe.manager.CurrentPolicyName() == "catalog", "finished action restarted from a stale request");

    action("broken", 3);
    for (int i = 0; i < 5000 && probe.manager.CurrentInteractionStatus().phase != ActionPhase::REJECTED; ++i)
        probe.Tick(1);
    Require(probe.manager.CurrentInteractionStatus().phase == ActionPhase::REJECTED &&
        probe.manager.CurrentPolicyName() == "catalog" && probe.manager.GetOutput().enable,
        "failed action load interrupted standby");

    action("motion", 4);
    probe.command.interaction = {5, Operation::CANCEL, ""};
    probe.Tick(600);
    Require(probe.manager.CurrentPolicyName() == "catalog", "cancel during preparation started the action");
    action("motion", 6);
    wait_policy("clip");
    probe.command.interaction = {7, Operation::CANCEL, ""};
    wait_policy("catalog");
    Require(probe.manager.CurrentState() == State::RL, "action cancellation left RL");

    action("motion", 8);
    wait_policy("clip");
    probe.Key(-1, State::POWER_OFF);
    probe.command = {};
    wait_policy("catalog");
    Require(!probe.manager.GetOutput().enable, "standby reload enabled power-off motors");
    probe.Tick(50);
    probe.EnterRl();
    probe.Tick(600);
    Require(probe.manager.CurrentPolicyName() == "catalog", "re-entering RL replayed the previous action");
    probe.Request("clip", 2);
    probe.Wait(Phase::REJECTED);
    Require(probe.manager.CurrentPolicyName() == "catalog", "hidden child appeared as a selectable mode");
    action("motion", 9);
    wait_policy("clip");
    probe.Request("other", 3);
    probe.Wait(Phase::READY);
    Require(probe.manager.CurrentPolicySelectionName() == "other", "mode switch kept stale action ownership");
    probe.Key(-1, State::POWER_OFF);
}

void TestActionAttitudeLimits() {
    using Environment = robot_base::RuntimeEnvironment;
    for (auto environment : {Environment::SIMULATION, Environment::REAL}) {
        Fixture fixture("catalog");
        Probe probe(fixture.Path());
        probe.sensor.environment = environment;
        probe.EnterRl();
        probe.command.interaction = {1, robot_base::InteractionRequest::Operation::START, "tilted"};
        for (int i = 0; i < 5000 && probe.manager.CurrentPolicyName() != "clip"; ++i) probe.Tick(1);
        Require(probe.manager.CurrentPolicyName() == "clip", "tilt-only action did not start");
        const auto tilt = [&]() {
            probe.sensor.rpy[1] = 1.0;
            probe.manager.SetSensorData(probe.sensor);
            probe.manager.Step(0.001F, 0.02F);
            return probe.manager.CurrentFault().latched;
        };
        if (environment == Environment::REAL) {
            Require(tilt(), "action override changed the hardware attitude limit");
            continue;
        }
        Require(!tilt(), "action without reference_file ignored its simulation attitude limits");
        probe.sensor.rpy[1] = 0.0;
        for (int i = 0; i < 5000 && probe.manager.CurrentPolicyName() != "catalog"; ++i) probe.Tick(1);
        Require(probe.manager.CurrentPolicyName() == "catalog" && tilt(),
            "action attitude limits leaked into standby");
    }
}

void TestSimAttitudeLimits() {
    using Environment = robot_base::RuntimeEnvironment;
    const auto check = [](const char *policy, Environment environment, bool rl, double pitch, bool allowed) {
        Fixture fixture(policy);
        Probe probe(fixture.Path());
        probe.sensor.environment = environment;
        if (rl) probe.EnterRl();
        else probe.Key(1, State::DAMP);
        probe.sensor.rpy[1] = pitch;
        probe.manager.SetSensorData(probe.sensor);
        probe.manager.SetCommand({});
        probe.manager.Step(0.001F, 0.02F);
        const auto fault = probe.manager.CurrentFault();
        Require(allowed ? !fault.latched :
            fault.latched && fault.source == robot_base::FaultSource::SAFETY_MONITOR,
            "wrong attitude envelope for state, policy or environment");
    };
    check("other", Environment::SIMULATION, true, 1.2, true);
    check("other", Environment::SIMULATION, true, 1.55, false);
    check("good", Environment::SIMULATION, true, 0.8, false);
    check("other", Environment::SIMULATION, false, 0.8, false);
    check("other", Environment::REAL, true, 0.8, false);
    check("other", Environment::UNKNOWN, true, 0.8, false);
}

void TestEnvironmentAvailability() {
    using ActionPhase = robot_base::InteractionStatus::Phase;
    using Environment = robot_base::RuntimeEnvironment;
    using Operation = robot_base::InteractionRequest::Operation;
    {
        Fixture fixture("good", true);
        Probe probe(fixture.Path());
        // Before the driver reports its backend only unrestricted entries are available.
        probe.Request("other", 1);
        probe.Wait(Phase::REJECTED);
        probe.sensor.environment = Environment::REAL;
        probe.Request("other", 2);
        probe.Wait(Phase::REJECTED);
        Require(probe.manager.CurrentPolicySwitchStatus().detail.find("real environment") !=
            std::string::npos, "rejection did not name the environment");
        Require(probe.manager.CurrentPolicyName() == "good", "disabled policy replaced the active one");
        probe.sensor.environment = Environment::SIMULATION;
        probe.Request("other", 3);
        probe.Wait(Phase::READY);
        Require(probe.manager.CurrentPolicyName() == "other", "policy enabled in simulation was not selected");
    }
    {
        Fixture fixture("catalog", true);
        Probe probe(fixture.Path());
        probe.sensor.environment = Environment::REAL;
        probe.EnterRl();
        probe.Tick(600);
        probe.command.interaction = {1, Operation::START, "motion"};
        probe.Tick(600);
        const auto status = probe.manager.CurrentInteractionStatus();
        Require(status.sequence == 1 && !status.request_accepted && status.phase == ActionPhase::REJECTED &&
            probe.manager.CurrentPolicyName() == "catalog", "action disabled on the robot was started");
        probe.sensor.environment = Environment::SIMULATION;
        probe.command.interaction = {2, Operation::START, "motion"};
        for (int i = 0; i < 5000 && probe.manager.CurrentPolicyName() != "clip"; ++i) probe.Tick(1);
        Require(probe.manager.CurrentPolicyName() == "clip", "action enabled in simulation did not start");
        probe.Key(-1, State::POWER_OFF);
    }
    {
        // A restricted default policy must not run where it is disabled.
        Fixture fixture("other", true);
        Probe probe(fixture.Path());
        probe.sensor.environment = Environment::REAL;
        probe.Key(1, State::DAMP);
        probe.Key(4, State::HOME);
        probe.command = {};
        probe.Tick(30);
        probe.Key(2, State::ZERO);
        probe.command = {};
        probe.Tick(30);
        probe.command.key = 3;
        probe.Tick(5);
        Require(probe.manager.CurrentState() == State::ZERO, "disabled default policy entered RL");
        probe.sensor.environment = Environment::SIMULATION;
        probe.Key(3, State::RL);
        probe.Key(-1, State::POWER_OFF);
    }
    // An automatic return target must be enabled wherever its source is.
    bool rejected = false;
    try {
        Fixture fixture("good", true, "        return_policy: other\n");
        Probe probe(fixture.Path());
    } catch (const std::runtime_error &error) {
        rejected = std::string(error.what()).find("enabled_in") != std::string::npos;
    }
    Require(rejected, "return_policy into a restricted policy was accepted");
}
// Policies without planners: the manager answers planner requests itself.
void TestPlannerRequestsWithoutPlanner() {
    using Operation = robot_base::PlannerRequest::Operation;
    using PlannerPhase = robot_base::PlannerStatus::Phase;
    Fixture fixture;
    Probe probe(fixture.Path());
    const auto status = [&] {
        const auto result = probe.manager.CurrentPlannerStatus();
        Require(transport::CanEncodePlannerStatus(result), "planner status cannot be transmitted");
        return result;
    };
    Require(status().sequence == 0 && status().phase == PlannerPhase::IDLE && status().detail.empty(),
        "planner status must start idle");
    probe.command.planner = {3, Operation::START, "walker", ""};
    probe.Step();
    Require(status().sequence == 3 && !status().request_accepted && status().planner == "walker" &&
        status().phase == PlannerPhase::IDLE && status().detail.find("RL state") != std::string::npos,
        "a planner request outside RL was not rejected");
    probe.command = {};
    probe.EnterRl();
    Require(status().sequence == 0, "a rejection must not outlive the state it was made in");
    probe.command.planner = {4, Operation::START, "walker", ""};
    probe.Tick(40);
    Require(status().sequence == 4 && !status().request_accepted && status().planner == "walker" &&
        status().detail.find("no motion planner") != std::string::npos,
        "a planner request for a policy without planners was not rejected");
    probe.command.planner = {5, Operation::STOP, "", ""};
    probe.Tick(40);
    Require(status().sequence == 5 && !status().request_accepted, "a stop without planners was not rejected");
    // A repeated sequence and an empty request are not new requests.
    probe.command.planner = {5, Operation::START, "other", ""};
    probe.Tick(5);
    Require(status().sequence == 5 && status().planner.empty(), "a repeated sequence was handled again");
    probe.command.planner = {};
    probe.Tick(5);
    Require(status().sequence == 5, "an empty request replaced the last result");
    Require(probe.manager.CurrentState() == State::RL && probe.manager.CurrentPolicyName() == "good",
        "rejected planner requests disturbed the running policy");
    probe.Key(-1, State::POWER_OFF);
}

using ActionPhase = robot_base::InteractionStatus::Phase;
using ActionOperation = robot_base::InteractionRequest::Operation;

const char kTasks[] =
    "  driver_tasks:\n"
    "    action_names: [pick]\n"
    "    actions:\n"
    "      pick: {policies: [good, chain, catalog]}\n";

void TestDriverTaskTracking() {
    using behavior_manager::DriverTask;
    const robot_base::InteractionRequest start{4, ActionOperation::START, "pick"};
    const auto expect = [](const DriverTask &task, uint64_t sequence, bool accepted, ActionPhase phase) {
        const auto &status = task.GetStatus();
        Require(status.sequence == sequence && status.request_accepted == accepted && status.phase == phase,
            "unexpected driver task status");
        Require(transport::CanEncodeInteractionStatus(status) &&
            transport::CanEncodeInteractionRequest(task.Outgoing()), "driver task cannot be transmitted");
    };
    {
        // No answer. The result of an earlier task must not count as one.
        DriverTask task;
        task.Start(start, "good");
        task.Update({3, true, ActionPhase::FINISHED, 1.0F, "pick"}, {}, 0.9);
        Require(task.Running() && task.GetStatus().sequence == 0, "a pending request was answered early");
        task.Update({3, true, ActionPhase::FINISHED, 1.0F, "pick"}, {}, 0.2);
        Require(!task.Running() && !task.Detail().empty(), "a silent driver kept the task");
        expect(task, 4, false, ActionPhase::REJECTED);
        task.Update({}, {}, DriverTask::kResultShownS);
        expect(task, 4, false, ActionPhase::IDLE);
    }
    {
        DriverTask task;
        task.Start(start, "good");
        task.Update({4, false, ActionPhase::REJECTED, 0.0F, "pick"}, "no such task", 0.01);
        expect(task, 4, false, ActionPhase::REJECTED);
        Require(task.Detail() == "no such task", "the driver's reason was lost");
    }
    {
        // Cancelled before the driver saw the start, so it only reports the cancel.
        DriverTask task;
        task.Start(start, "good");
        task.Cancel(5);
        expect(task, 5, true, ActionPhase::BLEND_IN);
        task.Update({5, true, ActionPhase::IDLE, 0.0F, ""}, {}, 0.01);
        expect(task, 5, true, ActionPhase::FINISHED);
        Require(task.Outgoing().operation == ActionOperation::NONE, "a finished task kept its request");
    }
    {
        // An accepted task that fails later keeps the accepted request.
        DriverTask task;
        task.Start(start, "good");
        task.Update({4, true, ActionPhase::PLAYING, 0.5F, "pick"}, {}, 0.01);
        expect(task, 4, true, ActionPhase::PLAYING);
        task.Update({4, true, ActionPhase::HOLDING, 0.5F, "pick"}, "stuck", 0.01);
        Require(task.Running() && task.Detail() == "stuck", "a held failure ended the task");
        task.Update({4, true, ActionPhase::REJECTED, 0.5F, "pick"}, "stuck", 0.01);
        expect(task, 4, true, ActionPhase::REJECTED);
    }
    {
        // The driver restarted.
        DriverTask task;
        task.Start(start, "good");
        task.Update({4, true, ActionPhase::PLAYING, 0.5F, "pick"}, {}, 0.01);
        task.Update({}, {}, 0.01);
        Require(!task.Running(), "a task survived its driver");
        expect(task, 4, true, ActionPhase::REJECTED);
    }
}

void TestDriverTask() {
    Fixture fixture("good", false, "", kTasks);
    Probe probe(fixture.Path());
    uint64_t sequence = 0;
    const auto status = [&] { return probe.manager.CurrentInteractionStatus(); };
    const auto sent = [&] { return probe.manager.GetOutput().task; };
    const auto request = [&](ActionOperation operation, const std::string &action) {
        probe.command = {};
        probe.command.interaction = {++sequence, operation, action};
        probe.Tick(3);
    };
    const auto reply = [&](ActionPhase phase, float progress) {
        const bool idle = phase == ActionPhase::IDLE;
        probe.sensor.task = {sent().sequence, true, phase, progress, idle ? "" : "pick"};
        probe.Tick(3);
    };
    const auto begin = [&] {
        request(ActionOperation::START, "pick");
        Require(sent().sequence == sequence && sent().operation == ActionOperation::START &&
            sent().action == "pick", "the request did not reach the driver");
        reply(ActionPhase::PLAYING, 0.0F);
        Require(status().sequence == sequence && status().request_accepted &&
            status().phase == ActionPhase::PLAYING && status().action == "pick", "the task did not start");
    };

    // Outside RL nothing is sent, and the request does not run after entering RL.
    request(ActionOperation::START, "pick");
    Require(sent().operation == ActionOperation::NONE, "a task was requested outside RL");
    const auto stale = probe.command.interaction;
    probe.EnterRl();
    probe.command.interaction = stale;
    probe.Tick(30);
    Require(sent().operation == ActionOperation::NONE, "a request made outside RL started the task");

    // While the task runs the robot stands still and every competing request is refused.
    begin();
    const uint64_t first = sequence;
    probe.command.vx = 0.3F;
    probe.Tick(5);
    Require(probe.manager.CurrentVelocity()[0] == 0.0, "the robot may walk during a driver task");
    reply(ActionPhase::PLAYING, 0.5F);
    Require(status().progress == 0.5F, "progress was not forwarded");
    request(ActionOperation::START, "pick");
    Require(status().sequence == sequence && !status().request_accepted &&
        status().phase == ActionPhase::PLAYING && sent().sequence == first,
        "a second action was not refused");
    probe.Request("other", 50);
    probe.Wait(Phase::REJECTED);
    Require(probe.manager.CurrentPolicyName() == "good" &&
        probe.manager.CurrentPolicySwitchStatus().detail.find("pick") != std::string::npos,
        "a policy switch interrupted the task");
    probe.command = {};
    probe.command.planner = {1, robot_base::PlannerRequest::Operation::START, "walker", ""};
    probe.Tick(3);
    Require(!probe.manager.CurrentPlannerStatus().request_accepted &&
        probe.manager.CurrentPlannerStatus().detail.find("pick") != std::string::npos,
        "a planner was started during the task");

    // The driver decides how a cancelled task ends, and the task stays visible until then.
    request(ActionOperation::CANCEL, "");
    Require(sent().sequence == sequence && sent().operation == ActionOperation::CANCEL &&
        status().sequence == sequence && status().request_accepted, "the cancel was not forwarded");
    reply(ActionPhase::BLEND_OUT, 0.5F);
    Require(status().phase == ActionPhase::BLEND_OUT, "the retreat is not visible");
    request(ActionOperation::CANCEL, "");
    Require(status().request_accepted && sent().sequence == sequence, "a repeated cancel was refused");
    reply(ActionPhase::FINISHED, 0.5F);
    Require(status().phase == ActionPhase::FINISHED && sent().operation == ActionOperation::NONE,
        "the cancelled task did not end");

    // Afterwards the policy is under manual control again and the task can be repeated.
    probe.command = {};
    probe.command.vx = 0.3F;
    probe.Tick(5);
    Require(probe.manager.CurrentVelocity()[0] == probe.command.vx, "manual control was not given back");
    begin();
    reply(ActionPhase::FINISHED, 1.0F);
    Require(status().phase == ActionPhase::FINISHED && status().progress == 1.0F, "the task did not finish");
    probe.Tick(30);  // Control repeats the last command.
    Require(sent().operation == ActionOperation::NONE, "a finished task was started again");

    // Leaving RL ends the task.
    begin();
    probe.Key(-1, State::POWER_OFF);
    Require(sent().operation == ActionOperation::NONE && status().phase == ActionPhase::IDLE,
        "a task survived leaving RL");
    probe.sensor.task = {};
    probe.command = {};
    probe.Tick(5);

    // A policy that is not listed does not offer the task.
    probe.Request("other", 51);
    probe.Wait(Phase::READY);
    probe.EnterRl();
    request(ActionOperation::START, "pick");
    probe.Tick(30);
    Require(sent().operation == ActionOperation::NONE && status().phase != ActionPhase::PLAYING,
        "the task ran on a policy that was not verified");
    probe.Key(-1, State::POWER_OFF);
}

void TestDriverTaskConfig() {
    const auto rejected = [](const std::string &from, const std::string &to, const std::string &reason) {
        std::string tasks = kTasks;
        tasks.replace(tasks.find(from), from.size(), to);
        try {
            Fixture fixture("good", false, "", tasks);
            Probe probe(fixture.Path());
        } catch (const std::exception &error) {
            return std::string(error.what()).find(reason) != std::string::npos;
        }
        return false;
    };
    Require(rejected("[good, chain, catalog]", "[]", "policies"), "a task without policies was accepted");
    Require(rejected("[good, chain, catalog]", "[ghost]", "ghost"), "an unknown policy was accepted");
    Require(rejected("[pick]", "[pick, pick]", "duplicate"), "a duplicate task was accepted");
    std::string tasks = kTasks;
    for (std::size_t at; (at = tasks.find("pick")) != std::string::npos;) tasks.replace(at, 4, "motion");
    bool failed = false;
    try {
        Fixture fixture("good", false, "", tasks);
        Probe probe(fixture.Path());
    } catch (const std::exception &error) {
        failed = std::string(error.what()).find("motion") != std::string::npos;
    }
    Require(failed, "a task took the name of an action of its policy");
}

}  // namespace

int main() {
    try {
        Run();
        TestTimedMotionStartsAtZero();
        TestLiveSwitch();
        TestPolicyActions();
        TestEnvironmentAvailability();
        TestSimAttitudeLimits();
        TestActionAttitudeLimits();
        TestPlannerRequestsWithoutPlanner();
        TestDriverTaskTracking();
        TestDriverTask();
        TestDriverTaskConfig();
        std::cout << "policy switch regression: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
