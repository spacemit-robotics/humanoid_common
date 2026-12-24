/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_reference_extension.cpp
 * @brief 只在测试中注册新的大脑、参考格式和跟踪器，验证真实会话与运控链路
 */

#include <nlohmann/json.hpp>
#include <unistd.h>

#include <any>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include "motion_planner/planner_binding.h"
#include "policy_adapter/policy_adapter.h"
#include "runtime/brain/session.h"

namespace {
namespace planner = behavior_manager::motion_planner;
namespace adapter = behavior_manager::policy_adapter;
using motion_reference::Reference;
using Operation = robot_base::PlannerRequest::Operation;
using Phase = robot_base::PlannerStatus::Phase;

void Require(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

template <class F>
void ExpectInvalid(F operation) {
    try {
        operation();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error("expected rejection");
}

// One scalar, no frames, sampling rate, hand joints or camera.
struct Target {
    static constexpr const char *kType = "test/target/v1";
    int position;
    bool persistent;
    std::string Validate() const { return position > 0 && position <= 255 ? "" : "invalid position"; }
    motion_reference::Timing Schedule() const {
        if (persistent) return {};
        return {0.12, 0.12, 1};
    }
    void Encode(nlohmann::json &meta, motion_reference::Bytes &out) const {
        meta["persistent"] = persistent;
        out.push_back(static_cast<unsigned char>(position));
    }
    static Target Decode(const nlohmann::json &meta, const unsigned char *data, std::size_t size) {
        Require(size == 1, "bad target size");
        return {data[0], meta.at("persistent").get<bool>()};
    }
};

struct WrongValue {
    static constexpr const char *kType = Target::kType;
};

class StateSource : public brain_runtime::Source {
public:
    void Reset() override { instruction.clear(); }
    std::optional<brain_runtime::Prediction> Predict(const brain_runtime::History &history,
            brain_runtime::Statistics &) override {
        const auto &state = history.back();
        if (instruction.empty()) instruction = state.instruction;
        Require(instruction == state.instruction && history.front().instruction == instruction,
            "old state survived a command switch");
        if (!send) return std::nullopt;
        const bool hold = instruction == "hold";
        const int position = static_cast<int>(state.joint_pos.at(0)) + (hold ? 1 : 2);
        return brain_runtime::Prediction{state.time, Reference::Make(Target{position, hold})};
    }
    bool send = true;
    std::string instruction;
};

class Tracker : public adapter::PolicyAdapter, public planner::ReferenceSink {
public:
    explicit Tracker(const adapter::Config &config) {
        Bind<Target>([this, scale = std::any_cast<int>(config.extension)](
                const Target &target, double start, bool, double now) {
            Require(start <= now, "reference starts in the future");
            value = scale * target.position;
            return std::string();
        });
        binding = std::make_unique<planner::PlannerBinding>(config.planners, *this);
    }
    const char *Type() const override { return "test_tracker"; }
    void Reset(const robot_base::RobotData &) override { binding->Reset(); }
    void HandlePlannerRequest(const robot_base::PlannerRequest &r) override { binding->SetRequest(r); }
    const robot_base::PlannerStatus *PlannerStatus() const override { return &binding->Status(); }
    void PrepareInputs(const robot_base::RobotData &, double, rl_policy::PolicyExecutor &) override {}
    std::string FollowAction(const std::string &, double) override { return "unsupported"; }
    std::string FollowTrajectory(const planner::ReferenceTrajectory &, const planner::InstallReference &,
            bool, bool, double) override { return "unsupported"; }
    planner::PlaybackState Playback(double) const override { return {}; }
    void FollowStandby(double) override { value = 0; }

    int value = 0;
    std::unique_ptr<planner::PlannerBinding> binding;
};

struct Fixture {
    const std::string base = "/tmp/brain_extension_" + std::to_string(::getpid());
    const std::string path = base + ".yaml";
    Fixture() {
        std::ofstream out(path);
        out << "robot_base: {num_dof: 2}\n"
            "brain_runtime:\n"
            "  source: test_state\n"
            "  reference_type: test/target/v1\n"
            "  state_endpoint: ipc://" << base << ".state\n"
            "  action_endpoint: ipc://" << base << ".action\n"
            "  request_gap: 0\n"
            "motion_planners:\n"
            "  probe:\n"
            "    type: brain\n"
            "    category: realtime\n"
            "    display_name: Probe\n"
            "    reference_type: test/target/v1\n"
            "    state_endpoint: ipc://" << base << ".state\n"
            "    action_endpoint: ipc://" << base << ".action\n"
            "    hold_timeout: 0.08\n"
            "    command:\n"
            "      instruction_mode: true\n"
            "      presets:\n"
            "        - {key: a, display_name: Hold, instruction: hold}\n"
            "        - {key: b, display_name: Pulse, instruction: pulse}\n"
            "rl_policy:\n"
            "  onnx_infer:\n"
            "    policies:\n"
            "      probe:\n"
            "        policy_adapter: {type: test_tracker, scale: 3, planners: [probe]}\n";
    }
    ~Fixture() {
        for (const auto *suffix : {".yaml", ".state", ".action"}) std::remove((base + suffix).c_str());
    }
};

void Exercise() {
    Fixture files;
    const auto yaml = robot_base::YamlFile::Load(files.path);
    auto setup = brain_runtime::LoadSource(yaml, {});
    auto &source = dynamic_cast<StateSource &>(*setup.source);
    brain_runtime::Session session(std::move(setup));
    auto config = adapter::LoadConfig(files.path, "probe", "");
    auto policy = adapter::Create(config, {});
    auto &tracker = dynamic_cast<Tracker &>(*policy);
    auto invalid = config;
    invalid.planners.planners.at(0).reference_type = &motion_reference::LegacySchema();
    ExpectInvalid([&] { adapter::Create(invalid, {}); });

    auto robot = robot_base::RobotData::Create(2);
    robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
    robot.joint_pos[0] = 4;
    policy->Reset(robot);
    auto step = [&] {
        robot.time += 0.005;
        tracker.binding->Step(robot, {}, robot.time, false);
        session.Spin(1);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    auto until = [&](auto done, const char *message) {
        for (int i = 0; i < 1200 && !done(); ++i) step();
        Require(done(), message);
    };
    policy->HandlePlannerRequest({1, Operation::START, "probe", "a"});
    until([&] { return tracker.value == 15; }, "persistent target not received");
    source.send = false;
    for (int i = 0; i < 80; ++i) step();
    Require(tracker.value == 15, "persistent target expired");
    policy->HandlePlannerRequest({2, Operation::START, "probe", "b"});
    step();
    Require(tracker.value == 0, "previous instruction retained its reference");
    source.send = true;
    until([&] { return tracker.value == 18; }, "timed target not received");
    source.send = false;
    until([&] { return policy->PlannerStatus()->phase == Phase::FAILED; }, "timed target did not expire");
    Require(tracker.value == 0, "expired target still active");
    source.send = true;
    policy->HandlePlannerRequest({3, Operation::START, "probe", "a"});
    until([&] { return tracker.value == 15; }, "restart after timeout failed");
    policy->HandlePlannerRequest({4, Operation::STOP, "", ""});
    until([&] { return !tracker.binding->Engaged(); }, "stop failed");
    Require(tracker.value == 0 && session.Stats().failures == 0, "stop or source failed");
}

}  // namespace

int main() {
    motion_reference::Register<Target>();
    ExpectInvalid([] { motion_reference::Register<Target>(); });
    ExpectInvalid([] { motion_reference::Lookup("test/target/v2"); });
    ExpectInvalid([] { Reference::Make(WrongValue{}); });
    Require(!Reference::Make(Target{0, true}).Validate().empty(), "invalid target accepted");
    brain_runtime::RegisterSource("test_state", [](const auto &yaml, const auto &) {
        return brain_runtime::Setup{brain_runtime::SessionConfig::FromYaml(yaml, "brain_runtime"),
            std::make_unique<StateSource>()};
    });
    adapter::RegisterAdapter("test_tracker", {
        [](const auto &config, const auto &) { return std::make_unique<Tracker>(config); },
        [](const robot_base::YamlFile &yaml, const auto &base, const auto &, auto &config) {
            config.extension = yaml.Read<int>(base + ".scale").value();
        }});
    Exercise();
    return 0;
}
