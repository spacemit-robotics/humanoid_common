/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_vla_bridge.cpp
 * @brief Brain process loop: configuration, observation pairing, scheduling and action chunks
 */

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "action_models.h"
#include "brain_link.h"
#include "cnpy.h"
#include "rgb/camera_stream.h"
#include "robot_base.h"
#include "vla_bridge.h"
#include "motion_planner/reference/latent.h"
#include "brain_service/session.h"
#include "zmq_channel.h"

namespace {

using vla_runtime::ActionModel;
using Bridge = brain_runtime::Session;
using vla_runtime::BridgeConfig;
using vla_runtime::ModelInput;
using vla_runtime::ModelOutput;

void Require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

bool Near(double value, double expected, double tolerance = 1.0e-6) {
    return std::abs(value - expected) < tolerance;
}

std::string Endpoint(const std::string &name) {
    return "ipc:///tmp/humanoid_vla_bridge_test_" + std::to_string(::getpid()) + "_" + name;
}

class TempFile {
public:
    explicit TempFile(const std::string &suffix) {
        path_ = std::filesystem::temp_directory_path() /
            ("vla_bridge_" + std::to_string(::getpid()) + "_" + std::to_string(++counter_) + suffix);
    }
    ~TempFile() { std::filesystem::remove(path_); }
    std::string Path() const { return path_.string(); }

private:
    static inline int counter_ = 0;
    std::filesystem::path path_;
};

const char *kRobot =
    "robot_base:\n"
    "  num_dof: 5\n"
    "  auxiliary_joints:\n"
    "    names: [finger_a, finger_b, finger_c]\n"
    "    kp: [1, 1, 1]\n"
    "    kd: [0.1, 0.1, 0.1]\n";

std::string Runtime(const std::string &tag, const std::string &body = "") {
    return std::string("vla_runtime:\n") +
        "  camera: {endpoint: '" + Endpoint(tag + "_camera") + "', model_input: ego_view}\n"
        "  state_endpoint: '" + Endpoint(tag + "_state") + "'\n"
        "  action_endpoint: '" + Endpoint(tag + "_action") + "'\n" + body;
}

const char *kMapping =
    "  state:\n"
    "    - {name: legs, source: joint_pos, indices: [0, 1]}\n"
    "    - {name: arms, source: joint_pos, indices: [4, 2]}\n"
    "    - {name: hand, source: aux_joint_pos, indices: [2, 0]}\n"
    "    - {name: gravity, source: projected_gravity}\n"
    "  action:\n"
    "    fps: 25\n"
    "    latent: {field: token, space: space_a, dim: 3}\n"
    "    auxiliary:\n"
    "      - {field: left, joints: [2, 0]}\n"
    "      - {field: right, joints: [1]}\n";

BridgeConfig Load(const std::string &text) {
    const TempFile file(".yaml");
    std::ofstream(file.Path()) << text;
    return BridgeConfig::FromYaml(robot_base::YamlFile::Load(file.Path()));
}

void TestConfiguration() {
    const BridgeConfig config = Load(std::string(kRobot) + Runtime("config",
        "  request_gap: 0.3\n  pair_tolerance: 0.02\n  state_timeout: 2.0\n") + kMapping);
    Require(config.camera_endpoint == Endpoint("config_camera") && config.model_camera == "ego_view" &&
        config.state_endpoint == Endpoint("config_state") && config.action_endpoint == Endpoint("config_action"),
        "endpoints must be read");
    Require(Near(config.request_gap_s, 0.3) && Near(config.pair_tolerance_s, 0.02) &&
        Near(config.state_timeout_s, 2.0), "timing must be read");
    Require(config.state.size() == 4 && config.state[1].name == "arms" &&
        config.state[1].indices == std::vector<int>({4, 2}) &&
        config.state[2].source == vla_runtime::StateGroup::Source::AUX_JOINT_POS &&
        config.state[3].source == vla_runtime::StateGroup::Source::PROJECTED_GRAVITY,
        "state groups must be read in order");
    Require(config.reference_type == "latent/v1" && config.convert, "the action mapping must be bound");

    Require(config.reference_parameters == motion_reference::Parameters{
        {"space", "space_a"}, {"dim", "3"}, {"aux_dim", "3"}}, "latent constraints not advertised");

    const BridgeConfig defaults = Load(std::string(kRobot) + Runtime("defaults") +
        "  state:\n    - {name: legs, source: joint_pos, indices: [0]}\n"
        "  action:\n    latent: {field: token, space: space_a}\n");
    const auto ref = defaults.convert(ModelOutput{1, {{"token", {1.0F}}}});
    const auto &body = ref.Get<motion_reference::Latent>();
    Require(Near(defaults.request_gap_s, 0.2) && Near(defaults.pair_tolerance_s, 0.05) &&
        Near(defaults.state_timeout_s, 1.0) && Near(body.fps, 50.0) && body.aux_dim == 0 &&
        body.aux_target_pos.empty(), "defaults: 0.2 s between requests, 50 Hz, no auxiliary targets");

    const auto rejected = [](const std::string &text, const std::string &message) {
        try {
            static_cast<void>(Load(text));
        } catch (const std::exception &) {
            return;
        }
        throw std::runtime_error(message);
    };
    const std::string head = std::string(kRobot) + Runtime("bad");
    const std::string action = "  action:\n    latent: {field: token, space: space_a}\n";
    const std::string state = "  state:\n    - {name: legs, source: joint_pos, indices: [0]}\n";
    rejected(kRobot, "a configuration without the vla_runtime node must be rejected");
    rejected(std::string(kRobot) + "vla_runtime:\n  state_endpoint: a\n  action_endpoint: b\n" + state + action,
        "the camera endpoint is required");
    rejected(head + state + "  action:\n    latent: {field: token, space: space_a, dim: 0}\n",
        "invalid advertised width must be rejected");
    rejected(head + action, "state groups are required");
    rejected(head + state, "the latent field is required");
    rejected(head + "  state:\n    - {name: legs, source: joint_pos, indices: [5]}\n" + action,
        "a joint index beyond num_dof must be rejected");
    rejected(head + "  state:\n    - {name: hand, source: aux_joint_pos, indices: [3]}\n" + action,
        "an auxiliary index beyond the declared joints must be rejected");
    rejected(head + "  state:\n    - {name: legs, source: joint_vel, indices: [0]}\n" + action,
        "an unknown state source must be rejected");
    rejected(head + state + "    - {name: legs, source: joint_pos, indices: [1]}\n" + action,
        "duplicate state groups must be rejected");
    rejected(head + state + action + "    auxiliary:\n      - {field: left, joints: [0, 1]}\n",
        "auxiliary fields must cover every auxiliary joint");
    rejected(head + state + action + "    auxiliary:\n      - {field: left, joints: [0, 1, 1]}\n",
        "auxiliary fields must cover every auxiliary joint once");
    rejected(head + "  request_gap: -0.1\n" + state + action, "a negative request gap must be rejected");
    rejected(head + "  pair_tolerance: 0\n" + state + action, "the pairing tolerance must be positive");
    rejected(std::string("robot_base:\n  num_dof: 5\n") + Runtime("no_aux") + state + action +
        "    auxiliary:\n      - {field: left, joints: [0]}\n",
        "auxiliary targets need declared auxiliary joints");
}

brain_link::RobotStateSample State(double time, const std::string &session = "run-1") {
    brain_link::RobotStateSample sample;
    sample.clock = "sim";
    sample.session = session;
    sample.time = time;
    sample.active = true;
    sample.instruction_sequence = 3;
    sample.instruction = "open the fridge";
    sample.joint_pos = {time, time + 1.0, time + 2.0, time + 3.0, time + 4.0};
    sample.joint_vel.assign(5, 0.0);
    sample.aux_joint_pos = {0.1, 0.2, 0.3};
    return sample;
}

void TestMapping() {
    const BridgeConfig config = Load(std::string(kRobot) + Runtime("mapping") + kMapping);
    std::map<std::string, std::vector<float>> state;
    auto sample = State(10.0);
    vla_runtime::BuildModelState(config, sample, state);
    Require(state.size() == 4 && state["legs"] == std::vector<float>({10.0F, 11.0F}) &&
        state["arms"] == std::vector<float>({14.0F, 12.0F}) &&
        state["hand"] == std::vector<float>({0.3F, 0.1F}), "state groups must pick the listed joints in order");
    Require(state["gravity"] == std::vector<float>({0.0F, 0.0F, -1.0F}), "an upright base sees gravity along -z");

    // Pitched forward by 90 degrees about +y: the base x axis points down, gravity is +x in the base.
    const double half = std::sqrt(0.5);
    sample.base_quat = {half, 0.0, half, 0.0};
    vla_runtime::BuildModelState(config, sample, state);
    Require(Near(state["gravity"][0], 1.0) && Near(state["gravity"][1], 0.0) && Near(state["gravity"][2], 0.0),
        "gravity must be expressed in the base frame");
    // Rolled by 90 degrees about +x: the base y axis points up, gravity is -y in the base.
    sample.base_quat = {2.0 * half, 2.0 * half, 0.0, 0.0};  // Not normalised.
    vla_runtime::BuildModelState(config, sample, state);
    Require(Near(state["gravity"][0], 0.0) && Near(state["gravity"][1], -1.0) && Near(state["gravity"][2], 0.0),
        "the base quaternion must be normalised before use");

    sample.aux_joint_pos = {0.1};
    try {
        vla_runtime::BuildModelState(config, sample, state);
        throw std::logic_error("a state without the mapped joints must be refused");
    } catch (const std::runtime_error &) {
    }

    ModelOutput output;
    output.steps = 2;
    output.fields["token"] = {1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F};
    output.fields["left"] = {10.0F, 11.0F, 12.0F, 13.0F};
    output.fields["right"] = {20.0F, 21.0F};
    const auto mapped = config.convert(output);
    const auto &chunk = mapped.Get<motion_reference::Latent>();
    Require(chunk.space == "space_a" && chunk.dim == 3 && chunk.RowCount() == 2 &&
        chunk.values == output.fields["token"] && Near(chunk.fps, 25.0), "the latent field becomes the chunk rows");
    Require(chunk.aux_dim == 3 && chunk.aux_target_pos == std::vector<float>({11.0F, 20.0F, 10.0F,
        13.0F, 21.0F, 12.0F}), "auxiliary fields must land on their joints");

    const auto refused = [&](const std::function<void(ModelOutput &)> &change, const std::string &message) {
        ModelOutput other = output;
        change(other);
        try {
            config.convert(other);
        } catch (const std::runtime_error &) {
            return;
        }
        throw std::runtime_error(message);
    };
    refused([](auto &other) { other.fields.erase("token"); }, "a missing latent field must be refused");
    refused([](auto &other) { other.fields["token"].pop_back(); }, "a latent without whole rows must be refused");
    refused([](auto &other) { other.fields["token"].resize(4); }, "wrong declared width must be refused");
    refused([](auto &other) { other.fields.erase("right"); }, "a missing auxiliary field must be refused");
    refused([](auto &other) { other.fields["left"].pop_back(); }, "an auxiliary field of another width must be refused");
    refused([](auto &other) { other.steps = 0; }, "an output without steps must be refused");
}

// Records what the bridge asks for and answers with a recognisable output.
class ScriptedModel final : public ActionModel {
public:
    struct Call {
        double frame_time = 0.0;
        std::string camera;
        std::string instruction;
        std::map<std::string, std::vector<float>> state;
        int width = 0;
        uint8_t first_pixel = 0;
        std::chrono::steady_clock::time_point at;
    };

    ModelOutput Predict(const ModelInput &input) override {
        Call call;
        call.frame_time = input.frame.time;
        call.camera = input.camera;
        call.instruction = input.instruction;
        call.state = input.state;
        call.width = input.frame.width;
        call.first_pixel = input.frame.rgb.front();
        call.at = std::chrono::steady_clock::now();
        calls.push_back(std::move(call));
        if (fail) throw std::runtime_error("scripted failure");
        ModelOutput output;
        output.steps = 4;
        output.fields["token"].assign(4 * 3, static_cast<float>(calls.size()));
        output.fields["left"].assign(4 * 2, 0.5F);
        output.fields["right"].assign(4, 0.25F);
        return output;
    }

    std::vector<Call> calls;
    bool fail = false;
};

void TestWarmup() {
    ScriptedModel model;
    const auto warmup = [&](const std::string &options) {
        const TempFile file(".yaml");
        std::ofstream(file.Path()) << kRobot << Runtime("warmup", options) << kMapping;
        const auto yaml = robot_base::YamlFile::Load(file.Path());
        return vla_runtime::WarmupInferenceModel(yaml, BridgeConfig::FromYaml(yaml), model);
    };
    Require(!warmup("") && model.calls.empty(), "warmup must be opt-in");
    Require(warmup("  model:\n    warmup: {width: 32, height: 24, instruction: stand still}\n"),
        "configured warmup must run");
    Require(model.calls.size() == 1, "warmup must run exactly once");
    const auto &call = model.calls.front();
    Require(call.camera == "ego_view" && call.width == 32 && call.first_pixel == 0 &&
        call.instruction == "stand still" && call.state.at("hand") == std::vector<float>(2) &&
        call.state.at("gravity") == std::vector<float>({0, 0, -1}), "warmup must use neutral input");
    for (const auto &options : {"{width: 0, height: 24, instruction: test}",
            "{width: 65536, height: 65536, instruction: test}", "{width: 32, height: 24}"}) {
        bool rejected = false;
        try {
            warmup(std::string("  model:\n    warmup: ") + options + "\n");
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        Require(rejected && model.calls.size() == 1, "invalid warmup must fail before prediction");
    }
}

struct Rig {
    explicit Rig(const std::string &tag, const std::string &timing = "")
        : camera(Endpoint(tag + "_camera")), states(Endpoint(tag + "_state")),
            actions(Endpoint(tag + "_action"), brain_link::ActionChunkMaxBytes(), false) {
        auto scripted = std::make_unique<ScriptedModel>();
        model = scripted.get();
        bridge = std::make_unique<Bridge>(vla_runtime::MakeSource(
            Load(std::string(kRobot) + Runtime(tag, timing) + kMapping), std::move(scripted)));
    }

    void SendState(const brain_link::RobotStateSample &sample) {
        std::vector<unsigned char> packet;
        brain_link::Encode(sample, packet);
        states.Send(packet.data(), packet.size());
    }

    void SendFrame(double time, const std::string &clock = "sim") {
        perception::CameraFrame frame;
        frame.name = "head";
        frame.clock = clock;
        frame.session = camera_session;
        frame.time = time;
        frame.sequence = ++frame_sequence;
        frame.width = 4;
        frame.height = 2;
        frame.rgb.assign(4 * 2 * 3, static_cast<uint8_t>(frame_sequence));
        std::vector<unsigned char> packet;
        perception::EncodeCameraFrame(frame, packet);
        camera.Send(packet.data(), packet.size());
    }

    std::optional<brain_link::ActionChunk> Chunk(int wait_ms = 0) {
        std::vector<unsigned char> message;
        if (!actions.Receive(message, wait_ms)) return std::nullopt;
        return brain_link::DecodeActionChunk(message.data(), message.size());
    }

    // Lets the bridge run for a while without new input.
    void Spin(int rounds = 10) {
        for (int index = 0; index < rounds; ++index) bridge->Spin(5);
    }

    // Waits out the request gap, lets the bridge use what is still in flight and returns
    // the number of requests so far. Afterwards only new input can trigger a request.
    std::size_t Settle() {
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        Spin();
        while (Chunk(20)) {
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        return model->calls.size();
    }

    // Publishes a state and a frame per round until the bridge answers; time advances 20 ms a round.
    brain_link::ActionChunk Exchange(const std::string &session = "run-1") {
        for (int round = 0; round < 500; ++round) {
            time += 0.02;
            SendState(State(time, session));
            SendFrame(time);
            bridge->Spin(5);
            if (auto chunk = Chunk(5)) return *chunk;
        }
        throw std::runtime_error("the bridge never published an action chunk");
    }

    brain_link::Publisher camera;
    brain_link::Publisher states;
    brain_link::Subscriber actions;
    ScriptedModel *model = nullptr;
    std::unique_ptr<Bridge> bridge;
    double time = 100.0;
    std::string camera_session = "camera-1";  // Changes when the camera's time axis restarts.
    uint64_t frame_sequence = 0;
};

void TestExchange() {
    Rig rig("exchange", "  request_gap: 0.1\n  pair_tolerance: 0.03\n  state_timeout: 0.3\n");
    const auto first = rig.Exchange();
    const auto &call = rig.model->calls.back();
    Require(first.clock == "sim" && first.session == "run-1" && first.instruction_sequence == 3 &&
        Near(first.observation_time, call.frame_time), "a chunk is stamped with the frame time and the planner's run");
    const auto &body = first.reference.Get<motion_reference::Latent>();
    Require(body.space == "space_a" && body.dim == 3 && body.RowCount() == 4 && body.aux_dim == 3 &&
        Near(body.fps, 25.0) && first.inference_ms >= 0.0, "a chunk carries the mapped model output");
    Require(call.camera == "ego_view" && call.instruction == "open the fridge" && call.width == 4,
        "the model receives the frame under its input name and the instruction");
    Require(Near(call.state.at("legs")[0], call.frame_time, 0.031) && call.state.at("gravity")[2] == -1.0F,
        "the model receives the state closest to the frame");
    Require(rig.bridge->Stats().chunks == rig.model->calls.size() &&
        rig.bridge->Stats().failures == 0, "statistics follow the exchange");

    // The next request starts no sooner than request_gap after the previous answer.
    const auto second = rig.Exchange();
    const auto &calls = rig.model->calls;
    const double gap_s = std::chrono::duration<double>(calls.back().at - calls[calls.size() - 2].at).count();
    Require(gap_s >= 0.1 && second.sequence == first.sequence + 1 && second.observation_time > first.observation_time,
        "requests must be spaced by the configured gap: " + std::to_string(gap_s));
    Require(calls.back().first_pixel != calls[calls.size() - 2].first_pixel, "every request uses a new frame");

    // The same frame is not used twice.
    std::size_t count = rig.Settle();
    rig.time = rig.model->calls.back().frame_time;
    rig.SendState(State(rig.time + 0.02));
    rig.Spin();
    Require(rig.model->calls.size() == count && !rig.Chunk(), "without a new frame there is nothing to infer");

    // A frame on another clock, or without a state near its time, is not used.
    rig.time += 0.04;
    rig.SendState(State(rig.time));
    rig.SendFrame(rig.time, "robot");
    rig.Spin();
    Require(rig.model->calls.size() == count, "a frame on another clock must not be paired");
    rig.time += 0.02;
    rig.SendState(State(rig.time));
    rig.camera_session = "camera-2";
    rig.SendFrame(rig.time - 50.0);
    rig.Spin();
    Require(rig.model->calls.size() == count && !rig.Chunk() && rig.bridge->Stats().chunks == count,
        "a frame without a state near its time must be dropped");

    // A frame ahead of the state stream waits for the states to catch up.
    rig.SendFrame(rig.time + 0.2);
    rig.Spin();
    Require(rig.model->calls.size() == count, "a frame ahead of the states must wait");
    rig.time += 0.2;
    rig.SendState(State(rig.time));
    rig.Spin();
    Require(rig.model->calls.size() == count + 1 && Near(rig.model->calls.back().frame_time, rig.time) &&
        rig.Chunk(20), "the waiting frame is used once its state arrived");

    // A planner that is not waiting for chunks gets none.
    count = rig.Settle();
    auto inactive = State(rig.time + 0.02);
    inactive.active = false;
    rig.SendState(inactive);
    rig.SendFrame(rig.time + 0.02);
    rig.Spin();
    Require(rig.model->calls.size() == count, "an inactive planner must not trigger inference");

    // An image buffered just before the next command is inside the pairing
    // tolerance but must not serve as the new command's first observation.
    rig.time += 0.06;
    auto changed = State(rig.time);
    ++changed.instruction_sequence;
    changed.instruction = "close the fridge";
    rig.SendState(changed);
    rig.Spin();
    rig.SendFrame(rig.time - 0.01);
    rig.Spin();
    Require(rig.model->calls.size() == count, "ignore queued images from the old instruction");
    rig.SendFrame(rig.time);
    rig.Spin();
    const auto updated = rig.Chunk(20);
    Require(updated && updated->instruction_sequence == changed.instruction_sequence &&
        rig.model->calls.back().instruction == changed.instruction, "use the next fresh frame after a change");
    count = rig.Settle();

    // A failing model is reported and the loop keeps going.
    rig.model->fail = true;
    rig.time += 0.04;
    rig.SendState(State(rig.time));
    rig.SendFrame(rig.time);
    rig.Spin();
    Require(rig.model->calls.size() == count + 1 && rig.bridge->Stats().failures == 1 && !rig.Chunk(),
        "a failed inference publishes nothing");
    rig.model->fail = false;
    static_cast<void>(rig.Exchange());

    // A new run of the planner on a restarted time axis: earlier states and frames are forgotten.
    static_cast<void>(rig.Settle());
    rig.time = 5.0;
    rig.camera_session = "camera-3";
    const auto restarted = rig.Exchange("run-2");
    Require(restarted.session == "run-2" && restarted.observation_time < 10.0,
        "a new planner run must be served on its own time axis");

    // States that stop arriving stop the inference.
    count = rig.Settle();
    std::this_thread::sleep_for(std::chrono::milliseconds(350));
    rig.SendFrame(rig.time + 0.02);
    rig.Spin();
    Require(rig.model->calls.size() == count, "without fresh robot states there is nothing to infer");
}

void TestModelFiles() {
    if (!vla_runtime::HasInferenceLibrary()) return;

    const TempFile yaml(".yaml"), model("_model.gguf"), projector("_mmproj.gguf");
    std::ofstream(model.Path()) << "model";
    std::ofstream(projector.Path()) << "projector";
    const std::filesystem::path path(model.Path());
    const auto relative = path.filename().string();
    // A deliberately unknown backend stops at the factory on both PC and K3, without loading weights.
    const auto load = [&](const std::string &assets, const std::string &auxiliary) {
        std::ofstream(yaml.Path()) << "robot_base: {robot_dir: '" << path.parent_path().string() << "'}\n"
            << "vla_runtime:\n  model:\n    backend: test_unknown\n    assets: '" << assets << "'\n"
            << "    auxiliary: '" << auxiliary << "'\n";
        vla_runtime::LoadInferenceModel(robot_base::YamlFile::Load(yaml.Path()));
    };
    const auto rejected = [&](const std::string &assets, const std::string &auxiliary, const std::string &key) {
        try {
            load(assets, auxiliary);
        } catch (const std::runtime_error &error) {
            Require(std::string(error.what()).find("vla_runtime.model." + key) != std::string::npos, error.what());
            return;
        }
        throw std::runtime_error("invalid model files reached the policy factory");
    };
    rejected(".", projector.Path(), "assets");
    rejected(relative, "", "auxiliary");
    rejected(relative, projector.Path() + ".missing", "auxiliary");
    rejected(relative, ".", "auxiliary");
    rejected(relative, model.Path(), "assets");
    try {
        load(relative, projector.Path());
    } catch (const std::invalid_argument &error) {
        Require(std::string(error.what()).find("test_unknown") != std::string::npos, error.what());
        return;
    }
    throw std::runtime_error("expected the policy factory to reject the unknown backend");
}

void TestReplay() {
    const TempFile file(".npz");
    const std::vector<float> token = {1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3};  // [3 chunks, 2 steps, 2 channels]
    const std::vector<float> hands = {4, 4, 5, 5, 6, 6};                    // [3, 2, 1]
    cnpy::npz_save(file.Path(), "token", token.data(), {3, 2, 2}, "w");
    cnpy::npz_save(file.Path(), "hands", hands.data(), {3, 2, 1}, "a");
    const auto model = vla_runtime::LoadReplayModel(file.Path(), 30.0);
    const perception::CameraFrame frame;
    const std::string text;
    const std::map<std::string, std::vector<float>> state;
    const ModelInput input{frame, text, state, text};
    for (int index = 1; index <= 3; ++index) {
        Require(!model->Finished(), "the replay still has chunks");
        const auto started = std::chrono::steady_clock::now();
        const ModelOutput output = model->Predict(input);
        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        Require(output.steps == 2 && output.fields.at("token") == std::vector<float>(4, static_cast<float>(index)) &&
            output.fields.at("hands") == std::vector<float>(2, static_cast<float>(index + 3)),
            "the replay returns the recorded chunks in order");
        Require(elapsed_ms >= 30.0, "the replay takes the configured latency");
    }
    Require(model->Finished(), "the replay ends after the last chunk");
    try {
        static_cast<void>(model->Predict(input));
        throw std::logic_error("a finished replay must refuse further requests");
    } catch (const std::runtime_error &) {
    }

    const auto rejected = [](const std::function<void(const std::string &)> &write, const std::string &message) {
        const TempFile bad(".npz");
        write(bad.Path());
        try {
            static_cast<void>(vla_runtime::LoadReplayModel(bad.Path(), 0.0));
        } catch (const std::runtime_error &) {
            return;
        }
        throw std::runtime_error(message);
    };
    rejected([](const std::string &) {}, "a missing replay file must be rejected");
    rejected([&](const std::string &path) { cnpy::npz_save(path, "token", token.data(), {6, 2}, "w"); },
        "a replay array without three dimensions must be rejected");
    rejected([&](const std::string &path) {
        cnpy::npz_save(path, "token", token.data(), {3, 2, 2}, "w");
        cnpy::npz_save(path, "hands", hands.data(), {2, 3, 1}, "a");
    }, "replay arrays of different chunk counts must be rejected");
    rejected([&](const std::string &path) {
        const std::vector<double> wide(12, 1.0);
        cnpy::npz_save(path, "token", wide.data(), {3, 2, 2}, "w");
    }, "a replay array that is not float32 must be rejected");
    try {
        static_cast<void>(vla_runtime::LoadReplayModel(file.Path(), -1.0));
        throw std::logic_error("a negative replay latency must be rejected");
    } catch (const std::runtime_error &) {
    }
}

}  // namespace

int main() {
    try {
        TestConfiguration();
        TestMapping();
        TestWarmup();
        TestExchange();
        TestModelFiles();
        TestReplay();
    } catch (const std::exception &error) {
        std::cerr << "test_vla_bridge: FAIL - " << error.what() << "\n";
        return 1;
    }
    std::cout << "test_vla_bridge: PASS\n";
    return 0;
}
