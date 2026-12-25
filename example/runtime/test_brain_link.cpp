/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_brain_link.cpp
 * @brief 相机帧、机器人状态、动作段的编解码与单向通道测试
 */

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "brain_link.h"
#include "message_framing.h"
#include "motion_planner/reference/latent.h"
#include "rgb/camera_stream.h"
#include "zmq_channel.h"

namespace {

void Require(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << std::endl;
        std::exit(1);
    }
}

bool Throws(const std::function<void()> &operation) {
    try {
        operation();
    } catch (const std::exception &) {
        return true;
    }
    return false;
}

perception::CameraFrame MakeFrame() {
    perception::CameraFrame frame;
    frame.name = "ego_view";
    frame.clock = "sim";
    frame.session = "s-0";
    frame.time = 1.25;
    frame.sequence = 7;
    frame.width = 4;
    frame.height = 2;
    frame.rgb.resize(4 * 2 * 3);
    for (std::size_t i = 0; i < frame.rgb.size(); ++i) frame.rgb[i] = static_cast<uint8_t>(i * 5);
    return frame;
}

void CameraFrameTest() {
    const perception::CameraFrame frame = MakeFrame();
    std::vector<unsigned char> packet;
    perception::EncodeCameraFrame(frame, packet);
    const perception::CameraFrame decoded = perception::DecodeCameraFrame(packet.data(), packet.size());
    Require(decoded.name == frame.name && decoded.clock == frame.clock && decoded.session == frame.session &&
        decoded.time == frame.time && decoded.sequence == frame.sequence && decoded.width == frame.width &&
        decoded.height == frame.height && decoded.rgb == frame.rgb, "camera frame round trip");

    Require(Throws([&] { perception::DecodeCameraFrame(packet.data(), packet.size() - 1); }),
        "truncated camera frame must be rejected");
    Require(Throws([&] { perception::DecodeCameraFrame(packet.data(), 3); }),
        "short camera packet must be rejected");
    const auto rejected = [&](const std::function<void(perception::CameraFrame &)> &edit) {
        perception::CameraFrame bad = frame;
        edit(bad);
        std::vector<unsigned char> out;
        return Throws([&] { perception::EncodeCameraFrame(bad, out); });
    };
    Require(rejected([](auto &f) { f.name.clear(); }), "camera frame without a name");
    Require(rejected([](auto &f) { f.clock = "wall"; }), "camera frame with an unknown clock");
    Require(rejected([](auto &f) { f.session.clear(); }), "camera frame without a session");
    Require(rejected([](auto &f) { f.time = std::numeric_limits<double>::quiet_NaN(); }),
        "camera frame with a non-finite time");
    Require(rejected([](auto &f) { f.rgb.pop_back(); }), "camera frame with a wrong pixel count");
    Require(rejected([](auto &f) { f.width = 0; }), "camera frame without a width");

    // A robot state packet is not a camera frame.
    brain_link::RobotStateSample state;
    state.clock = "sim";
    state.session = "s";
    state.joint_pos = {0.0};
    state.joint_vel = {0.0};
    std::vector<unsigned char> other;
    brain_link::Encode(state, other);
    Require(Throws([&] { perception::DecodeCameraFrame(other.data(), other.size()); }),
        "a packet of another kind must be rejected");
}

brain_link::RobotStateSample MakeState() {
    brain_link::RobotStateSample sample;
    sample.clock = "sim";
    sample.session = "control-1";
    sample.sequence = 42;
    sample.time = 3.5;
    sample.active = true;
    sample.instruction_sequence = 2;
    sample.instruction = "open the door";
    sample.joint_pos = {0.1, -0.2, 0.3};
    sample.joint_vel = {1.0, 2.0, -3.0};
    sample.aux_joint_pos = {0.5, -0.5};
    sample.base_quat = {0.5, 0.5, 0.5, 0.5};
    sample.gyro = {0.01, 0.02, 0.03};
    return sample;
}

void RobotStateTest() {
    const brain_link::RobotStateSample sample = MakeState();
    std::vector<unsigned char> packet;
    brain_link::Encode(sample, packet);
    Require(packet.size() <= brain_link::RobotStateMaxBytes(), "robot state exceeds its declared maximum");
    const auto decoded = brain_link::DecodeRobotState(packet.data(), packet.size());
    Require(decoded.clock == sample.clock && decoded.session == sample.session &&
        decoded.sequence == sample.sequence && decoded.time == sample.time && decoded.active &&
        decoded.instruction_sequence == sample.instruction_sequence &&
        decoded.instruction == sample.instruction && decoded.joint_pos == sample.joint_pos &&
        decoded.joint_vel == sample.joint_vel && decoded.aux_joint_pos == sample.aux_joint_pos &&
        decoded.base_quat == sample.base_quat && decoded.gyro == sample.gyro, "robot state round trip");

    Require(decoded.reference_type.empty() && decoded.reference_parameters.empty(), "legacy state has no constraints");
    auto constrained = sample;
    constrained.reference_type = "latent/v1";
    constrained.reference_parameters = {{"space", "space_a"}, {"dim", "4"}};
    brain_link::Encode(constrained, packet);
    const auto peer = brain_link::DecodeRobotState(packet.data(), packet.size());
    Require(peer.reference_type == constrained.reference_type &&
        peer.reference_parameters == constrained.reference_parameters, "tracker constraints round trip");

    brain_link::RobotStateSample plain = sample;
    plain.aux_joint_pos.clear();
    plain.instruction.clear();
    plain.active = false;
    brain_link::Encode(plain, packet);
    const auto decoded_plain = brain_link::DecodeRobotState(packet.data(), packet.size());
    Require(decoded_plain.aux_joint_pos.empty() && decoded_plain.instruction.empty() && !decoded_plain.active,
        "robot state without auxiliary joints");

    const auto rejected = [&](const std::function<void(brain_link::RobotStateSample &)> &edit) {
        brain_link::RobotStateSample bad = sample;
        edit(bad);
        std::vector<unsigned char> out;
        return Throws([&] { brain_link::Encode(bad, out); });
    };
    Require(rejected([](auto &s) { s.joint_vel.pop_back(); }), "joint velocity size mismatch");
    Require(rejected([](auto &s) { s.joint_pos.clear(); s.joint_vel.clear(); }), "state without joints");
    Require(rejected([](auto &s) { s.joint_pos[0] = std::numeric_limits<double>::infinity(); }),
        "non-finite joint position");
    Require(rejected([](auto &s) { s.aux_joint_pos.assign(brain_link::kMaxAuxiliaryJoints + 1, 0.0); }),
        "too many auxiliary joints");
    Require(rejected([](auto &s) { s.instruction.assign(brain_link::kMaxInstructionBytes + 1, 'x'); }),
        "instruction too long");
    Require(rejected([](auto &s) { s.clock = "utc"; }), "unknown clock");
    brain_link::Encode(sample, packet);
    Require(Throws([&] { brain_link::DecodeRobotState(packet.data(), packet.size() - 8); }),
        "truncated robot state must be rejected");
}

brain_link::ActionChunk MakeChunk(int rows, int latent_dim, int aux_dim) {
    brain_link::ActionChunk chunk;
    chunk.clock = "sim";
    chunk.session = "control-1";
    chunk.sequence = 9;
    chunk.instruction_sequence = 2;
    chunk.observation_time = 3.4;
    chunk.inference_ms = 401.5;
    motion_reference::Latent data;
    data.fps = 50.0;
    data.space = "space_a";
    data.dim = latent_dim;
    data.aux_dim = aux_dim;
    data.values.resize(static_cast<std::size_t>(rows) * latent_dim);
    data.aux_target_pos.resize(static_cast<std::size_t>(rows) * aux_dim);
    for (std::size_t i = 0; i < data.values.size(); ++i) data.values[i] = 0.01F * static_cast<float>(i);
    for (std::size_t i = 0; i < data.aux_target_pos.size(); ++i) {
        data.aux_target_pos[i] = -0.02F * static_cast<float>(i);
    }
    chunk.reference = motion_reference::Reference::Make(std::move(data));
    return chunk;
}

void ActionChunkTest() {
    const brain_link::ActionChunk chunk = MakeChunk(5, 4, 2);
    std::vector<unsigned char> packet;
    brain_link::Encode(chunk, packet);
    const auto decoded = brain_link::DecodeActionChunk(packet.data(), packet.size());
    const auto &result = decoded.reference.Get<motion_reference::Latent>();
    const auto &data = chunk.reference.Get<motion_reference::Latent>();
    // Freeze the pre-registry v1 layout independently of the new encoder and decoder.
    std::vector<unsigned char> legacy;
    const nlohmann::json header = {
        {"version", 1}, {"kind", "action_chunk"}, {"clock", "sim"}, {"session", "control-1"},
        {"sequence", 9}, {"instruction_sequence", 2}, {"observation_time", 3.4}, {"inference_ms", 401.5},
        {"fps", 50.0}, {"rows", 5}, {"latent_dim", 4}, {"latent_space", "space_a"}, {"aux_dim", 2}};
    auto *cursor = brain_link::framing::Begin(header, 30 * sizeof(float), legacy);
    cursor = brain_link::framing::Put(cursor, data.values.data(), data.values.size());
    brain_link::framing::Put(cursor, data.aux_target_pos.data(), data.aux_target_pos.size());
    Require(legacy == packet, "v1 action chunk bytes changed");
    Require(decoded.clock == chunk.clock && decoded.session == chunk.session &&
        decoded.sequence == chunk.sequence && decoded.instruction_sequence == chunk.instruction_sequence &&
        decoded.observation_time == chunk.observation_time && decoded.inference_ms == chunk.inference_ms &&
        result.fps == data.fps && result.space == data.space &&
        result.dim == 4 && result.aux_dim == 2 && result.RowCount() == 5 &&
        result.values == data.values && result.aux_target_pos == data.aux_target_pos,
        "action chunk round trip");

    auto rejection = chunk;
    rejection.rejection = "incompatible reference";
    Require(Throws([&] { brain_link::Encode(rejection, packet); }), "an error cannot carry a reference");
    rejection.reference = {};
    brain_link::Encode(rejection, packet);
    const auto error = brain_link::DecodeActionChunk(packet.data(), packet.size());
    Require(error.reference.Empty() && error.rejection == rejection.rejection &&
        error.instruction_sequence == chunk.instruction_sequence && error.session == chunk.session,
        "session-scoped rejection round trip");
    packet.push_back(1);
    Require(Throws([&] { brain_link::DecodeActionChunk(packet.data(), packet.size()); }),
        "an error must reject extra payload");

    const brain_link::ActionChunk body_only = MakeChunk(3, 8, 0);
    brain_link::Encode(body_only, packet);
    const auto body = brain_link::DecodeActionChunk(packet.data(), packet.size());
    const auto &decoded_body = body.reference.Get<motion_reference::Latent>();
    Require(decoded_body.aux_dim == 0 && decoded_body.aux_target_pos.empty() && decoded_body.RowCount() == 3,
        "action chunk without auxiliary targets");

    const brain_link::ActionChunk largest =
        MakeChunk(motion_reference::Latent::kMaxRows, motion_reference::Latent::kMaxDim, brain_link::kMaxAuxiliaryJoints);
    brain_link::Encode(largest, packet);
    Require(packet.size() <= brain_link::ActionChunkMaxBytes(), "action chunk exceeds its declared maximum");

    const auto rejected = [&](const std::function<void(motion_reference::Latent &)> &edit) {
        brain_link::ActionChunk bad = chunk;
        edit(bad.reference.Get<motion_reference::Latent>());
        std::vector<unsigned char> out;
        return Throws([&] { brain_link::Encode(bad, out); });
    };
    Require(rejected([](auto &c) { c.values.pop_back(); }), "latent size not a multiple of its dimension");
    Require(rejected([](auto &c) { c.aux_target_pos.pop_back(); }), "auxiliary rows differ from latent rows");
    Require(rejected([](auto &c) { c.values[3] = std::numeric_limits<float>::quiet_NaN(); }),
        "non-finite latent value");
    Require(rejected([](auto &c) { c.space.clear(); }), "missing latent space");
    Require(rejected([](auto &c) { c.fps = 0.0; }), "zero row rate");
    Require(rejected([](auto &c) { c.values.clear(); c.aux_target_pos.clear(); }), "chunk without rows");
    const auto oversized = MakeChunk(motion_reference::Latent::kMaxRows + 1, 1, 0);
    Require(Throws([&] { brain_link::Encode(oversized, packet); }), "oversize chunk on the wire");
    auto invalid = chunk;
    invalid.observation_time = -1.0;
    Require(Throws([&] { brain_link::Encode(invalid, packet); }), "negative observation time");
    brain_link::Encode(chunk, packet);
    Require(Throws([&] { brain_link::DecodeActionChunk(packet.data(), packet.size() - 4); }),
        "truncated action chunk must be rejected");
}

void ChannelTest() {
    const std::string endpoint = "ipc:///tmp/humanoid_brain_link_test_" + std::to_string(::getpid());
    brain_link::Publisher publisher(endpoint);
    Require(!publisher.Subscribed(), "publisher reports a subscriber before any connected");
    std::vector<unsigned char> message;
    {
        brain_link::Subscriber subscriber(endpoint, 1024, true);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!publisher.Subscribed() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        Require(publisher.Subscribed(), "publisher did not see the subscriber");
        Require(!subscriber.Receive(message, 20), "subscriber received a message nobody sent");
        // With latest_only the subscriber keeps the newest unread message.
        for (unsigned char value = 1; value <= 5; ++value) {
            Require(publisher.Send(&value, 1), "publisher dropped a message below its queue length");
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        Require(subscriber.Receive(message, 1000) && message.size() == 1 && message[0] == 5,
            "latest_only subscriber did not return the newest message");
        Require(!subscriber.Receive(message, 20), "latest_only subscriber kept an older message");
        // Messages above the size limit never reach the subscriber.
        const std::vector<unsigned char> large(4096, 1);
        publisher.Send(large.data(), large.size());
        Require(!subscriber.Receive(message, 100), "oversized message was delivered");
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (publisher.Subscribed() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    Require(!publisher.Subscribed(), "publisher still reports the closed subscriber");

    brain_link::Subscriber queue(endpoint, 1024, false);
    while (!publisher.Subscribed()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    for (unsigned char value = 1; value <= 3; ++value) {
        publisher.Send(&value, 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    for (unsigned char value = 1; value <= 3; ++value) {
        Require(queue.Receive(message, 1000) && message.size() == 1 && message[0] == value,
            "queued subscriber did not keep the arrival order");
    }
    Require(Throws([] { brain_link::Publisher bad("not-an-endpoint"); }), "invalid endpoint must be rejected");
}

}  // namespace

int main() {
    CameraFrameTest();
    RobotStateTest();
    ActionChunkTest();
    ChannelTest();
    std::cout << "brain link: PASS" << std::endl;
    return 0;
}
