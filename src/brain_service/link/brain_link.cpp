/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_link.cpp
 * @brief 机器人状态和动作段消息的编解码
 */

#include "brain_link.h"

#include <cmath>
#include <map>
#include <mutex>
#include <stdexcept>

#include "channel.h"
#include "message_framing.h"

namespace brain_link {
namespace {

constexpr int kVersion = 1;
constexpr const char *kStateKind = "robot_state";
constexpr const char *kActionKind = "action_chunk";

void CheckState(const RobotStateSample &sample) {
    if (sample.session.empty() || !framing::ValidClock(sample.clock) || !framing::ValidTime(sample.time) ||
        sample.joint_pos.empty() || sample.joint_pos.size() > static_cast<std::size_t>(kMaxJoints) ||
        sample.joint_vel.size() != sample.joint_pos.size() ||
        sample.aux_joint_pos.size() > static_cast<std::size_t>(kMaxAuxiliaryJoints) ||
        sample.instruction.size() > kMaxInstructionBytes ||
        !framing::AllFinite(sample.joint_pos) || !framing::AllFinite(sample.joint_vel) ||
        !framing::AllFinite(sample.aux_joint_pos) || !framing::AllFinite(sample.base_quat) ||
        !framing::AllFinite(sample.gyro)) {
        throw std::runtime_error("invalid robot state sample");
    }
}

constexpr std::size_t kMaxPayload = 8 * 1024 * 1024;

void CheckAction(const ActionChunk &chunk) {
    if (chunk.session.empty() || !framing::ValidClock(chunk.clock) ||
        !framing::ValidTime(chunk.observation_time) || !framing::ValidTime(chunk.inference_ms))
        throw std::runtime_error("invalid action envelope");
    if (!chunk.rejection.empty()) {
        if (!chunk.reference.Empty() || chunk.rejection.size() > 1024)
            throw std::runtime_error("invalid brain rejection");
        return;
    }
    const auto error = chunk.reference.Validate();
    if (!error.empty()) throw std::runtime_error(error);
}

struct Channels {
    std::mutex mutex;
    std::map<std::string, Transport> entries;
};

Channels &Transports() {
    static Channels channels;
    return channels;
}

}  // namespace

void RegisterTransport(const std::string &name, Transport transport) {
    auto &channels = Transports();
    std::lock_guard<std::mutex> lock(channels.mutex);
    if (name.empty() || !transport.publish || !transport.subscribe ||
        !channels.entries.emplace(name, transport).second)
        throw std::invalid_argument("duplicate or incomplete transport: " + name);
}

const Transport &GetTransport(const std::string &name) {
    auto &channels = Transports();
    std::lock_guard<std::mutex> lock(channels.mutex);
    const auto it = channels.entries.find(name);
    if (it == channels.entries.end()) throw std::invalid_argument("unknown brain transport: " + name);
    return it->second;
}

std::size_t RobotStateMaxBytes() {
    return 4 + framing::kMaxHeaderBytes +
        sizeof(double) * (2 * kMaxJoints + kMaxAuxiliaryJoints + 4 + 3);
}

std::size_t ActionChunkMaxBytes() {
    return 4 + framing::kMaxHeaderBytes + kMaxPayload;
}

void Encode(const RobotStateSample &sample, std::vector<unsigned char> &packet) {
    CheckState(sample);
    nlohmann::json header{
        {"version", kVersion},
        {"kind", kStateKind},
        {"clock", sample.clock},
        {"session", sample.session},
        {"sequence", sample.sequence},
        {"time", sample.time},
        {"active", sample.active},
        {"instruction_sequence", sample.instruction_sequence},
        {"instruction", sample.instruction},
        {"num_dof", sample.joint_pos.size()},
        {"num_aux", sample.aux_joint_pos.size()},
    };
    if (!sample.reference_type.empty()) header["reference_type"] = sample.reference_type;
    if (!sample.reference_parameters.empty()) header["reference_parameters"] = sample.reference_parameters;
    const std::size_t count = 2 * sample.joint_pos.size() + sample.aux_joint_pos.size() + 4 + 3;
    unsigned char *cursor = framing::Begin(header, count * sizeof(double), packet);
    cursor = framing::Put(cursor, sample.joint_pos.data(), sample.joint_pos.size());
    cursor = framing::Put(cursor, sample.joint_vel.data(), sample.joint_vel.size());
    cursor = framing::Put(cursor, sample.aux_joint_pos.data(), sample.aux_joint_pos.size());
    cursor = framing::Put(cursor, sample.base_quat.data(), sample.base_quat.size());
    framing::Put(cursor, sample.gyro.data(), sample.gyro.size());
}

RobotStateSample DecodeRobotState(const void *data, std::size_t size) {
    const framing::Parsed parsed = framing::Parse(data, size, kStateKind, kVersion);
    const auto &header = parsed.header;
    RobotStateSample sample;
    sample.clock = header.at("clock").get<std::string>();
    sample.session = header.at("session").get<std::string>();
    sample.sequence = header.at("sequence").get<uint64_t>();
    sample.time = header.at("time").get<double>();
    sample.active = header.at("active").get<bool>();
    sample.instruction_sequence = header.at("instruction_sequence").get<uint64_t>();
    sample.instruction = header.at("instruction").get<std::string>();
    sample.reference_type = header.value("reference_type", std::string{});
    sample.reference_parameters = header.value("reference_parameters", motion_reference::Parameters{});
    const int num_dof = header.at("num_dof").get<int>();
    const int num_aux = header.at("num_aux").get<int>();
    if (num_dof <= 0 || num_dof > kMaxJoints || num_aux < 0 || num_aux > kMaxAuxiliaryJoints) {
        throw std::runtime_error("robot state joint counts are out of range");
    }
    const std::size_t count = 2 * static_cast<std::size_t>(num_dof) + num_aux + 4 + 3;
    if (parsed.payload_bytes != count * sizeof(double)) {
        throw std::runtime_error("robot state size does not match its header");
    }
    sample.joint_pos.resize(num_dof);
    sample.joint_vel.resize(num_dof);
    sample.aux_joint_pos.resize(num_aux);
    const unsigned char *cursor = parsed.payload;
    cursor = framing::Get(cursor, sample.joint_pos.data(), sample.joint_pos.size());
    cursor = framing::Get(cursor, sample.joint_vel.data(), sample.joint_vel.size());
    cursor = framing::Get(cursor, sample.aux_joint_pos.data(), sample.aux_joint_pos.size());
    cursor = framing::Get(cursor, sample.base_quat.data(), sample.base_quat.size());
    framing::Get(cursor, sample.gyro.data(), sample.gyro.size());
    CheckState(sample);
    return sample;
}

void Encode(const ActionChunk &chunk, std::vector<unsigned char> &packet) {
    CheckAction(chunk);
    nlohmann::json header{
        {"version", kVersion},
        {"kind", kActionKind},
        {"clock", chunk.clock},
        {"session", chunk.session},
        {"sequence", chunk.sequence},
        {"instruction_sequence", chunk.instruction_sequence},
        {"observation_time", chunk.observation_time},
        {"inference_ms", chunk.inference_ms},
    };
    if (!chunk.rejection.empty()) {
        header["rejection"] = chunk.rejection;
        framing::Begin(header, 0, packet);
        return;
    }
    nlohmann::json metadata = nlohmann::json::object();
    motion_reference::Bytes payload;
    chunk.reference.Encode(metadata, payload);
    if (payload.size() > kMaxPayload) throw std::runtime_error("reference payload exceeds limit");
    const auto &type = *chunk.reference.Type();
    if (&type == &motion_reference::LegacySchema()) {
        header.update(metadata);  // Existing v1 peers read their fields at the top level.
    } else {
        header["reference_type"] = type.id;
        header["metadata"] = std::move(metadata);
    }
    auto *dest = framing::Begin(header, payload.size(), packet);
    framing::Put(dest, payload.data(), payload.size());
}

ActionChunk DecodeActionChunk(const void *data, std::size_t size) {
    const framing::Parsed parsed = framing::Parse(data, size, kActionKind, kVersion);
    const auto &header = parsed.header;
    ActionChunk chunk;
    chunk.clock = header.at("clock").get<std::string>();
    chunk.session = header.at("session").get<std::string>();
    chunk.sequence = header.at("sequence").get<uint64_t>();
    chunk.instruction_sequence = header.at("instruction_sequence").get<uint64_t>();
    chunk.observation_time = header.at("observation_time").get<double>();
    chunk.inference_ms = header.at("inference_ms").get<double>();
    if (parsed.payload_bytes > kMaxPayload) throw std::runtime_error("reference payload exceeds limit");
    if (header.contains("rejection")) {
        chunk.rejection = header.at("rejection").get<std::string>();
        if (chunk.rejection.empty() || parsed.payload_bytes || header.contains("reference_type"))
            throw std::runtime_error("invalid brain rejection");
        CheckAction(chunk);
        return chunk;
    }
    const bool legacy = !header.contains("reference_type");
    const auto &type = legacy ? motion_reference::LegacySchema()
        : motion_reference::Lookup(header.at("reference_type").get<std::string>());
    chunk.reference = type.decode(legacy ? header : header.at("metadata"), parsed.payload, parsed.payload_bytes);
    CheckAction(chunk);
    return chunk;
}

}  // namespace brain_link
