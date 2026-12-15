/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_link.cpp
 * @brief 机器人状态和动作段消息的编解码
 */

#include "brain_link.h"

#include <cmath>
#include <stdexcept>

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

void CheckAction(const ActionChunk &chunk) {
    const int rows = chunk.Rows();
    if (chunk.session.empty() || !framing::ValidClock(chunk.clock) ||
        !framing::ValidTime(chunk.observation_time) || chunk.latent_space.empty() ||
        !std::isfinite(chunk.fps) || chunk.fps <= 0.0 ||
        !std::isfinite(chunk.inference_ms) || chunk.inference_ms < 0.0 ||
        chunk.latent_dim <= 0 || chunk.latent_dim > kMaxLatentDim || rows <= 0 || rows > kMaxRows ||
        chunk.latent.size() != static_cast<std::size_t>(rows) * chunk.latent_dim ||
        chunk.aux_dim < 0 || chunk.aux_dim > kMaxAuxiliaryJoints ||
        chunk.aux_target_pos.size() != static_cast<std::size_t>(rows) * chunk.aux_dim ||
        !framing::AllFinite(chunk.latent) || !framing::AllFinite(chunk.aux_target_pos)) {
        throw std::runtime_error("invalid action chunk");
    }
}

}  // namespace

std::size_t RobotStateMaxBytes() {
    return 4 + framing::kMaxHeaderBytes +
        sizeof(double) * (2 * kMaxJoints + kMaxAuxiliaryJoints + 4 + 3);
}

std::size_t ActionChunkMaxBytes() {
    return 4 + framing::kMaxHeaderBytes +
        sizeof(float) * static_cast<std::size_t>(kMaxRows) * (kMaxLatentDim + kMaxAuxiliaryJoints);
}

void Encode(const RobotStateSample &sample, std::vector<unsigned char> &packet) {
    CheckState(sample);
    const nlohmann::json header{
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
    const nlohmann::json header{
        {"version", kVersion},
        {"kind", kActionKind},
        {"clock", chunk.clock},
        {"session", chunk.session},
        {"sequence", chunk.sequence},
        {"instruction_sequence", chunk.instruction_sequence},
        {"observation_time", chunk.observation_time},
        {"inference_ms", chunk.inference_ms},
        {"fps", chunk.fps},
        {"latent_space", chunk.latent_space},
        {"latent_dim", chunk.latent_dim},
        {"aux_dim", chunk.aux_dim},
        {"rows", chunk.Rows()},
    };
    unsigned char *cursor = framing::Begin(header,
        (chunk.latent.size() + chunk.aux_target_pos.size()) * sizeof(float), packet);
    cursor = framing::Put(cursor, chunk.latent.data(), chunk.latent.size());
    framing::Put(cursor, chunk.aux_target_pos.data(), chunk.aux_target_pos.size());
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
    chunk.fps = header.at("fps").get<double>();
    chunk.latent_space = header.at("latent_space").get<std::string>();
    chunk.latent_dim = header.at("latent_dim").get<int>();
    chunk.aux_dim = header.at("aux_dim").get<int>();
    const int rows = header.at("rows").get<int>();
    if (chunk.latent_dim <= 0 || chunk.latent_dim > kMaxLatentDim || rows <= 0 || rows > kMaxRows ||
        chunk.aux_dim < 0 || chunk.aux_dim > kMaxAuxiliaryJoints) {
        throw std::runtime_error("action chunk dimensions are out of range");
    }
    const std::size_t latent_count = static_cast<std::size_t>(rows) * chunk.latent_dim;
    const std::size_t aux_count = static_cast<std::size_t>(rows) * chunk.aux_dim;
    if (parsed.payload_bytes != (latent_count + aux_count) * sizeof(float)) {
        throw std::runtime_error("action chunk size does not match its header");
    }
    chunk.latent.resize(latent_count);
    chunk.aux_target_pos.resize(aux_count);
    const unsigned char *cursor = framing::Get(parsed.payload, chunk.latent.data(), latent_count);
    framing::Get(cursor, chunk.aux_target_pos.data(), aux_count);
    CheckAction(chunk);
    return chunk;
}

}  // namespace brain_link
