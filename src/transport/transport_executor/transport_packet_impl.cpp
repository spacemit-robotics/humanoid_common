/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_packet_impl.cpp
 * @brief robot_base 类型与 POD 数据包之间的转换，各传输方式共用
 */

#include "transport_packet_impl.h"

#include <algorithm>
#include <cstring>

namespace transport {

// ==================== 状态通道 ====================

void TransportPacketImpl::SendState(const robot_base::RobotData& state) {
    (void)SendStateV2(state, {});
}

bool TransportPacketImpl::SendStateV2(const robot_base::RobotData &state,
        const robot_base::FaultStatus &fault) {
    if (!CanEncodeRobotState(state, fault)) return false;

    RobotStatePacket p{};
    p.header.type = static_cast<uint16_t>(MsgType::ROBOT_STATE);
    p.header.seq = state_seq_ + 1;
    p.num_dof = state.num_dof;
    p.time = state.time;
    std::memcpy(p.rpy, state.rpy.data(), sizeof(p.rpy));
    std::memcpy(p.gyro, state.gyro.data(), sizeof(p.gyro));
    std::memcpy(p.acceleration, state.acceleration.data(), sizeof(p.acceleration));
    std::memcpy(p.base_pos, state.base_pos.data(), sizeof(p.base_pos));
    std::memcpy(p.base_quat, state.base_quat.data(), sizeof(p.base_quat));
    std::memcpy(p.base_vel, state.base_vel.data(), sizeof(p.base_vel));

    for (int i = 0; i < p.num_dof; ++i) {
        p.joint_pos[i] = (i < static_cast<int>(state.joint_pos.size())) ? state.joint_pos[i] : 0.0;
        p.joint_vel[i] = (i < static_cast<int>(state.joint_vel.size())) ? state.joint_vel[i] : 0.0;
        p.joint_torque[i] =
            (i < static_cast<int>(state.joint_torque.size())) ? state.joint_torque[i] : 0.0;
        p.joint_temperature[i] = (i < static_cast<int>(state.joint_temperature.size()))
            ? state.joint_temperature[i]
            : 0.0;
        p.joint_error[i] =
            (i < static_cast<int>(state.joint_error.size())) ? state.joint_error[i] : 0U;
    }
    EncodeFault(fault, &p.fault);
    p.environment = static_cast<uint8_t>(state.environment);
    EncodeAuxiliaryState(state, &p);
    EncodeTakeoverState(state, &p);
    EncodeTaskStatus(state, &p);

    if (!ValidRobotStatePacket(p)) return false;
    if (!SendPacket(Channel::STATE, &p, sizeof(p))) return false;
    state_seq_ = p.header.seq;
    if (feedback_enabled_) {
        feedback_sampler_.Observe(state, !fault.active,
            [this](const RobotFeedbackPacket &packet) { SendFeedback(packet); });
    }
    return true;
}

bool TransportPacketImpl::RecvState(robot_base::RobotData& state) {
    robot_base::FaultStatus ignored_fault;
    return RecvStateV2(state, ignored_fault);
}

bool TransportPacketImpl::RecvStateV2(robot_base::RobotData &state,
        robot_base::FaultStatus &fault) {
    RobotStatePacket p{};
    if (RecvPacket(Channel::STATE, &p, sizeof(p)) != sizeof(p) || !ValidRobotStatePacket(p))
        return false;

    state.num_dof = p.num_dof;
    state.InitJointVectors();
    state.time = p.time;
    state.environment = static_cast<robot_base::RuntimeEnvironment>(p.environment);
    std::memcpy(state.rpy.data(), p.rpy, sizeof(p.rpy));
    std::memcpy(state.gyro.data(), p.gyro, sizeof(p.gyro));
    std::memcpy(state.acceleration.data(), p.acceleration, sizeof(p.acceleration));
    std::memcpy(state.base_pos.data(), p.base_pos, sizeof(p.base_pos));
    std::memcpy(state.base_quat.data(), p.base_quat, sizeof(p.base_quat));
    std::memcpy(state.base_vel.data(), p.base_vel, sizeof(p.base_vel));

    for (int i = 0; i < state.num_dof; ++i) {
        state.joint_pos[i] = p.joint_pos[i];
        state.joint_vel[i] = p.joint_vel[i];
        state.joint_torque[i] = p.joint_torque[i];
        state.joint_temperature[i] = p.joint_temperature[i];
        state.joint_error[i] = p.joint_error[i];
    }
    DecodeAuxiliaryState(p, &state);
    DecodeTakeoverState(p, &state);
    state.task = DecodeTaskStatus(p);
    state.task_detail = DecodeText(p.task_detail);

    if (!DecodeFault(p.fault, &fault)) return false;

    return true;
}

// ==================== 控制通道 ====================

void TransportPacketImpl::SendControl(const robot_base::ControlCmd& cmd) {
    (void)SendControlV2(cmd);
}

bool TransportPacketImpl::SendControlV2(const robot_base::ControlCmd &cmd) {
    if (!CanEncodeControl(cmd)) return false;

    ControlCmdPacket p{};
    p.header.type = static_cast<uint16_t>(MsgType::CONTROL_CMD);
    p.header.seq = control_seq_ + 1;
    p.num_dof = static_cast<int32_t>(cmd.target_pos.size());
    p.enable = cmd.enable ? 1 : 0;
    p.control_mode = static_cast<int8_t>(cmd.mode);
    p.actuation_mode = static_cast<int8_t>(cmd.actuation_mode);

    for (int i = 0; i < p.num_dof; ++i) {
        p.target_pos[i] = cmd.target_pos[i];
        p.target_vel[i] = cmd.target_vel[i];
        p.target_torque[i] = cmd.target_torque.empty() ? 0.0 : cmd.target_torque[i];
        p.kp[i] = cmd.kp[i];
        p.kd[i] = cmd.kd[i];
    }
    EncodeAuxiliaryTargets(cmd, &p);
    EncodeTaskRequest(cmd, &p);

    if (!ValidControlCmdPacket(p)) return false;
    if (!SendPacket(Channel::CONTROL, &p, sizeof(p))) return false;
    control_seq_ = p.header.seq;
    return true;
}

bool TransportPacketImpl::RecvControl(robot_base::ControlCmd& cmd) {
    ControlCmdPacket p{};
    if (RecvPacket(Channel::CONTROL, &p, sizeof(p)) != sizeof(p) || !ValidControlCmdPacket(p))
        return false;

    int ndof = p.num_dof;
    const auto actuation_mode = static_cast<robot_base::ActuationMode>(p.actuation_mode);
    cmd.enable = (p.enable != 0);
    cmd.mode = static_cast<robot_base::ControlMode>(p.control_mode);
    cmd.actuation_mode = actuation_mode;
    cmd.target_pos.resize(ndof);
    cmd.target_vel.resize(ndof);
    cmd.target_torque.resize(ndof);
    cmd.kp.resize(ndof);
    cmd.kd.resize(ndof);

    for (int i = 0; i < ndof; ++i) {
        cmd.target_pos[i] = p.target_pos[i];
        cmd.target_vel[i] = p.target_vel[i];
        cmd.target_torque[i] = p.target_torque[i];
        cmd.kp[i] = p.kp[i];
        cmd.kd[i] = p.kd[i];
    }
    DecodeAuxiliaryTargets(p, &cmd);
    cmd.task = DecodeTaskRequest(p);

    return true;
}

// ==================== 命令通道 ====================

void TransportPacketImpl::SendCommand(const robot_base::Command& cmd) {
    (void)SendCommandV2(cmd, 0);
}

bool TransportPacketImpl::SendCommandV2(const robot_base::Command &cmd,
        uint64_t acknowledge_fault_sequence) {
    if (!CanEncodeCommand(cmd)) return false;

    HmiCmdPacket p{};
    p.header.type = static_cast<uint16_t>(MsgType::HMI_CMD);
    p.header.seq = hmi_seq_ + 1;
    p.key = cmd.key;
    p.vx = cmd.vx;
    p.vy = cmd.vy;
    p.wz = cmd.wz;
    p.acknowledge_fault_sequence = acknowledge_fault_sequence;
    std::strncpy(p.switch_policy, cmd.switch_policy.c_str(), sizeof(p.switch_policy) - 1);
    // The v8 sequence slot is shared by mutually exclusive operations.
    p.policy_request_sequence = cmd.switch_policy.empty() ? cmd.motion_rearm_sequence : cmd.policy_request_sequence;
    if (!cmd.key && cmd.seat_request_sequence && cmd.switch_policy.empty() && !cmd.motion_rearm_sequence)
        p.key = HmiCmdPacket::kSeatRelease;
    if (cmd.switch_policy.empty() && (cmd.key == 1 || cmd.key == 4 || cmd.key == 2 ||
            p.key == HmiCmdPacket::kSeatRelease))
        p.policy_request_sequence = cmd.seat_request_sequence;
    p.interaction_sequence = cmd.interaction.sequence;
    p.interaction_operation = static_cast<uint8_t>(cmd.interaction.operation);
    std::strncpy(p.interaction_action, cmd.interaction.action.c_str(),
        sizeof(p.interaction_action) - 1);
    EncodePlannerRequest(cmd.planner, &p);

    if (!ValidHmiCmdPacket(p)) return false;
    if (!SendPacket(Channel::HMI, &p, sizeof(p))) return false;
    hmi_seq_ = p.header.seq;
    return true;
}

bool TransportPacketImpl::RecvCommand(robot_base::Command& cmd) {
    uint64_t ignored_acknowledgement = 0;
    return RecvCommandV2(cmd, ignored_acknowledgement);
}

bool TransportPacketImpl::RecvCommandV2(robot_base::Command &cmd,
        uint64_t &acknowledge_fault_sequence) {
    HmiCmdPacket p{};
    if (RecvPacket(Channel::HMI, &p, sizeof(p)) != sizeof(p) || !ValidHmiCmdPacket(p))
        return false;

    const bool released = p.key == HmiCmdPacket::kSeatRelease;
    cmd.key = released ? 0 : p.key;
    cmd.vx = p.vx;
    cmd.vy = p.vy;
    cmd.wz = p.wz;
    acknowledge_fault_sequence = p.acknowledge_fault_sequence;
    cmd.switch_policy = DecodeText(p.switch_policy);
    cmd.policy_request_sequence = cmd.switch_policy.empty() ? 0 : p.policy_request_sequence;
    const bool seat_key = released || (cmd.switch_policy.empty() && (cmd.key == 1 || cmd.key == 4 || cmd.key == 2));
    if (seat_key && p.policy_request_sequence > UINT32_MAX) return false;
    cmd.seat_request_sequence = seat_key ? static_cast<uint32_t>(p.policy_request_sequence) : 0;
    cmd.motion_rearm_sequence = !seat_key && cmd.switch_policy.empty() ? p.policy_request_sequence : 0;
    cmd.interaction.sequence = p.interaction_sequence;
    cmd.interaction.operation =
        static_cast<robot_base::InteractionRequest::Operation>(
            p.interaction_operation);
    cmd.interaction.action = DecodeText(p.interaction_action);
    DecodePlannerRequest(p, &cmd.planner);

    return true;
}

// ==================== Control 状态回传通道 ====================

void TransportPacketImpl::SendStatus(const robot_base::ControlStatus& status) {
    (void)SendStatusV2(status, {});
}

bool TransportPacketImpl::SendStatusV2(const robot_base::ControlStatus &status,
        const robot_base::FaultStatus &fault) {
    if (!CanEncodeStatus(status, fault)) return false;

    ControlStatusPacket p{};
    p.header.type = static_cast<uint16_t>(MsgType::CONTROL_STATUS);
    p.header.seq = status_seq_ + 1;
    if (!p.header.seq) ++p.header.seq;  // Zero is reserved for unnumbered input.
    p.control_mode = static_cast<int8_t>(status.mode);
    p.readiness = (status.zero_ready ? ControlStatusPacket::kZeroReady : 0) |
        (status.seated_startup ? ControlStatusPacket::kSeatedStartup : 0) |
        (status.seat_ready ? ControlStatusPacket::kSeatReady : 0);
    p.hmi_connected = status.hmi_connected ? 1 : 0;
    p.environment = static_cast<uint8_t>(status.environment);
    p.vx = status.vx;
    p.vy = status.vy;
    p.wz = status.wz;
    p.rl_frequency_hz = status.rl_frequency_hz;
    std::strncpy(p.active_policy, status.active_policy.c_str(),
        sizeof(p.active_policy) - 1);
    p.interaction_sequence = status.interaction.sequence;
    p.interaction_request_accepted =
        status.interaction.request_accepted ? 1 : 0;
    p.interaction_phase = static_cast<uint8_t>(status.interaction.phase);
    p.interaction_progress = status.interaction.progress;
    std::strncpy(p.interaction_action, status.interaction.action.c_str(),
        sizeof(p.interaction_action) - 1);
    EncodeFault(fault, &p.fault);
    EncodePolicySwitch(status.policy_switch, &p.policy_switch);
    EncodePlannerStatus(status.planner, &p.planner);

    if (!ValidControlStatusPacket(p)) return false;
    if (!SendPacket(Channel::STATUS, &p, sizeof(p))) return false;
    status_seq_ = p.header.seq;
    return true;
}

bool TransportPacketImpl::RecvStatus(robot_base::ControlStatus& status) {
    robot_base::FaultStatus ignored_fault;
    return RecvStatusV2(status, ignored_fault);
}

bool TransportPacketImpl::RecvStatusV2(robot_base::ControlStatus &status,
        robot_base::FaultStatus &fault) {
    ControlStatusPacket p{};
    if (RecvPacket(Channel::STATUS, &p, sizeof(p)) != sizeof(p) || !ValidControlStatusPacket(p)) {
        return false;
    }

    status.packet_sequence = p.header.seq;
    status.mode = static_cast<robot_base::ControlMode>(p.control_mode);
    status.zero_ready = p.readiness & ControlStatusPacket::kZeroReady;
    status.seated_startup = p.readiness & ControlStatusPacket::kSeatedStartup;
    status.seat_ready = p.readiness & ControlStatusPacket::kSeatReady;
    status.hmi_connected = (p.hmi_connected != 0);
    status.environment = static_cast<robot_base::RuntimeEnvironment>(p.environment);
    status.vx = p.vx;
    status.vy = p.vy;
    status.wz = p.wz;
    status.rl_frequency_hz = p.rl_frequency_hz;
    status.active_policy = DecodeText(p.active_policy);
    status.interaction.sequence = p.interaction_sequence;
    status.interaction.request_accepted =
        p.interaction_request_accepted != 0;
    status.interaction.phase =
        static_cast<robot_base::InteractionStatus::Phase>(
            p.interaction_phase);
    status.interaction.progress = p.interaction_progress;
    status.interaction.action = DecodeText(p.interaction_action);
    DecodePolicySwitch(p.policy_switch, &status.policy_switch);
    DecodePlannerStatus(p.planner, &status.planner);
    return DecodeFault(p.fault, &fault);
}

void TransportPacketImpl::EnableFeedback(const robot_base::YamlFile &yaml_file) {
    feedback_sampler_.SetRate(yaml_file.Read<double>("hmi.status_hz").value_or(20));
    feedback_enabled_ = true;
}

void TransportPacketImpl::SendFeedback(const RobotFeedbackPacket &packet) {
    (void)SendPacket(Channel::FEEDBACK, &packet, FeedbackPacketSize(packet.num_dof));
}

bool TransportPacketImpl::RecvFeedback(robot_base::RobotFeedback &feedback) {
    struct {
        RobotFeedbackPacket packet{};
        uint8_t overflow = 0;
    } buffer;
    const std::size_t size = RecvPacket(Channel::FEEDBACK, &buffer, sizeof(buffer));
    if (size == 0) return false;
    if (size == FeedbackPacketSize(buffer.packet.num_dof))
        feedback = DecodeFeedback(buffer.packet);
    else
        feedback = {};
    return true;
}

}  // namespace transport
