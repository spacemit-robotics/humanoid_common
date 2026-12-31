/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_packet.h
 * @brief 传输层公共 POD 协议定义（UDP / SHM / DDS 共用）
 *
 * 定义传输层使用的二进制数据包格式。所有传输实现（UDP、SHM、DDS）
 * 共享相同的序列化格式，保证协议一致性和互操作性。
 *
 * 设计说明：
 * - 使用 #pragma pack(1) 保证内存布局紧凑，可直接 memcpy
 * - 固定数组大小 kMaxDof=64，覆盖所有机器人自由度；附属关节另有 kMaxAux 个槽位
 * - PacketHeader 包含 magic/version/type/seq，用于校验和调试
 *
 * 与 robot_base 的关系：
 * - robot_base 使用 std::vector 等动态容器，便于应用层使用
 * - transport_packet 使用固定大小 POD 结构，便于二进制传输
 * - 各传输实现负责两者之间的序列化/反序列化转换
 */
#ifndef TRANSPORT_PACKET_H
#define TRANSPORT_PACKET_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <string>
#include <vector>

#include "robot_base.h"

namespace transport {

// ==================== 协议常量 ====================

static constexpr uint32_t kMagic = 0x484D5253;  ///< "HMRS" 魔数
static constexpr uint16_t kVersion = 10;        ///< 协议版本（携带外部关节接管、执行端任务和 ZERO 落地准备）
static constexpr int kMaxDof = 64;              ///< 最大自由度数
static constexpr int kMaxAux = static_cast<int>(robot_base::kMaxAuxiliaryJoints);  ///< 最大附属关节数
static constexpr std::size_t kPolicyNameLength = 64;
static constexpr std::size_t kInteractionNameLength = 64;
static constexpr std::size_t kPlannerNameLength = 64;
static constexpr std::size_t kPlannerArgumentLength = robot_base::kPlannerArgumentMaxLength + 1;
static constexpr std::size_t kFaultDetailLength = 160;
static constexpr std::size_t kTaskDetailLength = 64;

// ==================== 消息类型 ====================

enum class MsgType : uint16_t {
    HMI_CMD = 1,      ///< HMI 命令
    ROBOT_STATE = 2,  ///< 机器人状态
    CONTROL_CMD = 3,  ///< 控制命令
    CONTROL_STATUS = 4,  ///< Control → HMI 运行状态
    ROBOT_FEEDBACK = 5,  ///< Driver → HMI 只读反馈
};

// ==================== 数据包定义 ====================

#pragma pack(push, 1)

/**
 * @brief 数据包头部
 */
struct PacketHeader {
    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    uint16_t type = 0;
    uint32_t seq = 0;
};

/** @brief Fixed-layout representation of robot_base::FaultStatus. */
struct FaultPacket {
    uint64_t sequence = 0;
    double timestamp_s = 0.0;
    int32_t native_code = 0;
    int16_t code = 0;
    uint8_t source = 0;
    uint8_t active = 0;
    uint8_t latched = 0;
    char detail[kFaultDetailLength] = {};
};

/**
 * @brief HMI 命令数据包
 */
struct HmiCmdPacket {
    // Wire-only discriminator. A release decodes to key zero, never a state transition.
    static constexpr int32_t kSeatRelease = 9;
    PacketHeader header{};
    int32_t key = 0;
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    uint64_t acknowledge_fault_sequence = 0;
    char switch_policy[kPolicyNameLength] = {};  ///< 策略切换请求，空字符串表示无切换
    uint64_t policy_request_sequence = 0;
    uint64_t interaction_sequence = 0;
    uint8_t interaction_operation = 0;
    char interaction_action[kInteractionNameLength] = {};
    uint64_t planner_sequence = 0;
    uint8_t planner_operation = 0;
    char planner_name[kPlannerNameLength] = {};
    char planner_argument[kPlannerArgumentLength] = {};
};

/**
 * @brief 机器人状态数据包
 */
struct RobotStatePacket {
    PacketHeader header{};
    int32_t num_dof = 0;
    double time = 0.0;
    double rpy[3] = {0.0, 0.0, 0.0};
    double gyro[3] = {0.0, 0.0, 0.0};
    double acceleration[3] = {0.0, 0.0, 0.0};
    // base_pos / base_quat / base_vel 用于 motion tracking 等需要全局位姿/速度的 RL 策略
    // dance/kungfu/motion 这类用 rpy+gyro 就够，这几项可保持默认值
    double base_pos[3] = {0.0, 0.0, 0.0};        ///< 世界系位置 (m)
    double base_quat[4] = {1.0, 0.0, 0.0, 0.0};  ///< 姿态四元数 (w, x, y, z)
    double base_vel[6] = {0.0};                  ///< 线速度+角速度 (m/s, rad/s)
    double joint_pos[kMaxDof] = {0.0};
    double joint_vel[kMaxDof] = {0.0};
    double joint_torque[kMaxDof] = {0.0};
    double joint_temperature[kMaxDof] = {0.0};
    uint32_t joint_error[kMaxDof] = {0};
    FaultPacket fault{};
    uint8_t environment = 0;  ///< robot_base::RuntimeEnvironment
    int32_t num_aux = 0;      ///< 附属关节数量；后端不提供附属关节时为 0
    double aux_joint_pos[kMaxAux] = {0.0};
    double aux_joint_vel[kMaxAux] = {0.0};
    uint64_t external_joint_mask = 0;  ///< 执行端接管的关节，按位表示；0 表示没有接管
    double applied_target_pos[kMaxDof] = {0.0};  ///< 接管时下发的关节目标，不含前馈力矩的位置偏移
    uint64_t task_sequence = 0;  ///< 执行端任务状态，对应 robot_base::RobotData::task
    uint8_t task_request_accepted = 0;
    uint8_t task_phase = 0;
    float task_progress = 0.0f;
    char task_action[kInteractionNameLength] = {};
    char task_detail[kTaskDetailLength] = {};
};

/**
 * @brief 控制命令数据包
 */
struct ControlCmdPacket {
    PacketHeader header{};
    int32_t num_dof = 0;
    uint8_t enable = 0;
    // robot_base::ControlMode: POWER_OFF/DAMP/HOME/ZERO/RL/SAFETY/TRAJECTORY.
    int8_t control_mode = 0;
    // robot_base::ActuationMode: HYBRID/POSITION/VELOCITY/TORQUE.
    int8_t actuation_mode = 0;
    double target_pos[kMaxDof] = {0.0};
    double target_vel[kMaxDof] = {0.0};
    double target_torque[kMaxDof] = {0.0};
    double kp[kMaxDof] = {0.0};
    double kd[kMaxDof] = {0.0};
    int32_t num_aux = 0;  ///< 附属关节目标数量；0 表示本条命令不带附属关节目标
    double aux_target_pos[kMaxAux] = {0.0};
    uint64_t task_sequence = 0;     ///< 执行端任务请求，对应 robot_base::ControlCmd::task
    uint8_t task_operation = 0;
    char task_action[kInteractionNameLength] = {};
};

/** @brief 策略切换结果的固定布局。 */
struct PolicySwitchPacket {
    uint64_t sequence = 0;
    uint8_t phase = 0;
    char policy[kPolicyNameLength] = {};
    char detail[kFaultDetailLength] = {};
};

/** @brief robot_base::PlannerStatus 的固定布局。 */
struct PlannerStatusPacket {
    uint64_t sequence = 0;
    uint8_t request_accepted = 0;
    uint8_t phase = 0;
    char planner[kPlannerNameLength] = {};
    float progress = 0.0f;
    uint32_t plan_count = 0;
    float plan_rate_hz = 0.0f;
    float last_plan_ms = 0.0f;
    float reference_remaining_s = 0.0f;
    char detail[kFaultDetailLength] = {};
};

struct RobotFeedbackJoint {
    double position = 0;
    double velocity = 0;
    double effort = 0;
};

/** @brief Feedback uses fixed SHM slots and a per-joint prefix over UDP. */
struct RobotFeedbackPacket {
    PacketHeader header{};
    uint64_t stream_id = 0;
    uint8_t has_base_imu = 0, has_acceleration = 0, has_joint_effort = 0;
    uint8_t available = 0;
    uint8_t fresh = 0;
    uint64_t sequence = 0;
    int32_t num_dof = 0;
    double source_time_s = 0;
    double received_at_unix_s = 0;
    double age_s = 0;
    double orientation[4] = {1, 0, 0, 0};
    double angular_velocity[3] = {};
    double acceleration[3] = {};
    uint32_t sim_goals = 0;  ///< Live scene predicates, zero outside simulation.
    RobotFeedbackJoint joints[kMaxDof]{};
};

/** @brief Control → HMI 运行状态数据包 */
struct ControlStatusPacket {
    PacketHeader header{};
    int8_t control_mode = 0;
    // Preserve v8 layout and bit 0 for ordinary startup. Older receivers reject extended flags.
    static constexpr uint8_t kZeroReady = 1, kSeatedStartup = 2, kSeatReady = 4;
    uint8_t readiness = 0;
    uint8_t hmi_connected = 0;
    uint8_t environment = 0;  ///< robot_base::RuntimeEnvironment
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float rl_frequency_hz = 0.0f;
    char active_policy[kPolicyNameLength] = {};
    uint64_t interaction_sequence = 0;
    uint8_t interaction_request_accepted = 0;
    uint8_t interaction_phase = 0;
    float interaction_progress = 0.0f;
    char interaction_action[kInteractionNameLength] = {};
    PolicySwitchPacket policy_switch{};
    FaultPacket fault{};
    PlannerStatusPacket planner{};
};

#pragma pack(pop)

static_assert(sizeof(ControlStatusPacket) == 846, "Unexpected control status packet size");
static_assert(kMaxDof == robot_base::RobotFeedback::kMaxJoints, "Feedback joint capacity must match");
static_assert(kMaxDof == 64, "The external joint mask holds one bit per joint");

inline std::size_t FeedbackPacketSize(int num_dof) {
    if (num_dof < 0 || num_dof > kMaxDof) return 0;
    return offsetof(RobotFeedbackPacket, joints) + num_dof * sizeof(RobotFeedbackJoint);
}

// ==================== 工具函数 ====================

/**
 * @brief 校验数据包头部
 * @param h 数据包头部
 * @param t 期望的消息类型
 * @return 校验通过返回 true
 */
inline bool ValidHeader(const PacketHeader& h, MsgType t) {
    return h.magic == kMagic && h.version == kVersion && h.type == static_cast<uint16_t>(t);
}

template <typename T, std::size_t Size>
inline bool FinitePrefix(const T (&values)[Size], std::size_t count) {
    if (count > Size) return false;
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(static_cast<double>(values[i]))) return false;
    }
    return true;
}

template <typename T, std::size_t Size>
inline bool AllFinite(const T (&values)[Size]) {
    return FinitePrefix(values, Size);
}

template <typename T, std::size_t Size>
inline bool AllFinite(const std::array<T, Size> &values) {
    return std::all_of(values.begin(), values.end(), [](T value) {
        return std::isfinite(static_cast<double>(value));
    });
}

inline bool CanEncodeFeedback(const robot_base::RobotFeedback &value) {
    if (!value.available) return !value.fresh;
    if (value.num_dof <= 0 || value.num_dof > kMaxDof || value.sequence == 0 ||
        !std::isfinite(value.source_time_s) || value.source_time_s < 0 ||
        !std::isfinite(value.received_at_unix_s) || value.received_at_unix_s < 0 ||
        !std::isfinite(value.age_s) || value.age_s < 0 ||
        !AllFinite(value.orientation) || !AllFinite(value.angular_velocity) ||
        !AllFinite(value.acceleration)) return false;
    for (int i = 0; i < value.num_dof; ++i) {
        if (!std::isfinite(value.joint_pos[i]) || !std::isfinite(value.joint_vel[i]) ||
            !std::isfinite(value.joint_torque[i])) return false;
    }
    double norm = 0;
    for (const auto component : value.orientation) norm += component * component;
    return std::isfinite(norm) && norm > 1e-12;
}

inline void EncodeFeedback(const robot_base::RobotFeedback &value, RobotFeedbackPacket *packet) {
    *packet = RobotFeedbackPacket{};
    packet->header.type = static_cast<uint16_t>(MsgType::ROBOT_FEEDBACK);
    packet->header.seq = value.packet_sequence;
    packet->stream_id = value.stream_id;
    if (!value.available || !CanEncodeFeedback(value)) return;
    packet->has_base_imu = value.has_base_imu;
    packet->has_acceleration = value.has_acceleration;
    packet->has_joint_effort = value.has_joint_effort;
    packet->available = 1;
    packet->fresh = value.fresh ? 1 : 0;
    packet->sequence = value.sequence;
    packet->num_dof = value.num_dof;
    packet->sim_goals = value.sim_goals;
    packet->source_time_s = value.source_time_s;
    packet->received_at_unix_s = value.received_at_unix_s;
    packet->age_s = value.age_s;
    for (int i = 0; i < value.num_dof; ++i)
        packet->joints[i] = {value.joint_pos[i], value.joint_vel[i], value.joint_torque[i]};
    std::memcpy(packet->orientation, value.orientation.data(), sizeof(packet->orientation));
    std::memcpy(packet->angular_velocity, value.angular_velocity.data(), sizeof(packet->angular_velocity));
    std::memcpy(packet->acceleration, value.acceleration.data(), sizeof(packet->acceleration));
}

inline robot_base::RobotFeedback DecodeFeedback(const RobotFeedbackPacket &packet) {
    robot_base::RobotFeedback value;
    if (!ValidHeader(packet.header, MsgType::ROBOT_FEEDBACK) || packet.stream_id == 0 ||
        packet.available > 1 || packet.fresh > 1 || packet.num_dof < 0 || packet.num_dof > kMaxDof ||
        packet.has_base_imu > 1 || packet.has_acceleration > 1 || packet.has_joint_effort > 1) return value;
    if (!packet.available && (packet.fresh || packet.num_dof != 0)) return value;
    if (packet.available && packet.num_dof == 0) return value;
    value.stream_id = packet.stream_id;
    value.packet_sequence = packet.header.seq;
    if (!packet.available) return value;
    value.has_base_imu = packet.has_base_imu;
    value.has_acceleration = packet.has_acceleration;
    value.has_joint_effort = packet.has_joint_effort;
    value.available = true;
    value.fresh = packet.fresh != 0;
    value.sequence = packet.sequence;
    value.num_dof = packet.num_dof;
    value.sim_goals = packet.sim_goals;
    value.source_time_s = packet.source_time_s;
    value.received_at_unix_s = packet.received_at_unix_s;
    value.age_s = packet.age_s;
    for (int i = 0; i < value.num_dof; ++i) {
        value.joint_pos[i] = packet.joints[i].position;
        value.joint_vel[i] = packet.joints[i].velocity;
        value.joint_torque[i] = packet.joints[i].effort;
    }
    std::memcpy(value.orientation.data(), packet.orientation, sizeof(packet.orientation));
    std::memcpy(value.angular_velocity.data(), packet.angular_velocity, sizeof(packet.angular_velocity));
    std::memcpy(value.acceleration.data(), packet.acceleration, sizeof(packet.acceleration));
    return CanEncodeFeedback(value) ? value : robot_base::RobotFeedback{};
}

inline bool AllFinite(const std::vector<double> &values) {
    return std::all_of(values.begin(), values.end(),
        [](double value) { return std::isfinite(value); });
}

template <std::size_t Size>
inline bool HasNullTerminator(const char (&text)[Size]) {
    return std::find(std::begin(text), std::end(text), '\0') != std::end(text);
}

template <size_t Size>
inline std::string DecodeText(const char (&source)[Size]) {
    const auto end = std::find(std::begin(source), std::end(source), '\0');
    return std::string(source, end);
}

inline bool ValidControlModeValue(int8_t value) {
    switch (static_cast<robot_base::ControlMode>(value)) {
    case robot_base::ControlMode::POWER_OFF:
    case robot_base::ControlMode::DAMP:
    case robot_base::ControlMode::HOME:
    case robot_base::ControlMode::ZERO:
    case robot_base::ControlMode::RL:
    case robot_base::ControlMode::SAFETY:
    case robot_base::ControlMode::TRAJECTORY:
        return true;
    }
    return false;
}

inline bool ValidEnvironmentValue(uint8_t value) {
    return robot_base::IsValidRuntimeEnvironment(
        static_cast<robot_base::RuntimeEnvironment>(value));
}

inline bool ValidCommandKey(int32_t key) {
    return key == -1 || (key >= 0 && key <= robot_base::kCommandSitDown);
}

inline bool ValidInteractionOperationValue(uint8_t value) {
    using Operation = robot_base::InteractionRequest::Operation;
    switch (static_cast<Operation>(value)) {
    case Operation::NONE:
    case Operation::START:
    case Operation::CANCEL:
        return true;
    }
    return false;
}

inline bool ValidInteractionPhaseValue(uint8_t value) {
    using Phase = robot_base::InteractionStatus::Phase;
    switch (static_cast<Phase>(value)) {
    case Phase::IDLE:
    case Phase::BLEND_IN:
    case Phase::PLAYING:
    case Phase::HOLDING:
    case Phase::BLEND_OUT:
    case Phase::FINISHED:
    case Phase::REJECTED:
        return true;
    }
    return false;
}

inline bool ValidPlannerOperationValue(uint8_t value) {
    using Operation = robot_base::PlannerRequest::Operation;
    switch (static_cast<Operation>(value)) {
    case Operation::NONE:
    case Operation::START:
    case Operation::STOP:
        return true;
    }
    return false;
}

inline bool ValidPlannerPhaseValue(uint8_t value) {
    return value <= static_cast<uint8_t>(robot_base::PlannerStatus::Phase::FAILED);
}

inline bool CanEncodePlannerRequest(const robot_base::PlannerRequest &request) {
    if (!ValidPlannerOperationValue(static_cast<uint8_t>(request.operation)) ||
        request.planner.size() >= kPlannerNameLength ||
        request.planner.find('\0') != std::string::npos ||
        request.argument.size() >= kPlannerArgumentLength ||
        request.argument.find('\0') != std::string::npos) {
        return false;
    }
    if (request.operation == robot_base::PlannerRequest::Operation::START) {
        return request.sequence != 0 && !request.planner.empty();
    }
    if (!request.planner.empty() || !request.argument.empty()) return false;
    return request.operation != robot_base::PlannerRequest::Operation::STOP ||
        request.sequence != 0;
}

inline bool CanEncodePlannerStatus(const robot_base::PlannerStatus &status) {
    const auto non_negative = [](float value) { return std::isfinite(value) && value >= 0.0F; };
    return ValidPlannerPhaseValue(static_cast<uint8_t>(status.phase)) &&
        non_negative(status.progress) && status.progress <= 1.0F &&
        non_negative(status.plan_rate_hz) && non_negative(status.last_plan_ms) &&
        non_negative(status.reference_remaining_s) &&
        status.planner.size() < kPlannerNameLength &&
        status.planner.find('\0') == std::string::npos &&
        status.detail.find('\0') == std::string::npos;
}

inline bool CanEncodeInteractionRequest(
        const robot_base::InteractionRequest &request) {
    if (!ValidInteractionOperationValue(
            static_cast<uint8_t>(request.operation)) ||
        request.action.size() >= kInteractionNameLength ||
        request.action.find('\0') != std::string::npos) {
        return false;
    }
    if (request.operation == robot_base::InteractionRequest::Operation::START) {
        return request.sequence != 0 && !request.action.empty();
    }
    if (request.operation == robot_base::InteractionRequest::Operation::CANCEL) {
        return request.sequence != 0 && request.action.empty();
    }
    return request.action.empty();
}

inline bool CanEncodeInteractionStatus(
        const robot_base::InteractionStatus &status) {
    if (!ValidInteractionPhaseValue(static_cast<uint8_t>(status.phase)) ||
        !std::isfinite(status.progress) || status.progress < 0.0F ||
        status.progress > 1.0F ||
        status.action.size() >= kInteractionNameLength ||
        status.action.find('\0') != std::string::npos) {
        return false;
    }
    if (status.phase == robot_base::InteractionStatus::Phase::IDLE) {
        return status.action.empty();
    }
    return status.sequence != 0 && !status.action.empty();
}

inline bool ValidFaultPacket(const FaultPacket &source) {
    if (source.active > 1 || source.latched > 1) return false;
    if (source.active != 0 && source.latched == 0) return false;
    if (!std::isfinite(source.timestamp_s) || source.timestamp_s < 0.0 ||
        !HasNullTerminator(source.detail)) {
        return false;
    }
    const auto fault_source = static_cast<robot_base::FaultSource>(source.source);
    const auto fault_code = static_cast<robot_base::FaultCode>(source.code);
    if (!robot_base::IsValidFaultSource(fault_source) ||
        !robot_base::IsValidFaultCode(fault_code)) {
        return false;
    }
    if (source.latched == 0) {
        return fault_source == robot_base::FaultSource::NONE &&
            fault_code == robot_base::FaultCode::NONE && source.native_code == 0 &&
            source.sequence == 0 && source.timestamp_s == 0.0 && source.detail[0] == '\0';
    }
    return fault_source != robot_base::FaultSource::NONE &&
        fault_code != robot_base::FaultCode::NONE && source.sequence != 0;
}

inline bool CanEncodeFault(const robot_base::FaultStatus &fault) {
    if (!robot_base::IsValidFaultSource(fault.source) ||
        !robot_base::IsValidFaultCode(fault.code) || !std::isfinite(fault.timestamp_s) ||
        fault.timestamp_s < 0.0 || (fault.active && !fault.latched) ||
        fault.detail.find('\0') != std::string::npos) {
        return false;
    }
    if (!fault.latched) {
        return fault.source == robot_base::FaultSource::NONE &&
            fault.code == robot_base::FaultCode::NONE && fault.native_code == 0 &&
            fault.sequence == 0 && fault.timestamp_s == 0.0 && fault.detail.empty();
    }
    return fault.source != robot_base::FaultSource::NONE &&
        fault.code != robot_base::FaultCode::NONE && fault.sequence != 0;
}

inline std::string DetailForPacket(const std::string &detail) {
    constexpr char kTruncationMarker[] = "...[truncated]";
    constexpr std::size_t kMaximumSize = kFaultDetailLength - 1;
    constexpr std::size_t kMarkerSize = sizeof(kTruncationMarker) - 1;
    static_assert(kMarkerSize < kMaximumSize);
    if (detail.size() <= kMaximumSize) return detail;

    std::size_t prefix_size = kMaximumSize - kMarkerSize;
    while (prefix_size > 0 &&
        (static_cast<unsigned char>(detail[prefix_size]) & 0xc0U) == 0x80U) {
        --prefix_size;
    }
    return detail.substr(0, prefix_size) + kTruncationMarker;
}

inline bool CanEncodePolicySwitch(const robot_base::PolicySwitchStatus &status) {
    using Phase = robot_base::PolicySwitchStatus::Phase;
    if (status.policy.size() >= kPolicyNameLength ||
        status.policy.find('\0') != std::string::npos ||
        status.detail.find('\0') != std::string::npos) return false;
    switch (status.phase) {
    case Phase::IDLE:
        return status.sequence == 0 && status.policy.empty() && status.detail.empty();
    case Phase::PREPARING:
    case Phase::READY:
    case Phase::FAILED:
    case Phase::REJECTED:
        return !status.policy.empty();
    }
    return false;
}

inline bool ValidPolicySwitchPacket(const PolicySwitchPacket &packet) {
    return HasNullTerminator(packet.policy) && HasNullTerminator(packet.detail) &&
        CanEncodePolicySwitch({packet.sequence,
            static_cast<robot_base::PolicySwitchStatus::Phase>(packet.phase),
            DecodeText(packet.policy), DecodeText(packet.detail)});
}

inline void EncodePolicySwitch(const robot_base::PolicySwitchStatus &status,
        PolicySwitchPacket *packet) {
    *packet = {};
    packet->sequence = status.sequence;
    packet->phase = static_cast<uint8_t>(status.phase);
    std::strncpy(packet->policy, status.policy.c_str(), sizeof(packet->policy) - 1);
    const auto detail = DetailForPacket(status.detail);
    std::strncpy(packet->detail, detail.c_str(), sizeof(packet->detail) - 1);
}

inline void DecodePolicySwitch(const PolicySwitchPacket &packet,
        robot_base::PolicySwitchStatus *status) {
    status->sequence = packet.sequence;
    status->phase = static_cast<robot_base::PolicySwitchStatus::Phase>(packet.phase);
    status->policy = DecodeText(packet.policy);
    status->detail = DecodeText(packet.detail);
}

/** @brief 接管掩码不得包含 num_dof 以外的关节；调用前须已确认 num_dof 在有效范围内。 */
inline bool ValidExternalJointMask(uint64_t mask, int num_dof) {
    return num_dof == kMaxDof || (mask >> num_dof) == 0;
}

inline bool CanEncodeRobotState(const robot_base::RobotData &state,
        const robot_base::FaultStatus &fault) {
    if (state.num_dof <= 0 || state.num_dof > kMaxDof ||
        state.joint_pos.size() != static_cast<std::size_t>(state.num_dof) ||
        state.joint_vel.size() != static_cast<std::size_t>(state.num_dof) ||
        (!state.joint_torque.empty() &&
            state.joint_torque.size() != static_cast<std::size_t>(state.num_dof)) ||
        (!state.joint_temperature.empty() &&
            state.joint_temperature.size() != static_cast<std::size_t>(state.num_dof)) ||
        (!state.joint_error.empty() &&
            state.joint_error.size() != static_cast<std::size_t>(state.num_dof)) ||
        !std::isfinite(state.time) || state.time < 0.0 || !AllFinite(state.rpy) ||
        !AllFinite(state.gyro) || !AllFinite(state.acceleration) ||
        !AllFinite(state.base_pos) || !AllFinite(state.base_quat) ||
        !AllFinite(state.base_vel) || !AllFinite(state.joint_pos) ||
        !AllFinite(state.joint_vel) || !AllFinite(state.joint_torque) ||
        !AllFinite(state.joint_temperature) || !CanEncodeFault(fault) ||
        !robot_base::IsValidRuntimeEnvironment(state.environment) ||
        state.aux_joint_pos.size() > static_cast<std::size_t>(kMaxAux) ||
        state.aux_joint_vel.size() != state.aux_joint_pos.size() ||
        !AllFinite(state.aux_joint_pos) || !AllFinite(state.aux_joint_vel) ||
        !ValidExternalJointMask(state.external_joint_mask, state.num_dof) ||
        (state.external_joint_mask != 0 &&
            (state.applied_target_pos.size() != static_cast<std::size_t>(state.num_dof) ||
                !AllFinite(state.applied_target_pos))) ||
        !CanEncodeInteractionStatus(state.task) ||
        state.task_detail.find('\0') != std::string::npos) {
        return false;
    }
    double quaternion_norm_squared = 0.0;
    for (double value : state.base_quat) quaternion_norm_squared += value * value;
    return quaternion_norm_squared > 1.0e-12;
}

inline bool CanEncodeControl(const robot_base::ControlCmd &command) {
    const std::size_t num_dof = command.target_pos.size();
    if (num_dof == 0 || num_dof > static_cast<std::size_t>(kMaxDof) ||
        command.target_vel.size() != num_dof || command.kp.size() != num_dof ||
        command.kd.size() != num_dof ||
        (!command.target_torque.empty() && command.target_torque.size() != num_dof) ||
        !ValidControlModeValue(static_cast<int8_t>(command.mode)) ||
        !robot_base::IsValidActuationMode(command.actuation_mode) ||
        !AllFinite(command.target_pos) || !AllFinite(command.target_vel) ||
        !AllFinite(command.target_torque) || !AllFinite(command.kp) ||
        !AllFinite(command.kd) ||
        command.aux_target_pos.size() > static_cast<std::size_t>(kMaxAux) ||
        !AllFinite(command.aux_target_pos) ||
        !CanEncodeInteractionRequest(command.task)) {
        return false;
    }
    for (std::size_t i = 0; i < num_dof; ++i) {
        if (command.kp[i] < 0.0 || command.kd[i] < 0.0) return false;
    }
    return true;
}

inline bool CanEncodeCommand(const robot_base::Command &command) {
    return ValidCommandKey(command.key) && std::isfinite(command.vx) &&
        std::isfinite(command.vy) && std::isfinite(command.wz) &&
        command.switch_policy.size() < kPolicyNameLength &&
        command.switch_policy.find('\0') == std::string::npos &&
        CanEncodeInteractionRequest(command.interaction) &&
        CanEncodePlannerRequest(command.planner);
}

inline bool CanEncodeStatus(const robot_base::ControlStatus &status,
        const robot_base::FaultStatus &fault) {
    return ValidControlModeValue(static_cast<int8_t>(status.mode)) &&
        std::isfinite(status.vx) && std::isfinite(status.vy) &&
        std::isfinite(status.wz) && std::isfinite(status.rl_frequency_hz) &&
        status.rl_frequency_hz >= 0.0f &&
        status.active_policy.size() < kPolicyNameLength &&
        status.active_policy.find('\0') == std::string::npos &&
        CanEncodeInteractionStatus(status.interaction) &&
        CanEncodePolicySwitch(status.policy_switch) &&
        robot_base::IsValidRuntimeEnvironment(status.environment) &&
        CanEncodePlannerStatus(status.planner) &&
        CanEncodeFault(fault);
}

inline bool ValidHmiCmdPacket(const HmiCmdPacket &packet) {
    const bool seat_release = packet.key == HmiCmdPacket::kSeatRelease &&
        !packet.switch_policy[0] && packet.policy_request_sequence != 0 &&
        packet.policy_request_sequence <= UINT32_MAX;
    return ValidHeader(packet.header, MsgType::HMI_CMD) &&
        (ValidCommandKey(packet.key) || seat_release) && std::isfinite(packet.vx) &&
        std::isfinite(packet.vy) && std::isfinite(packet.wz) &&
        HasNullTerminator(packet.switch_policy) &&
        ValidInteractionOperationValue(packet.interaction_operation) &&
        HasNullTerminator(packet.interaction_action) &&
        CanEncodeInteractionRequest({
            packet.interaction_sequence,
            static_cast<robot_base::InteractionRequest::Operation>(
                packet.interaction_operation),
            DecodeText(packet.interaction_action)}) &&
        ValidPlannerOperationValue(packet.planner_operation) &&
        HasNullTerminator(packet.planner_name) &&
        HasNullTerminator(packet.planner_argument) &&
        CanEncodePlannerRequest({
            packet.planner_sequence,
            static_cast<robot_base::PlannerRequest::Operation>(packet.planner_operation),
            DecodeText(packet.planner_name), DecodeText(packet.planner_argument)});
}

/** @brief 读出任务状态；调用前须已确认 task_action 有结尾符。 */
inline robot_base::InteractionStatus DecodeTaskStatus(const RobotStatePacket &packet) {
    return {packet.task_sequence, packet.task_request_accepted != 0,
        static_cast<robot_base::InteractionStatus::Phase>(packet.task_phase),
        packet.task_progress, DecodeText(packet.task_action)};
}

/** @brief 读出任务请求；调用前须已确认 task_action 有结尾符。 */
inline robot_base::InteractionRequest DecodeTaskRequest(const ControlCmdPacket &packet) {
    return {packet.task_sequence,
        static_cast<robot_base::InteractionRequest::Operation>(packet.task_operation),
        DecodeText(packet.task_action)};
}

inline bool ValidRobotStatePacket(const RobotStatePacket &packet) {
    if (!ValidHeader(packet.header, MsgType::ROBOT_STATE) ||
        packet.num_dof <= 0 || packet.num_dof > kMaxDof ||
        !std::isfinite(packet.time) || packet.time < 0.0 ||
        !AllFinite(packet.rpy) || !AllFinite(packet.gyro) ||
        !AllFinite(packet.acceleration) || !AllFinite(packet.base_pos) ||
        !AllFinite(packet.base_quat) || !AllFinite(packet.base_vel) ||
        !FinitePrefix(packet.joint_pos, packet.num_dof) ||
        !FinitePrefix(packet.joint_vel, packet.num_dof) ||
        !FinitePrefix(packet.joint_torque, packet.num_dof) ||
        !FinitePrefix(packet.joint_temperature, packet.num_dof) ||
        !ValidFaultPacket(packet.fault) || !ValidEnvironmentValue(packet.environment) ||
        packet.num_aux < 0 || packet.num_aux > kMaxAux ||
        !FinitePrefix(packet.aux_joint_pos, packet.num_aux) ||
        !FinitePrefix(packet.aux_joint_vel, packet.num_aux) ||
        !ValidExternalJointMask(packet.external_joint_mask, packet.num_dof) ||
        !FinitePrefix(packet.applied_target_pos, packet.num_dof) ||
        packet.task_request_accepted > 1 || !HasNullTerminator(packet.task_action) ||
        !HasNullTerminator(packet.task_detail) ||
        !CanEncodeInteractionStatus(DecodeTaskStatus(packet))) {
        return false;
    }
    double quaternion_norm_squared = 0.0;
    for (double value : packet.base_quat)
        quaternion_norm_squared += value * value;
    return quaternion_norm_squared > 1.0e-12;
}

inline bool ValidControlCmdPacket(const ControlCmdPacket &packet) {
    if (!ValidHeader(packet.header, MsgType::CONTROL_CMD) ||
        packet.num_dof <= 0 || packet.num_dof > kMaxDof || packet.enable > 1 ||
        !ValidControlModeValue(packet.control_mode) ||
        !robot_base::IsValidActuationMode(
            static_cast<robot_base::ActuationMode>(packet.actuation_mode)) ||
        !FinitePrefix(packet.target_pos, packet.num_dof) ||
        !FinitePrefix(packet.target_vel, packet.num_dof) ||
        !FinitePrefix(packet.target_torque, packet.num_dof) ||
        !FinitePrefix(packet.kp, packet.num_dof) ||
        !FinitePrefix(packet.kd, packet.num_dof) ||
        packet.num_aux < 0 || packet.num_aux > kMaxAux ||
        !FinitePrefix(packet.aux_target_pos, packet.num_aux) ||
        !HasNullTerminator(packet.task_action) ||
        !CanEncodeInteractionRequest(DecodeTaskRequest(packet))) {
        return false;
    }
    for (int i = 0; i < packet.num_dof; ++i) {
        if (packet.kp[i] < 0.0 || packet.kd[i] < 0.0) return false;
    }
    return true;
}

/** @brief 写入任务状态；调用前须已通过 CanEncodeRobotState。过长的原因文本会截断。 */
inline void EncodeTaskStatus(const robot_base::RobotData &state, RobotStatePacket *packet) {
    packet->task_sequence = state.task.sequence;
    packet->task_request_accepted = state.task.request_accepted ? 1 : 0;
    packet->task_phase = static_cast<uint8_t>(state.task.phase);
    packet->task_progress = state.task.progress;
    std::strncpy(packet->task_action, state.task.action.c_str(), sizeof(packet->task_action) - 1);
    std::strncpy(packet->task_detail, state.task_detail.c_str(), sizeof(packet->task_detail) - 1);
}

/** @brief 写入任务请求；调用前须已通过 CanEncodeControl。 */
inline void EncodeTaskRequest(const robot_base::ControlCmd &command, ControlCmdPacket *packet) {
    packet->task_sequence = command.task.sequence;
    packet->task_operation = static_cast<uint8_t>(command.task.operation);
    std::strncpy(packet->task_action, command.task.action.c_str(), sizeof(packet->task_action) - 1);
}

/** @brief 写入附属关节状态；调用前须已通过 CanEncodeRobotState。 */
inline void EncodeAuxiliaryState(const robot_base::RobotData &state, RobotStatePacket *packet) {
    packet->num_aux = static_cast<int32_t>(state.aux_joint_pos.size());
    std::copy(state.aux_joint_pos.begin(), state.aux_joint_pos.end(), packet->aux_joint_pos);
    std::copy(state.aux_joint_vel.begin(), state.aux_joint_vel.end(), packet->aux_joint_vel);
}

/** @brief 读出附属关节状态；调用前须已通过 ValidRobotStatePacket。 */
inline void DecodeAuxiliaryState(const RobotStatePacket &packet, robot_base::RobotData *state) {
    state->aux_joint_pos.assign(packet.aux_joint_pos, packet.aux_joint_pos + packet.num_aux);
    state->aux_joint_vel.assign(packet.aux_joint_vel, packet.aux_joint_vel + packet.num_aux);
}

/** @brief 写入外部接管和落地准备；调用前须已通过 CanEncodeRobotState。 */
inline void EncodeTakeoverState(const robot_base::RobotData &state, RobotStatePacket *packet) {
    packet->external_joint_mask = state.external_joint_mask;
    if (state.external_joint_mask != 0) {
        std::copy(state.applied_target_pos.begin(), state.applied_target_pos.end(),
            packet->applied_target_pos);
    }
}

/** @brief 读出外部接管和落地准备；调用前须已通过 ValidRobotStatePacket。 */
inline void DecodeTakeoverState(const RobotStatePacket &packet, robot_base::RobotData *state) {
    state->external_joint_mask = packet.external_joint_mask;
    state->applied_target_pos.assign(packet.applied_target_pos,
        packet.applied_target_pos + (packet.external_joint_mask != 0 ? packet.num_dof : 0));
}

/** @brief 写入附属关节目标；调用前须已通过 CanEncodeControl。 */
inline void EncodeAuxiliaryTargets(const robot_base::ControlCmd &command, ControlCmdPacket *packet) {
    packet->num_aux = static_cast<int32_t>(command.aux_target_pos.size());
    std::copy(command.aux_target_pos.begin(), command.aux_target_pos.end(), packet->aux_target_pos);
}

/** @brief 读出附属关节目标；调用前须已通过 ValidControlCmdPacket。 */
inline void DecodeAuxiliaryTargets(const ControlCmdPacket &packet, robot_base::ControlCmd *command) {
    command->aux_target_pos.assign(packet.aux_target_pos, packet.aux_target_pos + packet.num_aux);
}

inline void EncodePlannerRequest(const robot_base::PlannerRequest &request,
        HmiCmdPacket *packet) {
    packet->planner_sequence = request.sequence;
    packet->planner_operation = static_cast<uint8_t>(request.operation);
    std::strncpy(packet->planner_name, request.planner.c_str(),
        sizeof(packet->planner_name) - 1);
    std::strncpy(packet->planner_argument, request.argument.c_str(),
        sizeof(packet->planner_argument) - 1);
}

inline void DecodePlannerRequest(const HmiCmdPacket &packet,
        robot_base::PlannerRequest *request) {
    request->sequence = packet.planner_sequence;
    request->operation =
        static_cast<robot_base::PlannerRequest::Operation>(packet.planner_operation);
    request->planner = DecodeText(packet.planner_name);
    request->argument = DecodeText(packet.planner_argument);
}

inline void EncodePlannerStatus(const robot_base::PlannerStatus &status,
        PlannerStatusPacket *packet) {
    *packet = {};
    packet->sequence = status.sequence;
    packet->request_accepted = status.request_accepted ? 1 : 0;
    packet->phase = static_cast<uint8_t>(status.phase);
    std::strncpy(packet->planner, status.planner.c_str(), sizeof(packet->planner) - 1);
    packet->progress = status.progress;
    packet->plan_count = status.plan_count;
    packet->plan_rate_hz = status.plan_rate_hz;
    packet->last_plan_ms = status.last_plan_ms;
    packet->reference_remaining_s = status.reference_remaining_s;
    const auto detail = DetailForPacket(status.detail);
    std::strncpy(packet->detail, detail.c_str(), sizeof(packet->detail) - 1);
}

inline void DecodePlannerStatus(const PlannerStatusPacket &packet,
        robot_base::PlannerStatus *status) {
    status->sequence = packet.sequence;
    status->request_accepted = packet.request_accepted != 0;
    status->phase = static_cast<robot_base::PlannerStatus::Phase>(packet.phase);
    status->planner = DecodeText(packet.planner);
    status->progress = packet.progress;
    status->plan_count = packet.plan_count;
    status->plan_rate_hz = packet.plan_rate_hz;
    status->last_plan_ms = packet.last_plan_ms;
    status->reference_remaining_s = packet.reference_remaining_s;
    status->detail = DecodeText(packet.detail);
}

inline bool ValidPlannerStatusPacket(const PlannerStatusPacket &packet) {
    if (packet.request_accepted > 1 || !ValidPlannerPhaseValue(packet.phase) ||
        !HasNullTerminator(packet.planner) || !HasNullTerminator(packet.detail)) {
        return false;
    }
    robot_base::PlannerStatus status;
    DecodePlannerStatus(packet, &status);
    return CanEncodePlannerStatus(status);
}

inline bool ValidControlStatusPacket(const ControlStatusPacket &packet) {
    return ValidHeader(packet.header, MsgType::CONTROL_STATUS) &&
        ValidControlModeValue(packet.control_mode) && packet.readiness <= 7 &&
        packet.hmi_connected <= 1 && ValidEnvironmentValue(packet.environment) &&
        std::isfinite(packet.vx) && std::isfinite(packet.vy) &&
        std::isfinite(packet.wz) && std::isfinite(packet.rl_frequency_hz) &&
        packet.rl_frequency_hz >= 0.0f && HasNullTerminator(packet.active_policy) &&
        packet.interaction_request_accepted <= 1 &&
        ValidInteractionPhaseValue(packet.interaction_phase) &&
        std::isfinite(packet.interaction_progress) &&
        HasNullTerminator(packet.interaction_action) &&
        CanEncodeInteractionStatus({
            packet.interaction_sequence,
            packet.interaction_request_accepted != 0,
            static_cast<robot_base::InteractionStatus::Phase>(
                packet.interaction_phase),
            packet.interaction_progress,
            DecodeText(packet.interaction_action)}) &&
        ValidPolicySwitchPacket(packet.policy_switch) && ValidFaultPacket(packet.fault) &&
        ValidPlannerStatusPacket(packet.planner);
}

inline void EncodeFault(
        const robot_base::FaultStatus &source, FaultPacket *destination) {
    if (!destination) return;
    *destination = {};
    destination->active = source.active ? 1 : 0;
    destination->latched = source.latched ? 1 : 0;
    destination->source = static_cast<uint8_t>(source.source);
    destination->code = static_cast<int16_t>(source.code);
    destination->native_code = source.native_code;
    destination->sequence = source.sequence;
    destination->timestamp_s = source.timestamp_s;
    const std::string detail = DetailForPacket(source.detail);
    std::memcpy(destination->detail, detail.data(), detail.size());
}

inline bool DecodeFault(
        const FaultPacket &source, robot_base::FaultStatus *destination) {
    if (!destination) return false;
    if (!ValidFaultPacket(source)) return false;
    const auto fault_source = static_cast<robot_base::FaultSource>(source.source);
    const auto fault_code = static_cast<robot_base::FaultCode>(source.code);
    destination->active = source.active != 0;
    destination->latched = source.latched != 0;
    destination->source = fault_source;
    destination->code = fault_code;
    destination->native_code = source.native_code;
    destination->sequence = source.sequence;
    destination->timestamp_s = source.timestamp_s;
    const auto detail_end = std::find(
        std::begin(source.detail), std::end(source.detail), '\0');
    destination->detail.assign(source.detail, detail_end);
    return true;
}

}  // namespace transport

#endif  // TRANSPORT_PACKET_H
