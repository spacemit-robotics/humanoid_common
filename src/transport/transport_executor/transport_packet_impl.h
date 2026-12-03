/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_packet_impl.h
 * @brief 各传输方式共用的数据包编解码（内部头文件，不对外暴露）
 */
#ifndef TRANSPORT_PACKET_IMPL_H
#define TRANSPORT_PACKET_IMPL_H

#include <cstddef>
#include <cstdint>

#include "feedback_sampler.h"
#include "transport_executor.h"

namespace transport {

/**
 * @brief 传输通道
 */
enum class Channel : uint8_t {
    STATE,     ///< Driver → Control
    CONTROL,   ///< Control → Driver
    HMI,       ///< HMI → Control
    STATUS,    ///< Control → HMI
    FEEDBACK,  ///< Driver → HMI
};

/**
 * @brief 数据包编解码基类
 *
 * 在 robot_base 类型与 transport_packet.h 的 POD 数据包之间转换并校验，
 * 各传输方式只实现 Init 和字节流收发。
 */
class TransportPacketImpl : public TransportBaseV2 {
public:
    void SendState(const robot_base::RobotData& state) override;
    bool RecvState(robot_base::RobotData& state) override;

    void SendControl(const robot_base::ControlCmd& cmd) override;
    bool RecvControl(robot_base::ControlCmd& cmd) override;

    void SendCommand(const robot_base::Command& cmd) override;
    bool RecvCommand(robot_base::Command& cmd) override;

    void SendStatus(const robot_base::ControlStatus& status) override;
    bool RecvStatus(robot_base::ControlStatus& status) override;

    bool SendStateV2(const robot_base::RobotData &state,
        const robot_base::FaultStatus &fault) override;
    bool RecvStateV2(robot_base::RobotData &state,
        robot_base::FaultStatus &fault) override;
    bool SendControlV2(const robot_base::ControlCmd &cmd) override;
    bool SendCommandV2(const robot_base::Command &cmd,
        uint64_t acknowledge_fault_sequence) override;
    bool RecvCommandV2(robot_base::Command &cmd,
        uint64_t &acknowledge_fault_sequence) override;
    bool SendStatusV2(const robot_base::ControlStatus &status,
        const robot_base::FaultStatus &fault) override;
    bool RecvStatusV2(robot_base::ControlStatus &status,
        robot_base::FaultStatus &fault) override;

    bool RecvFeedback(robot_base::RobotFeedback &feedback) override;

protected:
    /** @brief 发送一个完整数据包；本角色没有该发送通道或发送失败时返回 false。 */
    virtual bool SendPacket(Channel channel, const void *data, std::size_t size) = 0;

    /** @brief 非阻塞接收一个数据包，返回字节数；没有新数据时返回 0。 */
    virtual std::size_t RecvPacket(Channel channel, void *data, std::size_t capacity) = 0;

    /** @brief 发送关节和 IMU 反馈，默认只发送有效关节的部分。 */
    virtual void SendFeedback(const RobotFeedbackPacket &packet);

    /** @brief Driver 的反馈通道可用后调用，SendStateV2 随后按 hmi.status_hz 发送反馈。 */
    void EnableFeedback(const robot_base::YamlFile &yaml_file);

private:
    bool feedback_enabled_ = false;
    FeedbackSampler feedback_sampler_;
    uint32_t state_seq_ = 0;
    uint32_t control_seq_ = 0;
    uint32_t hmi_seq_ = 0;
    uint32_t status_seq_ = 0;
};

}  // namespace transport

#endif  // TRANSPORT_PACKET_IMPL_H
