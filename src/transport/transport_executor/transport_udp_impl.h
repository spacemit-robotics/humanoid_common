/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_udp_impl.h
 * @brief UDP 传输实现（内部头文件，不对外暴露）
 */
#ifndef TRANSPORT_UDP_IMPL_H
#define TRANSPORT_UDP_IMPL_H

#include <cstddef>
#include <memory>
#include <string>

#include "transport_packet_impl.h"
#include "udp_transport.h"
namespace transport {

/**
 * @brief UDP 传输实现
 *
 * 每个通道一个 UDP 端口，收发 transport_packet.h 定义的数据包。
 */
class TransportUdpImpl : public TransportPacketImpl {
public:
    TransportUdpImpl();
    ~TransportUdpImpl() override;

    bool Init(const std::string& yaml_path, Role role) override;

private:
    bool SendPacket(Channel channel, const void *data, std::size_t size) override;
    std::size_t RecvPacket(Channel channel, void *data, std::size_t capacity) override;
    transport_udp::Udp *Sender(Channel channel) const;
    transport_udp::Udp *Receiver(Channel channel) const;

    // ==================== 成员变量 ====================

    Role role_ = Role::DRIVER;

    // Driver: state_sender_ + control_receiver_
    // Control: state_receiver_ + control_sender_ + hmi_receiver_ + status_sender_
    // Hmi: hmi_sender_ + status_receiver_
    std::unique_ptr<transport_udp::Udp> state_sender_;
    std::unique_ptr<transport_udp::Udp> state_receiver_;
    std::unique_ptr<transport_udp::Udp> control_sender_;
    std::unique_ptr<transport_udp::Udp> control_receiver_;
    std::unique_ptr<transport_udp::Udp> hmi_sender_;
    std::unique_ptr<transport_udp::Udp> hmi_receiver_;
    std::unique_ptr<transport_udp::Udp> status_sender_;
    std::unique_ptr<transport_udp::Udp> status_receiver_;

    std::unique_ptr<transport_udp::Udp> feedback_channel_;
};

}  // namespace transport

#endif  // TRANSPORT_UDP_IMPL_H
