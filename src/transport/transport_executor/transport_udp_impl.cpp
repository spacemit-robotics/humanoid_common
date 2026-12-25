/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_udp_impl.cpp
 * @brief UDP 传输实现
 *
 * 按角色建立各通道的 UDP 端点；数据包的编解码见 transport_packet_impl.cpp。
 */

#include "transport_udp_impl.h"

#include <cerrno>
#include <iostream>
#include <memory>
#include <string>

namespace transport {

// UDP 默认超时（毫秒）
constexpr int kUdpTimeoutMs = 2;

TransportUdpImpl::TransportUdpImpl() = default;
TransportUdpImpl::~TransportUdpImpl() = default;

bool TransportUdpImpl::Init(const std::string& yaml_path, Role role) {
    role_ = role;

    // 读取传输配置
    robot_base::YamlFile yaml_file = robot_base::YamlFile::Load(yaml_path);
    std::string driver_ip = "127.0.0.1";
    std::string control_ip = "127.0.0.1";
    std::string hmi_ip = "127.0.0.1";
    int state_port = 8800;
    int control_port = 8801;
    int hmi_port = 8802;
    int status_port = 8803;

    const std::string udp_prefix = "transport.udp";
    const std::string legacy_ip = yaml_file.Read<std::string>(udp_prefix + ".ip").value_or("");
    driver_ip = yaml_file.Read<std::string>(udp_prefix + ".driver_ip")
                    .value_or(!legacy_ip.empty() ? legacy_ip : driver_ip);
    control_ip = yaml_file.Read<std::string>(udp_prefix + ".control_ip")
                    .value_or(!legacy_ip.empty() ? legacy_ip : control_ip);
    hmi_ip = yaml_file.Read<std::string>(udp_prefix + ".hmi_ip")
                    .value_or(!legacy_ip.empty() ? legacy_ip : driver_ip);
    state_port = yaml_file.Read<int>(udp_prefix + ".state_port").value_or(state_port);
    control_port = yaml_file.Read<int>(udp_prefix + ".control_port").value_or(control_port);
    hmi_port = yaml_file.Read<int>(udp_prefix + ".hmi_port").value_or(control_port + 1);
    status_port = yaml_file.Read<int>(udp_prefix + ".status_port").value_or(hmi_port + 1);

    if (role == Role::DRIVER || role == Role::HMI) {
        const int port = yaml_file.Read<int>(udp_prefix + ".feedback_port").value_or(0);
        if (port > 0 && port <= 65535 && port != control_port && port != state_port &&
            port != hmi_port && port != status_port) {
            transport_udp::UdpConfig cfg;
            cfg.role = role == Role::DRIVER ? transport_udp::Role::CLIENT : transport_udp::Role::SERVER;
            cfg.remote_ip = hmi_ip;
            cfg.remote_port = cfg.local_port = port;
            cfg.reuse_address = false;
            feedback_channel_ = std::make_unique<transport_udp::Udp>();
            if (!feedback_channel_->Init(cfg)) feedback_channel_.reset();
        }
        if (port != 0 && !feedback_channel_)
            std::cerr << "[transport_udp] optional robot feedback unavailable on port " << port << "\n";
    }
    if (role == Role::DRIVER && feedback_channel_) EnableFeedback(yaml_file);

    if (role == Role::DRIVER) {
        // Driver: 发送状态 → control_ip:state_port
        state_sender_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig sc;
        sc.role = transport_udp::Role::CLIENT;
        sc.remote_ip = control_ip;
        sc.remote_port = state_port;
        sc.timeout_ms = kUdpTimeoutMs;
        if (!state_sender_->Init(sc)) {
            std::cerr << "[transport_executor] state_sender 初始化失败\n";
            return false;
        }

        // Driver: 接收控制 ← 0.0.0.0:control_port
        control_receiver_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig rc;
        rc.role = transport_udp::Role::SERVER;
        rc.local_ip = "0.0.0.0";
        rc.local_port = control_port;
        rc.timeout_ms = kUdpTimeoutMs;
        if (!control_receiver_->Init(rc)) {
            std::cerr << "[transport_executor] control_receiver 初始化失败\n";
            return false;
        }

    } else if (role == Role::CONTROL) {
        // Control: 接收状态 ← 0.0.0.0:state_port
        state_receiver_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig sc;
        sc.role = transport_udp::Role::SERVER;
        sc.local_ip = "0.0.0.0";
        sc.local_port = state_port;
        sc.timeout_ms = kUdpTimeoutMs;
        if (!state_receiver_->Init(sc)) {
            std::cerr << "[transport_executor] state_receiver 初始化失败\n";
            return false;
        }

        // Control: 发送控制 → driver_ip:control_port
        control_sender_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig cc;
        cc.role = transport_udp::Role::CLIENT;
        cc.remote_ip = driver_ip;
        cc.remote_port = control_port;
        cc.timeout_ms = kUdpTimeoutMs;
        if (!control_sender_->Init(cc)) {
            std::cerr << "[transport_executor] control_sender 初始化失败\n";
            return false;
        }

        // Control: 接收 HMI ← 0.0.0.0:hmi_port
        hmi_receiver_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig hc;
        hc.role = transport_udp::Role::SERVER;
        hc.local_ip = "0.0.0.0";
        hc.local_port = hmi_port;
        hc.timeout_ms = kUdpTimeoutMs;
        if (!hmi_receiver_->Init(hc)) {
            std::cerr << "[transport_executor] hmi_receiver 初始化失败\n";
            return false;
        }

        // Control: 回传运行状态 → hmi_ip:status_port
        status_sender_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig ss;
        ss.role = transport_udp::Role::CLIENT;
        ss.remote_ip = hmi_ip;
        ss.remote_port = status_port;
        ss.timeout_ms = kUdpTimeoutMs;
        if (!status_sender_->Init(ss)) {
            std::cerr << "[transport_executor] status_sender 初始化失败\n";
            return false;
        }

    } else if (role == Role::HMI) {
        // Hmi: 发送 HMI → control_ip:hmi_port
        hmi_sender_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig hc;
        hc.role = transport_udp::Role::CLIENT;
        hc.remote_ip = control_ip;
        hc.remote_port = hmi_port;
        hc.timeout_ms = kUdpTimeoutMs;
        if (!hmi_sender_->Init(hc)) {
            std::cerr << "[transport_executor] hmi_sender 初始化失败\n";
            return false;
        }

        // Hmi: 接收 Control 运行状态 ← 0.0.0.0:status_port
        status_receiver_ = std::make_unique<transport_udp::Udp>();
        transport_udp::UdpConfig sr;
        sr.role = transport_udp::Role::SERVER;
        sr.local_ip = "0.0.0.0";
        sr.local_port = status_port;
        sr.timeout_ms = kUdpTimeoutMs;
        if (!status_receiver_->Init(sr)) {
            std::cerr << "[transport_executor] status_receiver 初始化失败\n";
            return false;
        }
    }

    return true;
}

// ==================== 数据包收发 ====================

transport_udp::Udp *TransportUdpImpl::Sender(Channel channel) const {
    switch (channel) {
        case Channel::STATE: return state_sender_.get();
        case Channel::CONTROL: return control_sender_.get();
        case Channel::HMI: return hmi_sender_.get();
        case Channel::STATUS: return status_sender_.get();
        case Channel::FEEDBACK: return feedback_channel_.get();
    }
    return nullptr;
}

transport_udp::Udp *TransportUdpImpl::Receiver(Channel channel) const {
    switch (channel) {
        case Channel::STATE: return state_receiver_.get();
        case Channel::CONTROL: return control_receiver_.get();
        case Channel::HMI: return hmi_receiver_.get();
        case Channel::STATUS: return status_receiver_.get();
        case Channel::FEEDBACK: return feedback_channel_.get();
    }
    return nullptr;
}

bool TransportUdpImpl::SendPacket(Channel channel, const void *data, std::size_t size) {
    auto *sender = Sender(channel);
    if (!sender) return false;
    // 仅仿真状态包允许一次有界重试。实机和控制指令始终保持非阻塞。
    const bool sim_state = channel == Channel::STATE && size == sizeof(RobotStatePacket) &&
        static_cast<const RobotStatePacket *>(data)->environment ==
            static_cast<uint8_t>(robot_base::RuntimeEnvironment::SIMULATION);
    const int sent = sender->Send(data, size, sim_state ? kUdpTimeoutMs : 0);
    if (sent < 0 && sim_state) {
        const int error = errno;
        std::cerr << "[transport_udp] simulation state send failed, errno=" << error << "\n";
    }
    return sent == static_cast<int>(size);
}

std::size_t TransportUdpImpl::RecvPacket(Channel channel, void *data, std::size_t capacity) {
    if (channel == Channel::FEEDBACK && role_ != Role::HMI) return 0;
    auto *receiver = Receiver(channel);
    const int size = receiver ? receiver->Recv(data, capacity) : 0;
    return size > 0 ? static_cast<std::size_t>(size) : 0;
}

}  // namespace transport
