/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_shm_impl.cpp
 * @brief SHM 传输实现
 *
 * 按角色建立各通道的共享内存；数据包的编解码见 transport_packet_impl.cpp。
 */

#include "transport_shm_impl.h"

#include <iostream>
#include <memory>
#include <string>

namespace transport {

TransportShmImpl::TransportShmImpl() = default;
TransportShmImpl::~TransportShmImpl() = default;

bool TransportShmImpl::Init(const std::string& yaml_path, Role role) {
    role_ = role;

    // 读取传输配置
    robot_base::YamlFile yaml_file = robot_base::YamlFile::Load(yaml_path);
    std::string prefix = "robot_name";
    uint32_t capacity = 4;
    uint32_t slot_size = 4096;

    const std::string shm_prefix = "transport.shm";
    prefix = yaml_file.Read<std::string>(shm_prefix + ".prefix").value_or(prefix);
    capacity =
        static_cast<uint32_t>(yaml_file.Read<int>(shm_prefix + ".capacity").value_or(capacity));
    slot_size =
        static_cast<uint32_t>(yaml_file.Read<int>(shm_prefix + ".slot_size").value_or(slot_size));

    if (role == Role::DRIVER || role == Role::HMI) {
        transport_shm::ShmConfig cfg;
        cfg.role = role == Role::DRIVER ? transport_shm::Role::WRITER : transport_shm::Role::READER;
        cfg.channel_name = "/hmrs_" + prefix + "_feedback";
        cfg.capacity = capacity;
        cfg.slot_size = sizeof(RobotFeedbackPacket);
        cfg.create_if_not_exist = true;
        if (role == Role::HMI) feedback_reader_config_ = cfg;
        feedback_channel_ = std::make_unique<transport_shm::Shm>();
        if (!feedback_channel_->Init(cfg)) {
            feedback_channel_.reset();
            std::cerr << "[transport_shm] optional robot feedback unavailable\n";
        }
    }
    if (role == Role::DRIVER && feedback_channel_) EnableFeedback(yaml_file);

    if (role == Role::DRIVER) {
        // Driver: 写状态
        state_writer_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig sc;
        sc.channel_name = "/hmrs_" + prefix + "_state";
        sc.role = transport_shm::Role::WRITER;
        sc.capacity = capacity;
        sc.slot_size = slot_size;
        if (!state_writer_->Init(sc)) {
            std::cerr << "[transport_shm] state_writer 初始化失败\n";
            return false;
        }

        // Driver: 读控制
        control_reader_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig cc;
        cc.channel_name = "/hmrs_" + prefix + "_control";
        cc.role = transport_shm::Role::READER;
        cc.capacity = capacity;
        cc.slot_size = slot_size;
        cc.create_if_not_exist = true;  // Reader 也可创建，支持任意启动顺序
        if (!control_reader_->Init(cc)) {
            std::cerr << "[transport_shm] control_reader 初始化失败\n";
            return false;
        }

    } else if (role == Role::CONTROL) {
        // Control: 读状态
        state_reader_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig sc;
        sc.channel_name = "/hmrs_" + prefix + "_state";
        sc.role = transport_shm::Role::READER;
        sc.capacity = capacity;
        sc.slot_size = slot_size;
        sc.create_if_not_exist = true;  // Reader 也可创建，支持任意启动顺序
        if (!state_reader_->Init(sc)) {
            std::cerr << "[transport_shm] state_reader 初始化失败\n";
            return false;
        }

        // Control: 写控制
        control_writer_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig cc;
        cc.channel_name = "/hmrs_" + prefix + "_control";
        cc.role = transport_shm::Role::WRITER;
        cc.capacity = capacity;
        cc.slot_size = slot_size;
        if (!control_writer_->Init(cc)) {
            std::cerr << "[transport_shm] control_writer 初始化失败\n";
            return false;
        }

        // Control: 读 HMI
        hmi_reader_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig hc;
        hc.channel_name = "/hmrs_" + prefix + "_hmi";
        hc.role = transport_shm::Role::READER;
        hc.capacity = capacity;
        hc.slot_size = slot_size;
        hc.create_if_not_exist = true;  // Reader 也可创建，支持任意启动顺序
        if (!hmi_reader_->Init(hc)) {
            std::cerr << "[transport_shm] hmi_reader 初始化失败\n";
            return false;
        }

        // Control: 写运行状态
        status_writer_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig ss;
        ss.channel_name = "/hmrs_" + prefix + "_status";
        ss.role = transport_shm::Role::WRITER;
        ss.capacity = capacity;
        ss.slot_size = slot_size;
        if (!status_writer_->Init(ss)) {
            std::cerr << "[transport_shm] status_writer 初始化失败\n";
            return false;
        }

    } else if (role == Role::HMI) {
        // Hmi: 写 HMI
        hmi_writer_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig hc;
        hc.channel_name = "/hmrs_" + prefix + "_hmi";
        hc.role = transport_shm::Role::WRITER;
        hc.capacity = capacity;
        hc.slot_size = slot_size;
        if (!hmi_writer_->Init(hc)) {
            std::cerr << "[transport_shm] hmi_writer 初始化失败\n";
            return false;
        }

        // Hmi: 读 Control 运行状态
        status_reader_ = std::make_unique<transport_shm::Shm>();
        transport_shm::ShmConfig sr;
        sr.channel_name = "/hmrs_" + prefix + "_status";
        sr.role = transport_shm::Role::READER;
        sr.capacity = capacity;
        sr.slot_size = slot_size;
        sr.create_if_not_exist = true;
        if (!status_reader_->Init(sr)) {
            std::cerr << "[transport_shm] status_reader 初始化失败\n";
            return false;
        }
    }

    return true;
}

// ==================== 数据包收发 ====================

bool TransportShmImpl::SendPacket(Channel channel, const void *data, std::size_t size) {
    transport_shm::Shm *writer = nullptr;
    switch (channel) {
        case Channel::STATE: writer = state_writer_.get(); break;
        case Channel::CONTROL: writer = control_writer_.get(); break;
        case Channel::HMI: writer = hmi_writer_.get(); break;
        case Channel::STATUS: writer = status_writer_.get(); break;
        case Channel::FEEDBACK: writer = feedback_channel_.get(); break;
    }
    return writer && writer->Write(data, size);
}

std::size_t TransportShmImpl::RecvPacket(Channel channel, void *data, std::size_t capacity) {
    transport_shm::Shm *reader = nullptr;
    switch (channel) {
        case Channel::STATE: reader = state_reader_.get(); break;
        case Channel::CONTROL: reader = control_reader_.get(); break;
        case Channel::HMI: reader = hmi_reader_.get(); break;
        case Channel::STATUS: reader = status_reader_.get(); break;
        case Channel::FEEDBACK: reader = feedback_channel_.get(); break;
    }
    std::size_t size = 0;
    return reader && reader->Read(data, capacity, size) ? size : 0;
}

void TransportShmImpl::SendFeedback(const RobotFeedbackPacket &packet) {
    (void)SendPacket(Channel::FEEDBACK, &packet, sizeof(packet));
}

bool TransportShmImpl::RecvFeedback(robot_base::RobotFeedback &feedback) {
    if (role_ != Role::HMI) return false;
    const auto now = std::chrono::steady_clock::now();
    if (now >= feedback_link_check_) {
        feedback_link_check_ = now + std::chrono::milliseconds(250);
        if (!feedback_channel_ || !feedback_channel_->IsLinked()) {
            feedback_channel_.reset();
            auto channel = std::make_unique<transport_shm::Shm>();
            if (channel->Init(feedback_reader_config_)) feedback_channel_ = std::move(channel);
        }
    }
    RobotFeedbackPacket packet{};
    if (RecvPacket(Channel::FEEDBACK, &packet, sizeof(packet)) != sizeof(packet)) return false;
    feedback = DecodeFeedback(packet);
    return true;
}

}  // namespace transport
