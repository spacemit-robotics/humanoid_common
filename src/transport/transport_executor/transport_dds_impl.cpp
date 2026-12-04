/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_dds_impl.cpp
 * @brief DDS 传输实现
 *
 * 按角色建立各通道的 DDS 读写端；数据包的编解码见 transport_packet_impl.cpp。
 */

#include "transport_dds_impl.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace transport {
namespace {

static_assert(sizeof(HmiCmdPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(RobotStatePacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(ControlCmdPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(ControlStatusPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(RobotFeedbackPacket) <= transport_dds::kMaxPacketSize);

constexpr char kThreadName[] = "transport_dds";

std::string TopicName(const std::string &prefix, Channel channel) {
    static constexpr const char *kNames[] = {"state", "control", "hmi", "status", "feedback"};
    return "hmrs_" + prefix + "_" + kNames[static_cast<std::size_t>(channel)];
}

std::vector<Channel> WriterChannels(Role role) {
    switch (role) {
        case Role::DRIVER: return {Channel::STATE, Channel::FEEDBACK};
        case Role::CONTROL: return {Channel::CONTROL, Channel::STATUS};
        case Role::HMI: return {Channel::HMI};
    }
    return {};
}

std::vector<Channel> ReaderChannels(Role role) {
    switch (role) {
        case Role::DRIVER: return {Channel::CONTROL};
        case Role::CONTROL: return {Channel::STATE, Channel::HMI};
        case Role::HMI: return {Channel::STATUS, Channel::FEEDBACK};
    }
    return {};
}

bool IsValidPrefix(const std::string &prefix) {
    return !prefix.empty() && std::all_of(prefix.begin(), prefix.end(),
        [](unsigned char c) { return std::isalnum(c) || c == '_'; });
}

}  // namespace

bool TransportDdsImpl::Init(const std::string &yaml_path, Role role) {
    const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
    const std::string section = "transport.dds";
    const auto implementation =
        yaml_file.Read<std::string>(section + ".implementation").value_or("cyclonedds");
    const auto prefix = yaml_file.Read<std::string>(section + ".prefix").value_or("robot_name");
    transport_dds::DdsConfig config;
    config.domain_id = yaml_file.Read<int>(section + ".domain_id").value_or(config.domain_id);
    config.interface_ip =
        yaml_file.Read<std::string>(section + ".interface").value_or(config.interface_ip);
    config.peers = yaml_file.Read<std::vector<std::string>>(section + ".peers").value_or(config.peers);

    const auto create = [&] {
        if (!IsValidPrefix(prefix))
            throw std::runtime_error("prefix 只能包含字母、数字和下划线: " + prefix);
        participant_ = transport_dds::CreateParticipant(implementation, config);
        for (const auto channel : WriterChannels(role))
            writers_[static_cast<std::size_t>(channel)] =
                participant_->CreateWriter(TopicName(prefix, channel));
        for (const auto channel : ReaderChannels(role))
            readers_[static_cast<std::size_t>(channel)] =
                participant_->CreateReader(TopicName(prefix, channel));
    };

    // 调用线程可能已绑定到控制核并使用实时调度。DDS 后台线程继承创建者的设置，
    // 所以在单独的线程里创建，默认使用进程启动时的 CPU 集合和普通调度。
    const auto thread_config = yaml_file.Contains(std::string("robot_base.threads.") + kThreadName)
        ? robot_base::ThreadLoop::FromYaml(yaml_file, kThreadName)
        : robot_base::ThreadLoop::Background(kThreadName);
    std::string error;
    std::thread([&] {
        try {
            thread_config.Apply();
            create();
        } catch (const std::exception &exception) {
            error = exception.what();
        }
    }).join();
    if (!error.empty()) {
        std::cerr << "[transport_dds] 初始化失败: " << error << "\n";
        return false;
    }
    if (role == Role::DRIVER) EnableFeedback(yaml_file);
    std::cout << "[transport_dds] " << implementation << " domain=" << config.domain_id
        << " interface=" << config.interface_ip << " prefix=" << prefix << "\n";
    return true;
}

bool TransportDdsImpl::SendPacket(Channel channel, const void *data, std::size_t size) {
    const auto &writer = writers_[static_cast<std::size_t>(channel)];
    return writer && writer->Write(data, size);
}

std::size_t TransportDdsImpl::RecvPacket(Channel channel, void *data, std::size_t capacity) {
    const auto &reader = readers_[static_cast<std::size_t>(channel)];
    return reader ? reader->Read(data, capacity) : 0;
}

}  // namespace transport

/// 供 transport_executor.cpp 加载后调用，返回的对象由调用方释放
extern "C" transport::TransportBaseV2 *CreateDdsTransport() {
    return new transport::TransportDdsImpl();
}
