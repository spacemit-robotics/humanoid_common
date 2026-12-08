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
#include <utility>
#include <vector>

namespace transport {
namespace {

static_assert(sizeof(HmiCmdPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(RobotStatePacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(ControlCmdPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(ControlStatusPacket) <= transport_dds::kMaxPacketSize);
static_assert(sizeof(RobotFeedbackPacket) <= transport_dds::kMaxPacketSize);

constexpr char kThreadName[] = "transport_dds";

template <typename T>
T DdsSetting(const robot_base::YamlFile &yaml, const std::string &key, const T &fallback) {
    const auto path = "transport.dds." + key;
    if (const auto value = yaml.Read<T>(path)) return *value;
    if (yaml.Contains(path)) throw std::runtime_error("配置类型错误: " + path);
    return fallback;
}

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
    if (participant_) {
        std::cerr << "[transport_dds] 已经初始化\n";
        return false;
    }
    const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
#ifdef HAS_CYCLONEDDS
    const std::string default_impl = "cyclonedds";
#else
    const std::string default_impl = "fastdds";
#endif
    std::string implementation, prefix;
    transport_dds::DdsConfig config;
    const auto create = [&] {
        implementation = DdsSetting(yaml_file, "implementation", default_impl);
        prefix = DdsSetting(yaml_file, "prefix", yaml_file.Read<std::string>("robot_base.name").value_or(""));
        if (!IsValidPrefix(prefix))
            throw std::runtime_error("请设置 transport.dds.prefix 或 robot_base.name，只能包含字母、数字和下划线");
        config.domain_id = DdsSetting(yaml_file, "domain_id", config.domain_id);
        config.interface_ip = DdsSetting(yaml_file, "interface", config.interface_ip);
        config.peers = DdsSetting(yaml_file, "peers", config.peers);
        auto participant = transport_dds::CreateParticipant(implementation, config);
        decltype(writers_) writers;
        decltype(readers_) readers;
        for (const auto channel : WriterChannels(role))
            writers[static_cast<std::size_t>(channel)] = participant->CreateWriter(TopicName(prefix, channel));
        for (const auto channel : ReaderChannels(role))
            readers[static_cast<std::size_t>(channel)] = participant->CreateReader(TopicName(prefix, channel));
        participant_ = std::move(participant);
        writers_ = std::move(writers);
        readers_ = std::move(readers);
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
