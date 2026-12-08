/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file dds_transport.cpp
 * @brief DDS 配置校验与实现选择
 */

#include "dds_transport.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>

#include <memory>
#include <stdexcept>
#include <string>

namespace transport_dds {
namespace {

bool IsIpv4(const std::string &ip) {
    in_addr address{};
    return inet_pton(AF_INET, ip.c_str(), &address) == 1;
}

bool IsActiveInterface(const std::string &ip) {
    in_addr wanted{};
    if (inet_pton(AF_INET, ip.c_str(), &wanted) != 1) return false;
    ifaddrs *list = nullptr;
    if (getifaddrs(&list) != 0) throw std::runtime_error("无法枚举本机的网络接口");
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> interfaces(list, freeifaddrs);
    for (auto *it = interfaces.get(); it; it = it->ifa_next) {
        if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET || !(it->ifa_flags & IFF_UP)) continue;
        if (reinterpret_cast<const sockaddr_in *>(it->ifa_addr)->sin_addr.s_addr == wanted.s_addr) return true;
    }
    return false;
}

}  // namespace

bool IsLoopback(const std::string &ip) {
    return ip.rfind("127.", 0) == 0;
}

void Validate(const DdsConfig &config) {
    if (config.domain_id < 0 || config.domain_id > 232)
        throw std::runtime_error("domain_id 须在 0–232 之间: " + std::to_string(config.domain_id));
    if (!IsActiveInterface(config.interface_ip))
        throw std::runtime_error("interface 不是已启用的本机网卡 IPv4 地址: " + config.interface_ip);
    for (const auto &peer : config.peers) {
        if (!IsIpv4(peer)) throw std::runtime_error("peers 须为 IPv4 地址: " + peer);
        if (IsLoopback(config.interface_ip) && !IsLoopback(peer))
            throw std::runtime_error("interface 为回环地址时不能连接其他机器: " + peer);
    }
}

std::unique_ptr<Participant> CreateParticipant(
        const std::string &implementation, const DdsConfig &config) {
    Validate(config);
    if (implementation == "cyclonedds") {
#ifdef HAS_CYCLONEDDS
        return CreateCycloneDdsParticipant(config);
#else
        throw std::runtime_error("本次构建未启用 CycloneDDS，编译时加 -DHUMANOID_ENABLE_CYCLONEDDS=ON");
#endif
    }
    if (implementation == "fastdds") {
#ifdef HAS_FASTDDS
        return CreateFastDdsParticipant(config);
#else
        throw std::runtime_error("本次构建未启用 Fast DDS，编译时加 -DHUMANOID_ENABLE_FASTDDS=ON");
#endif
    }
    throw std::runtime_error("implementation 须为 cyclonedds 或 fastdds: " + implementation);
}

}  // namespace transport_dds
