/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file dds_transport.h
 * @brief DDS 通信模块
 *
 * 提供按话题收发字节流的接口，与机器人数据格式解耦。CycloneDDS 和 Fast DDS 使用相同的
 * 话题类型、编码和 QoS，同一配置下两种实现可以互通。
 */
#ifndef DDS_TRANSPORT_H
#define DDS_TRANSPORT_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace transport_dds {

/// 话题类型名。等价的 IDL 为 @final struct Packet { sequence<octet> data; };
inline constexpr char kTypeName[] = "humanoid_transport::Packet";

/// 单个数据包的最大字节数
inline constexpr std::size_t kMaxPacketSize = 8192;

/// 单播发现时，每台机器在同一 domain 内最多能被发现的参与者数量
inline constexpr int kMaxParticipantsPerHost = 10;

/**
 * @brief DDS 通信配置
 */
struct DdsConfig {
    int domain_id = 42;                       ///< DDS domain，0–232
    std::string interface_ip = "127.0.0.1";   ///< 使用的本机网卡 IPv4 地址；回环地址只在本机通信
    std::vector<std::string> peers;           ///< 组播不可用时，逐个填写对端 IPv4 地址
};

/**
 * @brief 话题写端
 */
class Writer {
public:
    virtual ~Writer() = default;

    /** @brief 发送一个数据包，失败返回 false。 */
    virtual bool Write(const void *data, std::size_t size) = 0;
};

/**
 * @brief 话题读端
 */
class Reader {
public:
    virtual ~Reader() = default;

    /** @brief 非阻塞读取最新数据包，返回字节数；没有新数据或超出 capacity 时返回 0。 */
    virtual std::size_t Read(void *data, std::size_t capacity) = 0;
};

/**
 * @brief DDS 参与者，须在其创建的全部 Writer 和 Reader 之后析构
 */
class Participant {
public:
    virtual ~Participant() = default;

    /** @throws std::runtime_error 创建失败 */
    virtual std::unique_ptr<Writer> CreateWriter(const std::string &topic) = 0;

    /** @throws std::runtime_error 创建失败 */
    virtual std::unique_ptr<Reader> CreateReader(const std::string &topic) = 0;
};

/** @throws std::runtime_error 配置取值无效 */
void Validate(const DdsConfig &config);

/** @brief 是否为 127.0.0.0/8 地址 */
bool IsLoopback(const std::string &ip);

/**
 * @brief 创建参与者
 *
 * DDS 的后台线程继承调用线程的 CPU 绑定和调度策略。
 *
 * @param implementation "cyclonedds" 或 "fastdds"
 * @throws std::runtime_error 配置无效、该实现未编译或创建失败
 */
std::unique_ptr<Participant> CreateParticipant(
    const std::string &implementation, const DdsConfig &config);

#ifdef HAS_CYCLONEDDS
std::unique_ptr<Participant> CreateCycloneDdsParticipant(const DdsConfig &config);
#endif

#ifdef HAS_FASTDDS
std::unique_ptr<Participant> CreateFastDdsParticipant(const DdsConfig &config);
#endif

}  // namespace transport_dds

#endif  // DDS_TRANSPORT_H
