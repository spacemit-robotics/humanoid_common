/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_dds_impl.h
 * @brief DDS 传输实现（内部头文件，不对外暴露）
 */
#ifndef TRANSPORT_DDS_IMPL_H
#define TRANSPORT_DDS_IMPL_H

#include <array>
#include <cstddef>
#include <memory>
#include <string>

#include "dds_transport.h"
#include "transport_packet_impl.h"

namespace transport {

/**
 * @brief DDS 传输实现
 *
 * 每个通道一个话题，收发 transport_packet.h 定义的数据包。
 */
class TransportDdsImpl : public TransportPacketImpl {
public:
    bool Init(const std::string &yaml_path, Role role) override;

private:
    static constexpr std::size_t kChannelCount = static_cast<std::size_t>(Channel::FEEDBACK) + 1;

    bool SendPacket(Channel channel, const void *data, std::size_t size) override;
    std::size_t RecvPacket(Channel channel, void *data, std::size_t capacity) override;

    // 声明顺序决定析构顺序：先释放读写端，再释放参与者。
    std::unique_ptr<transport_dds::Participant> participant_;
    std::array<std::unique_ptr<transport_dds::Writer>, kChannelCount> writers_;
    std::array<std::unique_ptr<transport_dds::Reader>, kChannelCount> readers_;
};

}  // namespace transport

#endif  // TRANSPORT_DDS_IMPL_H
