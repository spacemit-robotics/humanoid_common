/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file transport_shm_impl.h
 * @brief SHM 传输实现（内部头文件，不对外暴露）
 */
#ifndef TRANSPORT_SHM_IMPL_H
#define TRANSPORT_SHM_IMPL_H

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>

#include "shm_transport.h"
#include "transport_packet_impl.h"
namespace transport {

/**
 * @brief SHM 传输实现
 *
 * 使用 POSIX 共享内存 + 无锁环形缓冲区实现进程间通信。
 * POD 协议定义在 transport_packet.h 中，与 UDP 共享。
 */
class TransportShmImpl : public TransportPacketImpl {
public:
    TransportShmImpl();
    ~TransportShmImpl() override;

    bool Init(const std::string& yaml_path, Role role) override;

    bool RecvFeedback(robot_base::RobotFeedback &feedback) override;

private:
    bool SendPacket(Channel channel, const void *data, std::size_t size) override;
    std::size_t RecvPacket(Channel channel, void *data, std::size_t capacity) override;
    void SendFeedback(const RobotFeedbackPacket &packet) override;

    // ==================== 成员变量 ====================

    Role role_ = Role::DRIVER;

    // Driver: state_writer_ + control_reader_
    // Control: state_reader_ + control_writer_ + hmi_reader_ + status_writer_
    // Hmi: hmi_writer_ + status_reader_
    std::unique_ptr<transport_shm::Shm> state_writer_;
    std::unique_ptr<transport_shm::Shm> state_reader_;
    std::unique_ptr<transport_shm::Shm> control_writer_;
    std::unique_ptr<transport_shm::Shm> control_reader_;
    std::unique_ptr<transport_shm::Shm> hmi_writer_;
    std::unique_ptr<transport_shm::Shm> hmi_reader_;
    std::unique_ptr<transport_shm::Shm> status_writer_;
    std::unique_ptr<transport_shm::Shm> status_reader_;

    std::unique_ptr<transport_shm::Shm> feedback_channel_;
    transport_shm::ShmConfig feedback_reader_config_;
    std::chrono::steady_clock::time_point feedback_link_check_{};
};

}  // namespace transport

#endif  // TRANSPORT_SHM_IMPL_H
