/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file zmq_channel.h
 * @brief 进程间单向消息通道：发布端绑定地址，订阅端连接
 */

#ifndef ZMQ_CHANNEL_H
#define ZMQ_CHANNEL_H

#include <cstddef>
#include <string>
#include <vector>

#include "channel.h"

namespace brain_link {

/**
 * @brief 发布端
 *
 * 绑定 endpoint 后即可发送，不等待订阅端。发送从不阻塞：没有订阅端或发送队列已满时
 * 消息被丢弃。一个对象同一时刻只能由一个线程使用。
 */
class Publisher final : public Sender {
public:
    /**
     * @param endpoint ZMQ 地址，如 tcp://*:5571
     * @param queue_length 每个订阅端的发送队列长度（条）
     * @throws std::runtime_error 创建或绑定失败
     */
    explicit Publisher(const std::string &endpoint, int queue_length = 2);
    ~Publisher() override;

    Publisher(const Publisher &) = delete;
    Publisher &operator=(const Publisher &) = delete;

    /** @brief 发送一条消息；被丢弃时返回 false。 */
    bool Send(const void *data, std::size_t size) override;

    /** @brief 当前至少有一个订阅端。 */
    bool Subscribed();

private:
    void *context_ = nullptr;
    void *socket_ = nullptr;
    bool subscribed_ = false;
};

/**
 * @brief 订阅端
 *
 * 连接在后台建立和重连，发布端尚未启动时 Receive 只是超时。一个对象同一时刻只能由
 * 一个线程使用。
 */
class Subscriber final : public Receiver {
public:
    /**
     * @param endpoint ZMQ 地址，如 tcp://127.0.0.1:5571
     * @param max_message_bytes 单条消息的字节上限，超出的消息被 ZMQ 丢弃
     * @param latest_only true：只保留最新一条未读消息；false：按到达顺序排队
     * @throws std::runtime_error 创建或连接失败
     */
    Subscriber(const std::string &endpoint, std::size_t max_message_bytes, bool latest_only);
    ~Subscriber() override;

    Subscriber(const Subscriber &) = delete;
    Subscriber &operator=(const Subscriber &) = delete;

    /** @brief 等待下一条消息，最多 timeout_ms 毫秒；超时返回 false。 */
    bool Receive(std::vector<unsigned char> &message, int timeout_ms) override;

private:
    void *context_ = nullptr;
    void *socket_ = nullptr;
};

}  // namespace brain_link

#endif  // ZMQ_CHANNEL_H
