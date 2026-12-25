/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file zmq_channel.cpp
 * @brief 进程间单向消息通道的 ZMQ 实现
 */

#include "zmq_channel.h"

#include <zmq.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace brain_link {
namespace {

const bool registered = [] {
    RegisterTransport("zmq", {
        [](const std::string &address) -> std::unique_ptr<Sender> {
            return std::make_unique<Publisher>(address);
        },
        [](const std::string &address, std::size_t limit) -> std::unique_ptr<Receiver> {
            return std::make_unique<Subscriber>(address, limit, false);
        },
    });
    return true;
}();

void Close(void *socket, void *context) {
    if (socket) zmq_close(socket);
    if (context) zmq_ctx_term(context);
}

[[noreturn]] void Fail(void *socket, void *context, const std::string &what, const std::string &endpoint) {
    const std::string reason = zmq_strerror(zmq_errno());
    Close(socket, context);
    throw std::runtime_error("[brain_link] " + what + " " + endpoint + ": " + reason);
}

}  // namespace

Publisher::Publisher(const std::string &endpoint, int queue_length) {
    context_ = zmq_ctx_new();
    // XPUB reports subscriptions, so the owner can skip work nobody receives.
    socket_ = context_ ? zmq_socket(context_, ZMQ_XPUB) : nullptr;
    if (!socket_) Fail(socket_, context_, "cannot create a publisher for", endpoint);
    const int linger = 0;
    zmq_setsockopt(socket_, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(socket_, ZMQ_SNDHWM, &queue_length, sizeof(queue_length));
    if (zmq_bind(socket_, endpoint.c_str()) != 0) Fail(socket_, context_, "cannot bind", endpoint);
}

Publisher::~Publisher() { Close(socket_, context_); }

bool Publisher::Send(const void *data, std::size_t size) {
    return zmq_send(socket_, data, size, ZMQ_DONTWAIT) == static_cast<int>(size);
}

bool Publisher::Subscribed() {
    // One byte per event: 1 for the first subscription, 0 after the last one left.
    unsigned char event[8];
    int size;
    while ((size = zmq_recv(socket_, event, sizeof(event), ZMQ_DONTWAIT)) >= 0) {
        if (size >= 1) subscribed_ = event[0] != 0;
    }
    return subscribed_;
}

Subscriber::Subscriber(const std::string &endpoint, std::size_t max_message_bytes, bool latest_only) {
    context_ = zmq_ctx_new();
    socket_ = context_ ? zmq_socket(context_, ZMQ_SUB) : nullptr;
    if (!socket_) Fail(socket_, context_, "cannot create a subscriber for", endpoint);
    const int linger = 0;
    const int conflate = latest_only ? 1 : 0;
    const int queue_length = latest_only ? 1 : 64;
    const int64_t max_size = static_cast<int64_t>(max_message_bytes);
    zmq_setsockopt(socket_, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(socket_, ZMQ_CONFLATE, &conflate, sizeof(conflate));
    zmq_setsockopt(socket_, ZMQ_RCVHWM, &queue_length, sizeof(queue_length));
    zmq_setsockopt(socket_, ZMQ_MAXMSGSIZE, &max_size, sizeof(max_size));
    zmq_setsockopt(socket_, ZMQ_SUBSCRIBE, "", 0);
    if (zmq_connect(socket_, endpoint.c_str()) != 0) Fail(socket_, context_, "cannot connect to", endpoint);
}

Subscriber::~Subscriber() { Close(socket_, context_); }

bool Subscriber::Receive(std::vector<unsigned char> &message, int timeout_ms) {
    zmq_pollitem_t item{socket_, 0, ZMQ_POLLIN, 0};
    if (zmq_poll(&item, 1, timeout_ms) <= 0 || !(item.revents & ZMQ_POLLIN)) return false;
    zmq_msg_t part;
    zmq_msg_init(&part);
    const int size = zmq_msg_recv(&part, socket_, ZMQ_DONTWAIT);
    if (size < 0) {
        zmq_msg_close(&part);
        return false;
    }
    message.resize(static_cast<std::size_t>(size));
    if (size > 0) std::memcpy(message.data(), zmq_msg_data(&part), static_cast<std::size_t>(size));
    zmq_msg_close(&part);
    return true;
}

}  // namespace brain_link
