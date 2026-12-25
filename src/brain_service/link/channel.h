/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file channel.h
 * @brief 可替换的单向消息传输工厂
 */

#ifndef CHANNEL_H
#define CHANNEL_H

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace brain_link {

struct Sender {
    virtual ~Sender() = default;
    virtual bool Send(const void *data, std::size_t size) = 0;
};

struct Receiver {
    virtual ~Receiver() = default;
    virtual bool Receive(std::vector<unsigned char> &message, int timeout_ms) = 0;
};

struct Transport {
    std::unique_ptr<Sender> (*publish)(const std::string &endpoint);
    std::unique_ptr<Receiver> (*subscribe)(const std::string &endpoint, std::size_t max_bytes);
};

void RegisterTransport(const std::string &name, Transport transport);
const Transport &GetTransport(const std::string &name);

}  // namespace brain_link

#endif  // CHANNEL_H
