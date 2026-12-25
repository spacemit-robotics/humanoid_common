/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file message_framing.h
 * @brief 消息封装：4 字节小端头长度 + JSON 头 + 二进制负载
 */

#ifndef MESSAGE_FRAMING_H
#define MESSAGE_FRAMING_H

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace brain_link {
namespace framing {

constexpr std::size_t kMaxHeaderBytes = 8192;

/** @brief 写入头部并为负载留出空间；返回负载的起始位置。 */
inline unsigned char *Begin(const nlohmann::json &header, std::size_t payload_bytes,
        std::vector<unsigned char> &packet) {
    const std::string text = header.dump();
    if (text.size() > kMaxHeaderBytes) throw std::runtime_error("message header is too long");
    const uint32_t length = static_cast<uint32_t>(text.size());
    packet.resize(4 + text.size() + payload_bytes);
    for (int i = 0; i < 4; ++i) packet[i] = static_cast<unsigned char>((length >> (8 * i)) & 0xFF);
    std::memcpy(packet.data() + 4, text.data(), text.size());
    return packet.data() + 4 + text.size();
}

/** @brief 一条消息的头部和负载；负载指向原缓冲区。 */
struct Parsed {
    nlohmann::json header;
    const unsigned char *payload = nullptr;
    std::size_t payload_bytes = 0;
};

/** @brief 拆出头部和负载，并核对 kind 与 version；格式不符时抛出异常。 */
inline Parsed Parse(const void *data, std::size_t size, const char *kind, int version) {
    if (!data || size < 4) throw std::runtime_error("message is too short");
    const auto *bytes = static_cast<const unsigned char *>(data);
    uint32_t length = 0;
    for (int i = 0; i < 4; ++i) length |= static_cast<uint32_t>(bytes[i]) << (8 * i);
    if (length > kMaxHeaderBytes || size < 4 + static_cast<std::size_t>(length)) {
        throw std::runtime_error("message header length is invalid");
    }
    Parsed parsed;
    parsed.header = nlohmann::json::parse(bytes + 4, bytes + 4 + length);
    if (!parsed.header.is_object() || parsed.header.value("kind", std::string()) != kind ||
        parsed.header.value("version", 0) != version) {
        throw std::runtime_error(std::string("message is not a version ") + std::to_string(version) +
            " " + kind);
    }
    parsed.payload = bytes + 4 + length;
    parsed.payload_bytes = size - 4 - length;
    return parsed;
}

/** @brief 时钟域只有仿真时间和机器人时间两种。 */
inline bool ValidClock(const std::string &clock) { return clock == "sim" || clock == "robot"; }

inline bool ValidTime(double time) { return std::isfinite(time) && time >= 0.0; }

template <typename T>
bool AllFinite(const T &values) {
    for (const auto value : values) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

template <typename T>
unsigned char *Put(unsigned char *cursor, const T *values, std::size_t count) {
    if (count > 0) std::memcpy(cursor, values, count * sizeof(T));
    return cursor + count * sizeof(T);
}

template <typename T>
const unsigned char *Get(const unsigned char *cursor, T *values, std::size_t count) {
    if (count > 0) std::memcpy(values, cursor, count * sizeof(T));
    return cursor + count * sizeof(T);
}

}  // namespace framing
}  // namespace brain_link

#endif  // MESSAGE_FRAMING_H
