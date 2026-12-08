/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_dds_transport.cpp
 * @brief DDS 通信测试：已编译的各实现自收发、互通、只取最新一包、不读取旧数据
 *
 * 用法: ./test_dds_transport
 */

#include <array>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include "dds_transport.h"

namespace {

using transport_dds::CreateParticipant;
using transport_dds::DdsConfig;
using transport_dds::Reader;
using transport_dds::Writer;
using Clock = std::chrono::steady_clock;

std::vector<std::string> Implementations() {
    std::vector<std::string> names;
#ifdef HAS_CYCLONEDDS
    names.emplace_back("cyclonedds");
#endif
#ifdef HAS_FASTDDS
    names.emplace_back("fastdds");
#endif
    return names;
}

std::string UniqueTopic(const std::string &name) {
    static int index = 0;
    return "hmrs_test_" + std::to_string(getpid()) + "_" + name + std::to_string(index++);
}

void Sleep(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

// 发现完成前发出的数据会被丢弃，反复发送直到读端收到。
void WaitForMatch(Writer *writer, Reader *reader) {
    const uint32_t probe = 0;
    uint32_t received = 1;
    const auto deadline = Clock::now() + std::chrono::seconds(10);
    while (reader->Read(&received, sizeof(received)) == 0) {
        if (Clock::now() > deadline) throw std::runtime_error("10 s 内没有完成发现");
        assert(writer->Write(&probe, sizeof(probe)));
        Sleep(10);
    }
    Sleep(50);
    while (reader->Read(&received, sizeof(received)) != 0) {}
}

void TestExchange(const std::string &writer_name, const std::string &reader_name) {
    const DdsConfig config;
    const auto topic = UniqueTopic("exchange");
    const auto writer_side = CreateParticipant(writer_name, config);
    const auto reader_side = CreateParticipant(reader_name, config);
    const auto writer = writer_side->CreateWriter(topic);
    const auto reader = reader_side->CreateReader(topic);
    WaitForMatch(writer.get(), reader.get());

    // 覆盖小包、非 4 字节对齐、超过以太网 MTU 和最大长度。
    for (const std::size_t size : {std::size_t{1}, std::size_t{846}, std::size_t{3207},
            transport_dds::kMaxPacketSize}) {
        std::vector<uint8_t> sent(size), received(transport_dds::kMaxPacketSize);
        for (std::size_t i = 0; i < size; ++i) sent[i] = static_cast<uint8_t>(i * 7 + size);
        assert(writer->Write(sent.data(), size));
        Sleep(50);
        const auto length = reader->Read(received.data(), received.size());
        received.resize(length);
        assert(received == sent);
        assert(reader->Read(sent.data(), size) == 0);
    }
    const std::vector<uint8_t> oversized(transport_dds::kMaxPacketSize + 1);
    assert(!writer->Write(oversized.data(), oversized.size()));

    // 连续发送后只读到最新一包。
    for (uint32_t value = 1; value <= 20; ++value) assert(writer->Write(&value, sizeof(value)));
    Sleep(50);
    uint32_t latest = 0;
    assert(reader->Read(&latest, sizeof(latest)) == sizeof(latest) && latest == 20);
    assert(reader->Read(&latest, sizeof(latest)) == 0);

    // 放不下的数据包丢弃，不截断。
    const std::array<uint32_t, 2> large = {1, 2};
    assert(writer->Write(large.data(), sizeof(large)));
    Sleep(50);
    assert(reader->Read(&latest, sizeof(latest)) == 0);
    std::cout << "[test] " << writer_name << " -> " << reader_name << ": PASS\n";
}

void TestStaleData(const std::string &name) {
    const DdsConfig config;
    const auto topic = UniqueTopic("stale");
    const auto writer_side = CreateParticipant(name, config);
    const auto first_side = CreateParticipant(name, config);
    const auto writer = writer_side->CreateWriter(topic);
    const auto first = first_side->CreateReader(topic);
    WaitForMatch(writer.get(), first.get());
    const uint32_t old_command = 7;
    assert(writer->Write(&old_command, sizeof(old_command)));

    const auto late_side = CreateParticipant(name, config);
    const auto late = late_side->CreateReader(topic);
    Sleep(1000);
    uint32_t received = 0;
    assert(late->Read(&received, sizeof(received)) == 0);
    WaitForMatch(writer.get(), late.get());
    std::cout << "[test] " << name << " 后加入的读端不收到旧数据: PASS\n";
}

void TestWriterRestart(const std::string &name) {
    const DdsConfig config;
    const auto topic = UniqueTopic("restart");
    const auto reader_side = CreateParticipant(name, config);
    const auto reader = reader_side->CreateReader(topic);
    for (int run = 0; run < 2; ++run) {
        const auto writer_side = CreateParticipant(name, config);
        const auto writer = writer_side->CreateWriter(topic);
        WaitForMatch(writer.get(), reader.get());
    }
    Sleep(50);
    uint32_t received = 0;
    assert(reader->Read(&received, sizeof(received)) == 0);
    std::cout << "[test] " << name << " 写端退出与重启: PASS\n";
}

void TestInvalidConfig() {
    const auto rejected = [](const std::string &implementation, const DdsConfig &config) {
        try {
            (void)CreateParticipant(implementation, config);
            return false;
        } catch (const std::runtime_error &) {
            return true;
        }
    };
    const auto name = Implementations().front();
    DdsConfig config;
    assert(rejected("unknown", config));
    config.domain_id = 233;
    assert(rejected(name, config));
    config = {};
    config.interface_ip = "lo";
    assert(rejected(name, config));
    config.interface_ip = "0.0.0.0";
    for (const auto &impl : Implementations()) assert(rejected(impl, config));
    config = {};
    config.peers = {"127.0.0.1\"/>"};
    assert(rejected(name, config));
    config.peers = {"192.168.1.2"};
    assert(rejected(name, config));
    std::cout << "[test] 无效配置: PASS\n";
}

}  // namespace

int main() {
    try {
        TestInvalidConfig();
        const auto names = Implementations();
        for (const auto &writer : names) {
            for (const auto &reader : names) TestExchange(writer, reader);
        }
        for (const auto &name : names) {
            TestStaleData(name);
            TestWriterRestart(name);
        }
    } catch (const std::exception &exception) {
        std::cerr << "[test] " << exception.what() << "\n";
        return 1;
    }
    return 0;
}
