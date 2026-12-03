/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file cyclonedds_transport.cpp
 * @brief CycloneDDS 实现
 */

#include <dds/dds.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "dds_transport.h"

namespace transport_dds {
namespace {

struct Packet {
    dds_sequence_t data;
};

// 与 idlc 为 Packet 生成的描述一致。类型只有一个字节序列，直接写出后构建时不需要 idlc，
// 交叉编译也就不需要先编主机版工具。
const uint32_t kPacketOps[] = {
    DDS_OP_ADR | DDS_OP_TYPE_SEQ | DDS_OP_SUBTYPE_1BY, offsetof(Packet, data),
    DDS_OP_RTS,
};

dds_topic_descriptor_t PacketDescriptor() {
    return {sizeof(Packet), alignof(Packet), 0u, 0u, kTypeName, nullptr,
        static_cast<uint32_t>(std::size(kPacketOps)), kPacketOps, "", {}, {}, 0u};
}

dds_entity_t Check(dds_entity_t entity, const std::string &what) {
    if (entity < 0)
        throw std::runtime_error("CycloneDDS " + what + " 创建失败: " + dds_strretcode(-entity));
    return entity;
}

class Entity {
public:
    explicit Entity(dds_entity_t handle) : handle_(handle) {}
    ~Entity() { (void)dds_delete(handle_); }
    Entity(const Entity &) = delete;
    Entity &operator=(const Entity &) = delete;
    dds_entity_t Get() const { return handle_; }

private:
    dds_entity_t handle_;
};

std::string DomainXml(const DdsConfig &config) {
    const bool loopback = IsLoopback(config.interface_ip);
    std::string peers = "<Peer address=\"" + config.interface_ip + "\"/>";
    for (const auto &peer : config.peers) peers += "<Peer address=\"" + peer + "\"/>";
    return "<CycloneDDS><Domain><General><Interfaces><NetworkInterface address=\"" +
        config.interface_ip + "\"/></Interfaces><AllowMulticast>" +
        (loopback ? "false" : "spdp") +
        "</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex>"
        "<MaxAutoParticipantIndex>" + std::to_string(kMaxParticipantsPerHost - 1) +
        "</MaxAutoParticipantIndex><Peers>" + peers +
        "</Peers></Discovery></Domain></CycloneDDS>";
}

// 一个进程内每个 domain 只能按一份配置创建一次，由各参与者共用。
std::shared_ptr<Entity> AcquireDomain(const DdsConfig &config) {
    static std::mutex mutex;
    static std::map<int, std::pair<std::string, std::weak_ptr<Entity>>> domains;
    const std::lock_guard<std::mutex> lock(mutex);
    const std::string xml = DomainXml(config);
    auto &[current_xml, current] = domains[config.domain_id];
    if (auto domain = current.lock()) {
        if (current_xml != xml)
            throw std::runtime_error("同一进程内 domain " + std::to_string(config.domain_id) +
                " 的 DDS 配置不一致");
        return domain;
    }
    auto domain = std::make_shared<Entity>(Check(
        dds_create_domain(static_cast<dds_domainid_t>(config.domain_id), xml.c_str()), "domain"));
    current_xml = xml;
    current = domain;
    return domain;
}

using Qos = std::unique_ptr<dds_qos_t, decltype(&dds_delete_qos)>;

// 只保留最新一包，不重发也不给后加入的读端补历史，重启的进程不会收到旧命令。
Qos MakeQos() {
    Qos qos(dds_create_qos(), dds_delete_qos);
    dds_qset_reliability(qos.get(), DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_durability(qos.get(), DDS_DURABILITY_VOLATILE);
    dds_qset_history(qos.get(), DDS_HISTORY_KEEP_LAST, 1);
    return qos;
}

class CycloneWriter : public Writer {
public:
    CycloneWriter(dds_entity_t participant, dds_entity_t topic, const dds_qos_t *qos)
        : writer_(Check(dds_create_writer(participant, topic, qos, nullptr), "writer")) {}

    bool Write(const void *data, std::size_t size) override {
        if (size > kMaxPacketSize) return false;
        Packet packet{};
        packet.data._length = packet.data._maximum = static_cast<uint32_t>(size);
        packet.data._buffer = static_cast<uint8_t *>(const_cast<void *>(data));
        return dds_write(writer_.Get(), &packet) == DDS_RETCODE_OK;
    }

private:
    Entity writer_;
};

class CycloneReader : public Reader {
public:
    CycloneReader(dds_entity_t participant, dds_entity_t topic, const dds_qos_t *qos)
        : reader_(Check(dds_create_reader(participant, topic, qos, nullptr), "reader")) {
        packet_.data._buffer = static_cast<uint8_t *>(dds_alloc(kMaxPacketSize));
        packet_.data._maximum = kMaxPacketSize;
        packet_.data._release = true;
    }
    ~CycloneReader() override { dds_free(packet_.data._buffer); }

    std::size_t Read(void *data, std::size_t capacity) override {
        void *sample = &packet_;
        dds_sample_info_t info{};
        // 写端退出时会收到不带数据的状态通知，跳过。
        while (dds_take(reader_.Get(), &sample, &info, 1, 1) > 0) {
            if (!info.valid_data) continue;
            const std::size_t size = packet_.data._length;
            if (size > capacity) return 0;
            std::memcpy(data, packet_.data._buffer, size);
            return size;
        }
        return 0;
    }

private:
    Entity reader_;
    Packet packet_{};
};

class CycloneParticipant : public Participant {
public:
    explicit CycloneParticipant(const DdsConfig &config)
        : domain_(AcquireDomain(config)),
            participant_(Check(dds_create_participant(
                static_cast<dds_domainid_t>(config.domain_id), nullptr, nullptr), "participant")),
            qos_(MakeQos()) {}

    std::unique_ptr<Writer> CreateWriter(const std::string &topic) override {
        return std::make_unique<CycloneWriter>(participant_.Get(), CreateTopic(topic), qos_.get());
    }
    std::unique_ptr<Reader> CreateReader(const std::string &topic) override {
        return std::make_unique<CycloneReader>(participant_.Get(), CreateTopic(topic), qos_.get());
    }

private:
    // 话题随参与者一起释放。
    dds_entity_t CreateTopic(const std::string &name) {
        const auto descriptor = PacketDescriptor();
        return Check(dds_create_topic(
            participant_.Get(), &descriptor, name.c_str(), nullptr, nullptr), "topic " + name);
    }

    std::shared_ptr<Entity> domain_;
    Entity participant_;
    Qos qos_;
};

}  // namespace

std::unique_ptr<Participant> CreateCycloneDdsParticipant(const DdsConfig &config) {
    return std::make_unique<CycloneParticipant>(config);
}

}  // namespace transport_dds
