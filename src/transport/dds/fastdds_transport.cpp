/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file fastdds_transport.cpp
 * @brief Fast DDS 实现，支持 2.x（ROS 2 Humble）和 3.x（K3 预编译包）两套接口
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/TopicDataType.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#if __has_include(<fastdds/config.hpp>)
#define FASTDDS_API_3 1
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.hpp>
#include <fastdds/utils/IPLocator.hpp>
#else
#define FASTDDS_API_3 0
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastrtps/utils/IPLocator.h>
#endif

#include "dds_transport.h"

namespace transport_dds {
namespace {

namespace dds = eprosima::fastdds::dds;
#if FASTDDS_API_3
namespace rtps = eprosima::fastdds::rtps;
#else
namespace rtps = eprosima::fastrtps::rtps;
#endif
using eprosima::fastdds::rtps::UDPv4TransportDescriptor;

struct Packet {
    std::size_t size = 0;
    std::array<uint8_t, kMaxPacketSize> data{};
};

// 序列化结果与 CycloneDDS 相同：4 字节封装头（CDR 小端）、4 字节长度、数据。
constexpr std::size_t kHeaderSize = 8;

uint32_t SerializedSize(const void *data) {
    return static_cast<uint32_t>(kHeaderSize + static_cast<const Packet *>(data)->size);
}

bool Serialize(const void *data, rtps::SerializedPayload_t *payload) {
    const auto &packet = *static_cast<const Packet *>(data);
    if (payload->max_size < SerializedSize(data)) return false;
    const std::array<uint8_t, 4> encapsulation = {0, 1, 0, 0};
    const auto length = static_cast<uint32_t>(packet.size);
    std::memcpy(payload->data, encapsulation.data(), encapsulation.size());
    std::memcpy(payload->data + encapsulation.size(), &length, sizeof(length));
    std::memcpy(payload->data + kHeaderSize, packet.data.data(), packet.size);
    payload->encapsulation = CDR_LE;
    payload->length = SerializedSize(data);
    return true;
}

bool Deserialize(const rtps::SerializedPayload_t &payload, void *data) {
    auto &packet = *static_cast<Packet *>(data);
    uint32_t length = 0;
    if (payload.length < kHeaderSize || payload.data[0] != 0 || payload.data[1] != 1) return false;
    std::memcpy(&length, payload.data + 4, sizeof(length));
    if (length > packet.data.size() || length > payload.length - kHeaderSize) return false;
    std::memcpy(packet.data.data(), payload.data + kHeaderSize, length);
    packet.size = length;
    return true;
}

class PacketType : public dds::TopicDataType {
public:
#if FASTDDS_API_3
    PacketType() {
        set_name(kTypeName);
        max_serialized_type_size = kHeaderSize + kMaxPacketSize;
        is_compute_key_provided = false;
    }
    bool serialize(const void *const data, rtps::SerializedPayload_t &payload,
            dds::DataRepresentationId_t) override {
        return Serialize(data, &payload);
    }
    bool deserialize(rtps::SerializedPayload_t &payload, void *data) override {
        return Deserialize(payload, data);
    }
    uint32_t calculate_serialized_size(const void *const data, dds::DataRepresentationId_t) override {
        return SerializedSize(data);
    }
    void *create_data() override { return new Packet; }
    void delete_data(void *data) override { delete static_cast<Packet *>(data); }
    bool compute_key(rtps::SerializedPayload_t &, rtps::InstanceHandle_t &, bool) override { return false; }
    bool compute_key(const void *const, rtps::InstanceHandle_t &, bool) override { return false; }
#else
    PacketType() {
        setName(kTypeName);
        m_typeSize = kHeaderSize + kMaxPacketSize;
        m_isGetKeyDefined = false;
        auto_fill_type_information(false);
        auto_fill_type_object(false);
    }
    bool serialize(void *data, rtps::SerializedPayload_t *payload) override {
        return Serialize(data, payload);
    }
    bool deserialize(rtps::SerializedPayload_t *payload, void *data) override {
        return Deserialize(*payload, data);
    }
    std::function<uint32_t()> getSerializedSizeProvider(void *data) override {
        return [data] { return SerializedSize(data); };
    }
    void *createData() override { return new Packet; }
    void deleteData(void *data) override { delete static_cast<Packet *>(data); }
    bool getKey(void *, rtps::InstanceHandle_t *, bool) override { return false; }
#endif
};

#if FASTDDS_API_3
bool IsOk(dds::ReturnCode_t code) { return code == dds::RETCODE_OK; }
#else
using ReturnCode = eprosima::fastrtps::types::ReturnCode_t;
bool IsOk(const ReturnCode &code) { return code == ReturnCode::RETCODE_OK; }
bool IsOk(bool written) { return written; }
#endif

template <typename T>
T *Check(T *entity, const std::string &what) {
    if (!entity) throw std::runtime_error("Fast DDS " + what + " 创建失败");
    return entity;
}

// 只保留最新一包，不重发也不给后加入的读端补历史，重启的进程不会收到旧命令。
template <typename Qos>
void ApplyQos(Qos *qos) {
    qos->reliability().kind = dds::BEST_EFFORT_RELIABILITY_QOS;
    qos->durability().kind = dds::VOLATILE_DURABILITY_QOS;
    qos->history().kind = dds::KEEP_LAST_HISTORY_QOS;
    qos->history().depth = 1;
    qos->endpoint().history_memory_policy = rtps::PREALLOCATED_MEMORY_MODE;
    qos->data_sharing().off();
}

dds::DomainParticipantQos ParticipantQos(const DdsConfig &config) {
    dds::DomainParticipantQos qos;
    qos.name("humanoid_transport");
    auto udp = std::make_shared<UDPv4TransportDescriptor>();
    udp->interfaceWhiteList.push_back(config.interface_ip);
    udp->maxInitialPeersRange = kMaxParticipantsPerHost;
    qos.transport().use_builtin_transports = false;
    qos.transport().user_transports.push_back(udp);

    auto &initial_peers = qos.wire_protocol().builtin.initialPeersList;
    const auto add_peer = [&initial_peers](const std::string &ip, uint32_t port) {
        rtps::Locator_t locator;
        rtps::IPLocator::setIPv4(locator, ip);
        locator.port = port;  // 0 表示依次尝试该机器上各参与者的发现端口
        initial_peers.push_back(locator);
    };
    add_peer(config.interface_ip, 0);
    for (const auto &peer : config.peers) add_peer(peer, 0);
    // 组播发现使用 DDSI-RTPS 规定的地址和端口。
    if (!IsLoopback(config.interface_ip))
        add_peer("239.255.0.1", 7400 + 250 * static_cast<uint32_t>(config.domain_id));
    return qos;
}

// 读写端和话题随参与者一起释放。
class FastWriter : public Writer {
public:
    explicit FastWriter(dds::DataWriter *writer) : writer_(writer) {}

    bool Write(const void *data, std::size_t size) override {
        if (size > packet_.data.size()) return false;
        std::memcpy(packet_.data.data(), data, size);
        packet_.size = size;
        return IsOk(writer_->write(&packet_));
    }

private:
    dds::DataWriter *writer_;
    Packet packet_;
};

class FastReader : public Reader {
public:
    explicit FastReader(dds::DataReader *reader) : reader_(reader) {}

    std::size_t Read(void *data, std::size_t capacity) override {
        dds::SampleInfo info;
        // 写端退出时会收到不带数据的状态通知，跳过。
        while (IsOk(reader_->take_next_sample(&packet_, &info))) {
            if (!info.valid_data) continue;
            if (packet_.size > capacity) return 0;
            std::memcpy(data, packet_.data.data(), packet_.size);
            return packet_.size;
        }
        return 0;
    }

private:
    dds::DataReader *reader_;
    Packet packet_;
};

class FastParticipant : public Participant {
public:
    explicit FastParticipant(const DdsConfig &config) : type_(new PacketType) {
        auto *factory = dds::DomainParticipantFactory::get_instance();
        participant_.reset(Check(factory->create_participant(
            static_cast<dds::DomainId_t>(config.domain_id), ParticipantQos(config)), "participant"));
        if (!IsOk(type_.register_type(participant_.get())))
            throw std::runtime_error("Fast DDS 话题类型注册失败");
        publisher_ = Check(participant_->create_publisher(dds::PUBLISHER_QOS_DEFAULT), "publisher");
        subscriber_ = Check(participant_->create_subscriber(dds::SUBSCRIBER_QOS_DEFAULT), "subscriber");
    }

    std::unique_ptr<Writer> CreateWriter(const std::string &topic) override {
        dds::DataWriterQos qos;
        ApplyQos(&qos);
        return std::make_unique<FastWriter>(
            Check(publisher_->create_datawriter(CreateTopic(topic), qos), "writer"));
    }
    std::unique_ptr<Reader> CreateReader(const std::string &topic) override {
        dds::DataReaderQos qos;
        ApplyQos(&qos);
        return std::make_unique<FastReader>(
            Check(subscriber_->create_datareader(CreateTopic(topic), qos), "reader"));
    }

private:
    struct DeleteParticipant {
        void operator()(dds::DomainParticipant *participant) const {
            (void)participant->delete_contained_entities();
            (void)dds::DomainParticipantFactory::get_instance()->delete_participant(participant);
        }
    };

    dds::Topic *CreateTopic(const std::string &name) {
        return Check(participant_->create_topic(name, kTypeName, dds::TOPIC_QOS_DEFAULT), "topic " + name);
    }

    dds::TypeSupport type_;
    std::unique_ptr<dds::DomainParticipant, DeleteParticipant> participant_;
    dds::Publisher *publisher_ = nullptr;
    dds::Subscriber *subscriber_ = nullptr;
};

}  // namespace

std::unique_ptr<Participant> CreateFastDdsParticipant(const DdsConfig &config) {
    return std::make_unique<FastParticipant>(config);
}

}  // namespace transport_dds
