/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file source.h
 * @brief 大脑算法扩展接口。相机、推理库和模型输入由各实现持有。
 */

#ifndef SOURCE_H
#define SOURCE_H

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "brain_link.h"
#include "robot_base.h"

namespace brain_runtime {

using History = std::deque<brain_link::RobotStateSample>;

struct Prediction {
    double observation_time;
    motion_reference::Reference reference;
};

struct Statistics {
    uint64_t chunks = 0;
    uint64_t failures = 0;
    uint64_t unpaired = 0;
    double last_inference_ms = 0;
    double last_pair_gap_s = 0;
};

struct SessionConfig {
    std::string state_endpoint;
    std::string action_endpoint;
    std::string transport = "zmq";
    std::string reference_type;
    double request_gap_s = 0.2;
    double state_timeout_s = 1.0;
    static SessionConfig FromYaml(const robot_base::YamlFile &yaml, const std::string &base);
};

class Source {
public:
    virtual ~Source() = default;
    // Called at session/instruction boundaries, including cancellation.
    virtual void Reset() = 0;
    virtual void Poll() {}
    // Oldest first, one session and instruction. Return nullopt while waiting for new input.
    virtual std::optional<Prediction> Predict(const History &history, Statistics &stats) = 0;
    virtual bool Finished() const { return false; }
};

struct Options {
    std::string replay;
    double replay_latency_ms = 0;
};

struct Setup {
    SessionConfig config;
    std::unique_ptr<Source> source;
};

using Factory = std::function<Setup(const robot_base::YamlFile &, const Options &)>;
void RegisterSource(const std::string &name, Factory factory);
Setup LoadSource(const robot_base::YamlFile &yaml, const Options &options);

}  // namespace brain_runtime

#endif  // SOURCE_H
