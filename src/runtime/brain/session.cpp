/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file session.cpp
 * @brief 大脑进程共用会话与算法工厂
 */

#include "session.h"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "channel.h"
#include "runtime_logger.h"

namespace brain_runtime {
namespace {
using Clock = std::chrono::steady_clock;

constexpr std::size_t kHistoryLength = 512;  // Robot states kept for pairing with a frame.
std::string Fixed(double value, int digits) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(digits) << value;
    return text.str();
}

double Seconds(Clock::duration duration) { return std::chrono::duration<double>(duration).count(); }

struct Sources {
    std::mutex mutex;
    std::map<std::string, Factory> factories;
};

Sources &Registry() {
    static Sources sources;
    return sources;
}

}  // namespace

void RegisterSource(const std::string &name, Factory factory) {
    auto &sources = Registry();
    std::lock_guard<std::mutex> lock(sources.mutex);
    if (!factory || name.empty() || !sources.factories.emplace(name, std::move(factory)).second)
        throw std::invalid_argument("invalid or duplicate brain source: " + name);
}

Setup LoadSource(const robot_base::YamlFile &yaml, const Options &options) {
    const auto name = yaml.Read<std::string>("brain_runtime.source").value_or("vla");
    Factory factory;
    {
        auto &sources = Registry();
        std::lock_guard<std::mutex> lock(sources.mutex);
        auto entry = sources.factories.find(name);
        if (entry == sources.factories.end()) throw std::invalid_argument("unknown brain source: " + name);
        factory = entry->second;
    }
    return factory(yaml, options);
}

SessionConfig SessionConfig::FromYaml(const robot_base::YamlFile &yaml, const std::string &base) {
    SessionConfig config;
    config.state_endpoint = yaml.Read<std::string>(base + ".state_endpoint").value_or("");
    config.action_endpoint = yaml.Read<std::string>(base + ".action_endpoint").value_or("");
    config.transport = yaml.Read<std::string>(base + ".transport").value_or("zmq");
    config.reference_type = yaml.Read<std::string>(base + ".reference_type").value_or("");
    config.request_gap_s = yaml.Read<double>(base + ".request_gap").value_or(config.request_gap_s);
    config.state_timeout_s = yaml.Read<double>(base + ".state_timeout").value_or(config.state_timeout_s);
    if (config.state_endpoint.empty() || config.action_endpoint.empty() ||
        !std::isfinite(config.request_gap_s) || config.request_gap_s < 0 ||
        !std::isfinite(config.state_timeout_s) || config.state_timeout_s <= 0)
        throw std::runtime_error("invalid endpoints or timing in " + base);
    return config;
}

struct Session::Impl {
    explicit Impl(Setup setup)
        : config(std::move(setup.config)), source(std::move(setup.source)),
            schema(motion_reference::Lookup(config.reference_type)) {
        if (!source) throw std::invalid_argument("missing brain source");
        const auto &transport = brain_link::GetTransport(config.transport);
        states = transport.subscribe(config.state_endpoint, brain_link::RobotStateMaxBytes());
        actions = transport.publish(config.action_endpoint);
    }

    // At most one warning every two seconds per call site.
    void Warn(Clock::time_point &last, const std::string &message) {
        const auto now = Clock::now();
        if (last != Clock::time_point{} && now - last < std::chrono::seconds(2)) return;
        last = now;
        runtime_logging::Log(runtime_logging::Level::kWarning, "brain: " + message);
    }

    void ReceiveStates(int wait_ms) {
        int timeout_ms = wait_ms;
        while (states->Receive(message, timeout_ms)) {
            timeout_ms = 0;
            try {
                auto sample = brain_link::DecodeRobotState(message.data(), message.size());
                // Never pair the new instruction with an observation from the previous one.
                if (history.empty() || history.back().session != sample.session ||
                    history.back().clock != sample.clock || history.back().active != sample.active ||
                    history.back().instruction_sequence != sample.instruction_sequence) {
                    history.clear();
                    source->Reset();
                    replied = false;
                }
                history.push_back(std::move(sample));
                if (history.size() > kHistoryLength) history.pop_front();
                last_state_at = Clock::now();
            } catch (const std::exception &error) {
                Warn(warned_state, std::string("discarded a robot state: ") + error.what());
            }
        }
    }

    void Spin(int wait_ms) {
        ReceiveStates(wait_ms);
        source->Poll();
        const auto now = Clock::now();
        if (history.empty() || !history.back().active ||
            Seconds(now - last_state_at) > config.state_timeout_s ||
            (replied && Seconds(now - last_reply_at) < config.request_gap_s)) return;
        const auto &latest = history.back();
        try {
            auto prediction = source->Predict(history, stats);
            if (!prediction) return;
            if (prediction->reference.Type() != &schema)
                throw std::runtime_error("brain output differs from configured reference_type");
            if (prediction->observation_time < history.front().time)
                throw std::runtime_error("observation predates this instruction");
            brain_link::ActionChunk chunk;
            chunk.clock = latest.clock;
            chunk.session = latest.session;
            chunk.sequence = ++sequence;
            chunk.instruction_sequence = latest.instruction_sequence;
            chunk.observation_time = prediction->observation_time;
            chunk.inference_ms = 1000.0 * Seconds(Clock::now() - now);
            chunk.reference = std::move(prediction->reference);
            brain_link::Encode(chunk, packet);
            actions->Send(packet.data(), packet.size());
            ++stats.chunks;
            stats.last_inference_ms = chunk.inference_ms;
            std::ostringstream row;
            row << std::fixed << std::setprecision(6) << chunk.observation_time << ','
                << chunk.observation_time + stats.last_pair_gap_s << ',' << stats.last_pair_gap_s
                << ',' << std::setprecision(3) << chunk.inference_ms << ',' << chunk.reference.Schedule().samples
                << ',' << chunk.sequence << ',' << chunk.instruction_sequence;
            runtime_logging::RecordCsv("vla_chunks",
                "frame_time_s,state_time_s,pair_gap_s,inference_ms,steps,chunk_sequence,instruction_sequence",
                row.str());
            if (stats.chunks == 1)
                runtime_logging::Log(runtime_logging::Level::kInfo,
                    "brain: first action chunk, " + schema.id + ", inference " + Fixed(chunk.inference_ms, 1) + " ms");
        } catch (const std::exception &error) {
            ++stats.failures;
            Warn(warned_model, std::string("inference failed: ") + error.what());
        }
        last_reply_at = Clock::now();
        replied = true;
    }

    SessionConfig config;
    std::unique_ptr<Source> source;
    const motion_reference::Schema &schema;
    std::unique_ptr<brain_link::Receiver> states;
    std::unique_ptr<brain_link::Sender> actions;
    History history;
    Statistics stats;
    Clock::time_point last_state_at, last_reply_at, warned_state, warned_model;
    bool replied = false;
    uint64_t sequence = 0;
    std::vector<unsigned char> message, packet;
};

Session::Session(Setup setup) : impl_(std::make_unique<Impl>(std::move(setup))) {}
Session::~Session() = default;

void Session::Spin(int wait_ms) { impl_->Spin(wait_ms); }

const Statistics &Session::Stats() const { return impl_->stats; }

int Session::Run(const std::function<bool()> &keep_running) {
    auto reported_at = Clock::now();
    uint64_t reported_chunks = 0;
    while (keep_running()) {
        impl_->Spin(5);
        const Statistics &stats = impl_->stats;
        if (impl_->source->Finished()) {
            runtime_logging::Log(runtime_logging::Level::kInfo,
                "brain: the action model has no more output after " + std::to_string(stats.chunks) + " chunks");
            return 0;
        }
        const auto now = Clock::now();
        if (now - reported_at >= std::chrono::seconds(10)) {
            if (stats.chunks != reported_chunks) {
                runtime_logging::Log(runtime_logging::Level::kInfo, "brain: " + std::to_string(stats.chunks) +
                    " chunks, " + Fixed((stats.chunks - reported_chunks) / Seconds(now - reported_at), 2) +
                    " per second, last inference " + Fixed(stats.last_inference_ms, 1) + " ms, pair gap " +
                    Fixed(1000.0 * stats.last_pair_gap_s, 1) + " ms, failures " +
                    std::to_string(stats.failures));
            }
            reported_at = now;
            reported_chunks = stats.chunks;
        }
    }
    return 0;
}

}  // namespace brain_runtime
