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

constexpr std::size_t kHistoryLength = 512;  // Bounded history for the current instruction.
std::string Fixed(double value, int digits) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(digits) << value;
    return text.str();
}

double Seconds(Clock::duration duration) { return std::chrono::duration<double>(duration).count(); }

struct Sources {
    std::mutex mutex;
    struct Entry {
        Factory factory;
        std::string usage;
    };
    std::map<std::string, Entry> factories;
};

Sources &Registry() {
    static Sources sources;
    return sources;
}

}  // namespace

void RegisterSource(const std::string &name, Factory factory, std::string usage) {
    auto &sources = Registry();
    std::lock_guard<std::mutex> lock(sources.mutex);
    if (!factory || name.empty() ||
        !sources.factories.emplace(name, Sources::Entry{std::move(factory), std::move(usage)}).second)
        throw std::invalid_argument("invalid or duplicate brain source: " + name);
}

std::string SourceName(const robot_base::YamlFile &yaml) {
    auto &sources = Registry();
    std::lock_guard<std::mutex> lock(sources.mutex);
    const auto name = yaml.Read<std::string>("brain_runtime.source");
    if (!name) {
        // A single-source executable accepts configurations predating explicit selection.
        if (sources.factories.size() == 1) return sources.factories.begin()->first;
        throw std::invalid_argument("missing brain_runtime.source");
    }
    if (!sources.factories.count(*name)) throw std::invalid_argument("unknown brain source: " + *name);
    return *name;
}

std::string SourceUsage() {
    auto &sources = Registry();
    std::lock_guard<std::mutex> lock(sources.mutex);
    std::string help;
    for (const auto &[name, entry] : sources.factories)
        if (!entry.usage.empty()) help += "  " + name + ": " + entry.usage + "\n";
    return help;
}

Setup LoadSource(const robot_base::YamlFile &yaml, const Options &options) {
    const auto name = SourceName(yaml);
    Factory factory;
    {
        auto &sources = Registry();
        std::lock_guard<std::mutex> lock(sources.mutex);
        factory = sources.factories.at(name).factory;
    }
    return factory(yaml, options);
}

SessionConfig SessionConfig::FromYaml(const robot_base::YamlFile &yaml, const std::string &base,
        const std::string &default_type) {
    SessionConfig config;
    config.state_endpoint = yaml.Read<std::string>(base + ".state_endpoint").value_or("");
    config.action_endpoint = yaml.Read<std::string>(base + ".action_endpoint").value_or("");
    config.transport = yaml.Read<std::string>(base + ".transport").value_or("zmq");
    config.reference_type = yaml.Read<std::string>(base + ".reference_type").value_or(default_type);
    if (const auto planner = yaml.Read<std::string>("brain_runtime.planner")) {
        const auto peer = "motion_planners." + *planner;
        if (!yaml.Contains(peer)) throw std::invalid_argument("unknown brain_runtime.planner: " + *planner);
        const auto type = yaml.Read<std::string>(peer + ".reference_type");
        const auto &expected = type ? *type : motion_reference::LegacySchema().id;
        if (expected != config.reference_type)
            throw std::invalid_argument(peer + ".reference_type mismatch: expected " + expected +
                ", source " + config.reference_type);
        if (yaml.Read<std::string>(peer + ".transport").value_or("zmq") != config.transport)
            throw std::invalid_argument(peer + ".transport mismatch with " + base);
    }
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

    std::string Mismatch(const brain_link::RobotStateSample &sample) const {
        if (!sample.reference_type.empty() && sample.reference_type != schema.id)
            return "reference_type mismatch: expected " + sample.reference_type + ", source " + schema.id;
        // Older peers may omit constraints. The consumer still validates each concrete reference.
        for (const auto &[key, expected] : sample.reference_parameters) {
            const auto actual = config.reference_parameters.find(key);
            if (actual != config.reference_parameters.end() && actual->second != expected)
                return schema.id + " " + key + " mismatch: expected " + expected + ", source " + actual->second;
        }
        return {};
    }

    void Reject(const brain_link::RobotStateSample &sample, const std::string &reason) {
        Warn(warned_model, reason);
        brain_link::ActionChunk reply;
        reply.session = sample.session;
        reply.clock = sample.clock;
        reply.sequence = ++sequence;
        reply.instruction_sequence = sample.instruction_sequence;
        reply.observation_time = sample.time;
        reply.rejection = reason.size() <= 1024 ? reason : "incompatible reference configuration";
        brain_link::Encode(reply, packet);
        actions->Send(packet.data(), packet.size());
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
                    history.back().instruction_sequence != sample.instruction_sequence ||
                    history.back().reference_type != sample.reference_type ||
                    history.back().reference_parameters != sample.reference_parameters) {
                    history.clear();
                    source->Reset();
                    replied = false;
                    mismatch = Mismatch(sample);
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
        if (history.empty() || Seconds(now - last_state_at) > config.state_timeout_s) return;
        const auto &latest = history.back();
        try {
            // Repeat a rejection on fresh states until the subscriber is connected, even in standby.
            if (!mismatch.empty()) {
                if (!replied || (last_state_at > last_reply_at && Seconds(now - last_reply_at) >= 0.1)) {
                    Reject(latest, mismatch);
                    last_reply_at = now;
                    replied = true;
                }
                return;
            }
            if (!latest.active || (replied && Seconds(now - last_reply_at) < config.request_gap_s)) return;
            auto prediction = source->Predict(history);
            if (!prediction) return;
            if (prediction->reference.Type() != &schema) {
                ++stats.failures;
                Reject(latest, "brain output differs from configured reference_type " + schema.id);
                replied = true;
                last_reply_at = Clock::now();
                return;
            }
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
            source->OnPublished(chunk);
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
    std::string mismatch;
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
                    " per second, last inference " + Fixed(stats.last_inference_ms, 1) + " ms, failures " +
                    std::to_string(stats.failures));
            }
            reported_at = now;
            reported_chunks = stats.chunks;
        }
    }
    return 0;
}

}  // namespace brain_runtime
