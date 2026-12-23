/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file client.cpp
 * @brief Typed WebSocket client; all network operations use one I/O thread
 */
#include "operator_client.h"

#include <boost/asio.hpp>
#include <boost/beast.hpp>

#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>

#include "protocol.h"

namespace operator_service {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace ws = beast::websocket;
using Tcp = net::ip::tcp;

struct Client::Impl {
    net::io_context io;
    Tcp::resolver resolver{io};
    ws::stream<beast::tcp_stream> socket{io};
    beast::flat_buffer buffer;
    std::thread thread;
    mutable std::mutex mutex;
    std::mutex request_mutex;
    std::condition_variable condition;
    bool connected = false;
    bool finished = false;
    std::string error;
    Connection connection;
    std::string host;
    std::string port;
    struct Outgoing {
        uint64_t id;
        std::string message;
        bool velocity;
    };
    std::deque<std::shared_ptr<Outgoing>> writes;
    std::set<uint64_t> velocity_requests;
    uint64_t velocity_reply_id = 0;
    Reply velocity_reply{true, "idle", "", {}};
    std::map<uint64_t, Json> replies;
    uint64_t next_id = 0;
    uint64_t waiting_id = 0;
    Status status;
    bool voice_active = false;
    NavigationAccess navigation;
    void ApplyStatus(const Json &data) {
        status = DecodeStatus(data);
        voice_active = false;
        navigation = {};
        if (!data.contains("automation")) return;
        const auto &a = data.at("automation");
        voice_active = a.at("voice") == "armed" || a.value("source", "") == "voice";
        navigation.inhibited = a.at("navigation_paused").get<bool>() || a.at("voice") == "armed" ||
            (!status.owns_control && !status.owner.empty());
        navigation.hold_idle = a.at("voice") == "offline";
        if (!navigation.inhibited && !a.at("returning").get<bool>()) navigation.revision = a.at("revision");
    }
    RobotFeedback feedback;
    bool feedback_subscribed = false;
    std::chrono::steady_clock::time_point last_feedback{};
    std::vector<Policy> policies;
    std::vector<Action> actions;
    std::string robot;
    Velocity velocity_step{0.1, 0.1, 0.1};
    uint64_t catalog_revision = 0;
    std::chrono::steady_clock::time_point last_status{};

    // Caller holds mutex. The service resends the catalog when the entries
    // enabled in the driver environment change.
    void ApplyCatalog(const Json &catalog) {
        robot = catalog.at("robot");
        if (catalog.contains("velocity_step")) {
            const auto &step = catalog.at("velocity_step");
            velocity_step = {step.at("vx").get<double>(), step.at("vy").get<double>(), step.at("wz").get<double>()};
        }
        std::vector<Policy> decoded_policies;
        for (const auto &p : catalog.at("policies"))
            decoded_policies.push_back(DecodePolicy(p));
        std::vector<Action> decoded_actions;
        for (const auto &a : catalog.value("actions", Json::array()))
            decoded_actions.push_back({a.at("key"), a.at("display_name")});
        policies = std::move(decoded_policies);
        actions = std::move(decoded_actions);
        ++catalog_revision;
    }

    void Fail(const boost::system::error_code &ec, const std::string &detail = "") {
        std::lock_guard<std::mutex> lock(mutex);
        error = detail.empty() ? ec.message() : detail;
        connected = false;
        finished = true;
        status.online = false;
        status.owns_control = false;
        condition.notify_all();
    }
    void Read() {
        socket.async_read(buffer, [this](boost::system::error_code ec, size_t) {
            if (ec) {
                Fail(ec);
                return;
            }
            try {
                const auto message = Json::parse(beast::buffers_to_string(buffer.data()));
                std::lock_guard<std::mutex> lock(mutex);
                if (message.value("v", 0) != 1)
                    throw std::runtime_error("unsupported protocol");
                if (message.value("event", "") == "status") {
                    ApplyStatus(message.at("data"));
                    last_status = std::chrono::steady_clock::now();
                } else if (message.value("event", "") == "catalog") {
                    ApplyCatalog(message.at("data"));
                } else if (message.value("event", "") == "robot_feedback") {
                    if (feedback_subscribed) {
                        try {
                            auto sample = DecodeRobotFeedback(message.at("data"));
                            const auto now = std::chrono::steady_clock::now();
                            if (sample.available) {
                                if (feedback.available && sample.stream_id == feedback.stream_id &&
                                    sample.sequence == feedback.sequence) {
                                    const double age = feedback.age_ms + std::chrono::duration<double, std::milli>(
                                        now - last_feedback).count();
                                    sample.age_ms = std::max(sample.age_ms, age);
                                }
                                AccountForTransit(&sample);
                            }
                            feedback = std::move(sample);
                            last_feedback = now;
                        } catch (const Json::exception &) {
                            feedback = {};
                        }
                    }
                } else if (message.contains("id") && message.at("id") == waiting_id) {
                    replies[waiting_id] = message;
                    condition.notify_all();
                } else if (message.contains("id")) {
                    const auto id = message.at("id").get<uint64_t>();
                    if (velocity_requests.erase(id) && id > velocity_reply_id) {
                        velocity_reply_id = id;
                        velocity_reply = DecodeReply(message);
                    }
                }
            } catch (const std::exception &e) {
                Fail(net::error::invalid_argument, e.what());
                return;
            }
            buffer.consume(buffer.size());
            Read();
        });
    }
    void Write() {
        const auto message = writes.front();
        socket.async_write(net::buffer(message->message), [this, message](boost::system::error_code ec, size_t) {
            if (ec) {
                Fail(ec);
                return;
            }
            writes.pop_front();
            if (!writes.empty())
                Write();
        });
    }
    void Queue(uint64_t id, std::string message, bool velocity) {
        // Keep the in-flight buffer alive; replace only unsent velocity updates.
        net::post(io, [this, id, message = std::move(message), velocity] {
            if (velocity && !writes.empty()) {
                std::lock_guard<std::mutex> lock(mutex);
                auto it = std::next(writes.begin());
                while (it != writes.end()) {
                    if ((*it)->velocity) {
                        velocity_requests.erase((*it)->id);
                        it = writes.erase(it);
                    } else ++it;
                }
            }
            const bool idle = writes.empty();
            writes.push_back(std::make_shared<Outgoing>(Outgoing{id, message, velocity}));
            if (idle) Write();
        });
    }
    Reply PostVelocity(const Velocity &input, int ttl) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!connected) return {false, "disconnected", "service disconnected", {}};
        const auto id = ++next_id;
        auto args = Encode(input);
        args["valid_for_ms"] = ttl;
        velocity_requests.insert(id);
        while (velocity_requests.size() > 128) velocity_requests.erase(velocity_requests.begin());
        Queue(id, Json{{"v", 1}, {"id", id}, {"op", "teleop"}, {"args", args}}.dump(), true);
        return {true, "queued", "input queued; confirmation is asynchronous", {}};
    }
    void ResetVelocityReplies() {
        std::lock_guard<std::mutex> lock(mutex);
        velocity_requests.clear();
        velocity_reply_id = next_id;
        velocity_reply = {true, "idle", "", {}};
    }
    Json Call(const std::string &op, const Json &args = Json::object()) {
        std::lock_guard<std::mutex> serial(request_mutex);
        std::unique_lock<std::mutex> lock(mutex);
        if (!connected)
            return {{"ok", false}, {"code", "disconnected"}, {"message", "service disconnected"}};
        const auto id = ++next_id;
        waiting_id = id;
        const auto message = Json{{"v", 1}, {"id", id}, {"op", op}, {"args", args}}.dump();
        Queue(id, message, false);
        condition.wait_for(
            lock, std::chrono::milliseconds(connection.timeout_ms), [&] { return !connected || replies.count(id); });
        waiting_id = 0;
        const auto it = replies.find(id);
        if (it == replies.end())
            return {{"ok", false}, {"code", "timeout"}, {"message", "result unknown; inspect status before retrying"}};
        Json reply = std::move(it->second);
        replies.erase(it);
        if (op == "subscribe_robot_feedback" && reply.value("ok", false)) {
            feedback_subscribed = args.value("enabled", true);
            if (!feedback_subscribed) feedback = {};
        }
        return reply;
    }
    void Start() {
        resolver.async_resolve(host, port, [this](boost::system::error_code ec, Tcp::resolver::results_type endpoints) {
            if (ec) {
                Fail(ec);
                return;
            }
            beast::get_lowest_layer(socket).expires_after(std::chrono::milliseconds(connection.timeout_ms));
            beast::get_lowest_layer(socket).async_connect(
                endpoints, [this](boost::system::error_code error_code, const Tcp::endpoint &) {
                    if (error_code) {
                        Fail(error_code);
                        return;
                    }
                    beast::get_lowest_layer(socket).expires_never();
                    auto options = ws::stream_base::timeout::suggested(beast::role_type::client);
                    options.handshake_timeout = std::chrono::milliseconds(connection.timeout_ms);
                    options.idle_timeout = std::chrono::seconds(5);
                    socket.set_option(options);
                    socket.read_message_max(65536);
                    socket.text(true);
                    socket.async_handshake(host + ":" + port, "/api/v1/ws", [this](boost::system::error_code err) {
                        if (err) {
                            Fail(err);
                            return;
                        }
                        {
                            std::lock_guard<std::mutex> lock(mutex);
                            connected = true;
                            condition.notify_all();
                        }
                        Read();
                    });
                });
        });
        thread = std::thread([this] { io.run(); });
    }
};

Client::Client() : impl_(std::make_unique<Impl>()) {}
Client::~Client() { Disconnect(); }
bool Client::Connect(const Connection &c, std::string *error) {
    Disconnect();
    impl_ = std::make_unique<Impl>();
    impl_->connection = c;
    try {
        if (c.endpoint.rfind("ws://", 0) != 0 || c.timeout_ms < 100 || c.timeout_ms > 10000)
            throw std::runtime_error("expected ws://host:port and bounded timeout");
        const auto authority = c.endpoint.substr(5, c.endpoint.find('/', 5) - 5);
        const auto colon = authority.rfind(':');
        if (colon == std::string::npos || colon == 0)
            throw std::runtime_error("endpoint requires host:port");
        impl_->host = authority.substr(0, colon);
        impl_->port = authority.substr(colon + 1);
        impl_->Start();
        {
            std::unique_lock<std::mutex> lock(impl_->mutex);
            impl_->condition.wait_for(lock, std::chrono::milliseconds(c.timeout_ms * 2),
                [this] { return impl_->connected || impl_->finished; });
            if (!impl_->connected)
                throw std::runtime_error("connect failed: " + impl_->error);
        }
        const auto hello = impl_->Call("hello", {{"token", c.token}, {"name", c.name}});
        if (!hello.at("ok").get<bool>())
            throw std::runtime_error(hello.value("message", "authentication failed"));
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->ApplyStatus(hello.at("data").at("status"));
        impl_->last_status = std::chrono::steady_clock::now();
        impl_->ApplyCatalog(hello.at("data").at("catalog"));
        return true;
    } catch (const std::exception &e) {
        if (error)
            *error = e.what();
        Disconnect();
        return false;
    }
}
void Client::Disconnect() {
    if (!impl_->thread.joinable())
        return;
    net::post(impl_->io, [this] {
        boost::system::error_code ec;
        beast::get_lowest_layer(impl_->socket).socket().cancel(ec);
        beast::get_lowest_layer(impl_->socket).socket().shutdown(Tcp::socket::shutdown_both, ec);
        beast::get_lowest_layer(impl_->socket).socket().close(ec);
        impl_->io.stop();
    });
    impl_->thread.join();
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->connected = false;
    impl_->status.online = false;
    impl_->status.owns_control = false;
}
bool Client::Connected() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->connected;
}
std::string Client::LastError() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->error;
}
Status Client::LatestStatus() const {
    return LatestStatus(nullptr);
}
Status Client::LatestStatus(bool *voice_active) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto s = impl_->status;
    if (!impl_->connected || std::chrono::steady_clock::now() - impl_->last_status > std::chrono::seconds(1)) {
        s.online = false;
        s.owns_control = false;
    }
    if (voice_active) *voice_active = s.online && impl_->voice_active;
    return s;
}
Reply Client::SubscribeRobotFeedback(bool enabled) {
    return DecodeReply(impl_->Call("subscribe_robot_feedback", {{"enabled", enabled}}));
}
RobotFeedback Client::LatestRobotFeedback() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto result = impl_->feedback;
    if (result.available) {
        AccountForTransit(&result);
        result.age_ms = std::max(result.age_ms, impl_->feedback.age_ms + std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - impl_->last_feedback).count());
    }
    if (!impl_->connected || !impl_->feedback_subscribed || result.age_ms > result.stale_after_ms)
        result.fresh = false;
    return result;
}
std::vector<Policy> Client::Policies() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->policies;
}
std::vector<Action> Client::Actions() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->actions;
}
uint64_t Client::CatalogRevision() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->catalog_revision;
}
std::string Client::RobotName() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->robot;
}
Velocity Client::VelocityStep() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->velocity_step;
}
Client::NavigationAccess Client::Navigation() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->connected || !impl_->status.online ||
        std::chrono::steady_clock::now() - impl_->last_status > std::chrono::seconds(1)) return {};
    return impl_->navigation;
}
Reply Client::AcquireNavigation(uint64_t revision) {
    const auto reply = DecodeReply(impl_->Call("acquire", {{"revision", revision}}));
    if (reply.ok) impl_->ResetVelocityReplies();
    return reply;
}
Reply Client::AcquireControl() {
    const auto reply = DecodeReply(impl_->Call("acquire"));
    if (reply.ok) impl_->ResetVelocityReplies();
    return reply;
}
Reply Client::RenewControl() { return DecodeReply(impl_->Call("renew")); }
Reply Client::ReleaseControl() {
    impl_->ResetVelocityReplies();
    return DecodeReply(impl_->Call("release"));
}
Reply Client::RequestState(const std::string &s) {
    impl_->ResetVelocityReplies();
    return DecodeReply(impl_->Call("state", {{"state", s}}));
}
Reply Client::SelectPolicy(const std::string &s) {
    impl_->ResetVelocityReplies();
    return DecodeReply(impl_->Call("policy", {{"policy", s}}));
}
Reply Client::SetVelocity(const Velocity &v, int ttl) {
    auto args = Encode(v);
    args["valid_for_ms"] = ttl;
    return DecodeReply(impl_->Call("velocity", args));
}
Reply Client::SetTeleopInput(const Velocity &v, int ttl) {
    auto args = Encode(v);
    args["valid_for_ms"] = ttl;
    return DecodeReply(impl_->Call("teleop", args));
}
Reply Client::PostTeleopInput(const Velocity &v, int ttl) { return impl_->PostVelocity(v, ttl); }
Reply Client::LatestVelocityReply() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->velocity_reply;
}
Reply Client::SetTeleopPreset(const std::string &preset) {
    return DecodeReply(impl_->Call("preset", {{"name", preset}}));
}
Reply Client::StartInteraction(const std::string &s) {
    return DecodeReply(impl_->Call("interaction", {{"action", s}}));
}
Reply Client::CancelInteraction() { return DecodeReply(impl_->Call("cancel")); }
Reply Client::StartPlanner(const std::string &planner, const std::string &argument) {
    return DecodeReply(impl_->Call("planner", {{"name", planner}, {"argument", argument}}));
}
Reply Client::StopPlanner() { return DecodeReply(impl_->Call("planner_stop")); }
Reply Client::StartReference() { return DecodeReply(impl_->Call("reference_start")); }
Reply Client::AcknowledgeFault() { return DecodeReply(impl_->Call("ack")); }
std::string Client::PairingUrl() {
    const auto r = impl_->Call("pairing");
    return r.value("ok", false) ? r.at("data").value("url", "") : "";
}
Connection Client::ReadNavigationConnectionFile(const std::string &path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("navigation connection file unavailable");
    const auto j = Json::parse(file);
    return {j.at("endpoint"), j.at("navigation_token"), "g1_ros_cmd_vel", 1500};
}
Connection Client::ReadConnectionFile(const std::string &path) {
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("connection file unavailable: start hmi_runtime first");
    const auto j = Json::parse(file);
    return {j.at("endpoint"), j.at("token"), "terminal", 1500};
}
} // namespace operator_service
