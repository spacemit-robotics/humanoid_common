/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_operator_service.cpp
 * @brief Operator authentication, lease, freshness and request regression tests
 */
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem> // NOLINT(build/c++17): isolated configuration fixtures.
#include <fstream>
#include <stdexcept>
#include <thread>

#include "service.h"

namespace {
void TestHotspotProfile() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.terminal_only = false;
    const std::string name = "Demo: AP";
    const std::string uuid = "12345678-1234-1234-1234-123456789abc";
    const auto entry = name + ":" + uuid;
    const auto identity = name + "\n" + uuid + "\n";
    const auto ap = identity + "802-11-wireless\nap\n";
    const auto valid = ap + "wpa-psk";
    const auto unexpected = [](const std::vector<std::string> &) -> std::string {
        assert(false);
        return {};
    };
    ResolveHotspotProfile(&config, true, unexpected);
    config.hotspot_profile_name = name;
    ResolveHotspotProfile(&config, false, unexpected);
    config.terminal_only = true;
    ResolveHotspotProfile(&config, true, unexpected);
    assert(config.hotspot_profile_uuid.empty());
    config.terminal_only = false;
    config.hotspot_profile_uuid = uuid;
    ResolveHotspotProfile(&config, true, unexpected);
    assert(config.hotspot_profile_uuid == uuid);
    config.hotspot_profile_uuid.clear();
    const auto resolve = [&](const std::string &profiles, const std::string &details, int expected_queries) {
        auto result = config;
        int calls = 0;
        ResolveHotspotProfile(&result, true, [&](const std::vector<std::string> &args) {
            assert(std::find(args.begin(), args.end(), "--show-secrets") == args.end());
            if (++calls == 1) {
                assert(std::find(args.begin(), args.end(), "NAME,UUID") != args.end());
                return profiles;
            }
            assert(args.back() == uuid && args[args.size() - 2] == "uuid");
            return details;
        });
        assert(calls == expected_queries);
        return result.hotspot_profile_uuid;
    };
    assert(resolve("Other:" + uuid + "\n" + entry, valid, 2) == uuid);
    assert(resolve(entry, ap + "sae", 2) == uuid);
    assert(resolve("", valid, 1).empty());
    assert(resolve("Other " + entry, valid, 1).empty());
    assert(resolve(entry + "\n" + name + ":aaaaaaaa-bbbb-cccc-dddd-ffffffffffff", valid, 1).empty());
    assert(resolve(name + ":not-a-uuid", valid, 1).empty());
    assert(resolve(name + ":" + std::string(36, 'x'), valid, 1).empty());
    assert(resolve(entry, "", 2).empty());
    assert(resolve(entry, "Other " + valid, 2).empty());
    assert(resolve(entry, name + "\nother\n802-11-wireless\nap\nwpa-psk", 2).empty());
    assert(resolve(entry, identity + "802-11-wireless\ninfrastructure\nwpa-psk", 2).empty());
    assert(resolve(entry, identity + "802-3-ethernet\nap\nwpa-psk", 2).empty());
    assert(resolve(entry, ap + "none", 2).empty());
    assert(resolve(entry, ap + "owe", 2).empty());
}

void TestHotspotLogin() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.terminal_only = false;
    config.token = "pairing-only";
    const auto verify = [](const Config &cfg, bool allowed) {
        Service service(cfg);
        uint64_t id = 0;
        const auto call = [&](uint64_t session, const std::string &op, const Json &args = Json::object()) {
            return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
        };
        const Json login = {{"token", "hotspot"}, {"name", "android"}};
        assert(!call(service.Open(), "hello", login).at("ok"));
        const auto client = service.Open("preview", true);
        const auto response = call(client, "hello", login);
        assert(response.at("ok") == allowed);
        assert(!call(client, "pairing").at("ok"));
        if (!allowed) return;
        assert(response.dump().find(cfg.token) == std::string::npos);
        assert(!service.Snapshot(client).owns_control);
        assert(service.StatusMessage(client).at("admin") == cfg.admin_password_hash.empty());
        service.Disconnect(client);
        assert(!service.Authenticated(client));
    };
    verify(config, false);
    config.hotspot_profile_uuid = "12345678-1234-1234-1234-123456789012";
    verify(config, true);
    config.admin_password_hash = "pbkdf2-sha256:100000:00112233445566778899aabbccddeeff:"
        "ce640bcfa4ac6c9479894ecb9990fe597e6f6e4f6878e84ebbcce384bbb4f7b2";
    verify(config, true);
    config.terminal_only = true;
    verify(config, false);
}

void TestRobotFeedback() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.token = "feedback-test";
    config.joint_names = {"joint_a", "joint_b"};
    config.feedback_frame_id = "base_link";
    Service service(config);
    const auto observer = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(observer, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    assert(!call("subscribe_robot_feedback").at("ok"));
    assert(call("hello", {{"token", config.token}}).at("ok"));
    assert(call("subscribe_robot_feedback").at("ok") && service.FeedbackSubscribed(observer));
    assert(!service.FeedbackSnapshot().available && service.Snapshot(observer).owner.empty());
    robot_base::ControlStatus status;
    status.hmi_connected = true;
    robot_base::RobotFeedback sample;
    sample.available = true;
    sample.fresh = true;
    sample.stream_id = static_cast<uint64_t>(UnixTimeSeconds() * 1.0e6) - 1000000;
    sample.packet_sequence = 102;
    sample.sequence = 11;
    sample.num_dof = 2;
    sample.source_time_s = 25;
    sample.has_joint_effort = sample.has_base_imu = sample.has_acceleration = true;
    sample.received_at_unix_s = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    sample.joint_pos[1] = 0.5;
    sample.joint_vel[1] = 0.1;
    sample.joint_torque[1] = 0.2;
    sample.acceleration[2] = 9.81;
    service.UpdateFeedback(sample);
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    const auto feedback = DecodeRobotFeedback(Encode(service.FeedbackSnapshot()));
    assert(feedback.available && feedback.fresh && feedback.sequence == 11 &&
        feedback.stream_id == sample.stream_id);
    assert(feedback.joint_names == config.joint_names && feedback.joint_positions.size() == 2);
    assert(feedback.joint_positions[1] == 0.5 && feedback.joint_velocities[1] == 0.1);
    assert(feedback.joint_efforts[1] == 0.2 && feedback.acceleration[2] == 9.81);
    assert(feedback.orientation[0] == 1 && feedback.frame_id == "base_link");
    assert(feedback.source_time_s == 25 && feedback.received_at_unix_s == sample.received_at_unix_s);
    assert(service.Snapshot(observer).owner.empty() && service.Command().key == 0);
    assert(!Encode(service.Snapshot()).contains("joint_positions"));
    auto late = sample;
    late.packet_sequence = 101;
    late.sequence = 10;
    late.joint_pos[1] = 2.5;
    service.UpdateFeedback(late);
    service.UpdateFeedback({});  // Invalid transport frames do not erase the last good sample.
    assert(service.FeedbackSnapshot().sequence == 11 && service.FeedbackSnapshot().joint_positions[1] == 0.5);
    sample.stream_id += 1000;
    sample.packet_sequence = 1;
    sample.sequence = 1;
    sample.source_time_s = 0.01;
    service.UpdateFeedback(sample);
    service.UpdateFeedback(late);
    assert(service.FeedbackSnapshot().stream_id == sample.stream_id && service.FeedbackSnapshot().sequence == 1);
    assert(service.FeedbackSnapshot().fresh);
    auto fault_sample = sample;
    fault_sample.packet_sequence++;
    fault_sample.fresh = false;
    service.UpdateFeedback(fault_sample);
    service.UpdateFeedback(sample);  // An old healthy publication cannot undo a new fault.
    assert(!service.FeedbackSnapshot().fresh && service.Snapshot(observer).online);
    sample.packet_sequence = fault_sample.packet_sequence + 1;
    sample.sequence++;
    sample.has_joint_effort = sample.has_base_imu = sample.has_acceleration = false;
    sample.received_at_unix_s -= config.status_timeout + 1;
    service.UpdateFeedback(sample);
    const auto delayed = service.FeedbackSnapshot();
    assert(!delayed.fresh && delayed.joint_efforts.empty() && !delayed.has_base_imu && !delayed.has_acceleration);
    assert(Encode(delayed).at("orientation").is_null() && Encode(delayed).at("acceleration").is_null());
    sample.received_at_unix_s = feedback.received_at_unix_s;
    sample.age_s = config.status_timeout + 1;
    ++sample.packet_sequence;
    service.UpdateFeedback(sample);
    assert(service.FeedbackSnapshot().available && !service.FeedbackSnapshot().fresh);
    sample.age_s = 0;
    ++sample.packet_sequence;
    service.UpdateFeedback(sample);
    assert(!service.FeedbackSnapshot().fresh);
    sample.num_dof = 3;
    ++sample.packet_sequence;
    service.UpdateFeedback(sample);
    assert(!service.FeedbackSnapshot().available);
    Service wrap(config);
    sample.num_dof = 2;
    sample.packet_sequence = UINT32_MAX;
    wrap.UpdateFeedback(sample);
    sample.packet_sequence = 0;
    ++sample.sequence;
    wrap.UpdateFeedback(sample);
    assert(wrap.FeedbackSnapshot().sequence == sample.sequence);
    assert(call("subscribe_robot_feedback", {{"enabled", false}}).at("ok"));
    assert(!service.FeedbackSubscribed(observer));
    service.Disconnect(observer);
    assert(!service.FeedbackSubscribed(observer));
    for (const auto &names : {std::vector<std::string>{}, std::vector<std::string>{"a", "a"}}) {
        config.joint_names = names;
        Service invalid(config);
        const auto session = invalid.Open();
        assert(invalid.Handle(session, {{"v", 1}, {"id", 1U}, {"op", "hello"},
            {"args", {{"token", config.token}}}}).at("ok"));
        assert(invalid.Handle(session, {{"v", 1}, {"id", 2U}, {"op", "subscribe_robot_feedback"},
            {"args", Json::object()}}).at("code") == "unavailable");
    }
}

void TestVoicePrerequisite() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Phase = robot_base::PolicySwitchStatus::Phase;
    const auto path = std::filesystem::temp_directory_path() /
        ("operator_chain_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".yaml");
    std::ofstream(path) << R"(operator_service: {managed_motion: true}
robot_base: {joint_names: [hip]}
rl_policy:
    onnx_infer:
        policy_names: [walk, warmup, other, show]
        policies:
            walk: {switch_group: body, voice_action_policies: [show]}
            warmup: {switch_group: body}
            other: {switch_group: body}
            show: {switch_group: body, prerequisite: {policy: warmup, duration: 1.0}}
)";
    auto config = LoadConfig(path.string());
    std::filesystem::remove(path);
    config.token = "operator";
    config.voice_token = "voice-test";
    config.lease_ms = 5000;

    enum class Case { Complete, Takeover, WrongPolicy, WrongSequence, WrongTarget, StaleSequence, PrematureReady };
    for (auto test : {Case::Complete, Case::Takeover, Case::WrongPolicy, Case::WrongSequence, Case::WrongTarget,
            Case::StaleSequence, Case::PrematureReady}) {
        Service service(config);
        robot_base::ControlStatus status;
        status.mode = robot_base::ControlMode::RL;
        status.hmi_connected = true;
        status.active_policy = "walk";
        robot_base::RobotFeedback feedback;
        feedback.available = feedback.fresh = feedback.has_base_imu = true;
        feedback.stream_id = feedback.num_dof = 1;
        const auto sample = [&]() {
            service.UpdateStatus(status, {});
            feedback.sequence = ++feedback.packet_sequence;
            feedback.received_at_unix_s = UnixTimeSeconds();
            service.UpdateFeedback(feedback);
            service.Tick();
        };
        sample();
        std::this_thread::sleep_for(std::chrono::milliseconds(215));
        sample();
        const auto web = service.Open(), voice = service.Open();
        uint64_t id = 0;
        const auto call = [&](uint64_t session, const std::string &op, const Json &args = Json::object()) {
            return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
        };
        const auto auth = [&]() { return service.StatusMessage(voice).at("automation"); };
        const auto revision = [&]() { return Json{{"revision", auth().at("revision")}}; };
        assert(call(web, "hello", {{"token", config.token}}));
        assert(call(voice, "hello", {{"token", config.voice_token}}));
        assert(call(voice, "voice_register", {{"policies", {"walk", "show"}}}));
        assert(call(web, "voice_grant", revision()));
        const auto grant = auth().at("grant");
        assert(call(voice, "acquire", revision()));
        assert(call(voice, "policy", {{"policy", "show"}}));
        const auto sequence = service.Command().policy_request_sequence;
        status.active_policy = test == Case::WrongPolicy ? "other" : "warmup";
        status.policy_switch = {sequence, Phase::PREPARING, "show", {}};
        if (test == Case::WrongSequence) ++status.policy_switch.sequence;
        if (test == Case::WrongTarget) status.policy_switch.policy = "other";
        sample();
        if (test == Case::WrongPolicy || test == Case::WrongSequence || test == Case::WrongTarget) {
            assert(auth().at("grant") == 0 && !service.Snapshot(voice).owns_control);
            continue;
        }
        assert(auth().at("grant") == grant && service.Snapshot(voice).owns_control);
        assert(auth().at("voice_prerequisite") == "warmup" && call(voice, "renew"));
        assert(!service.StatusMessage(web).at("automation").contains("voice_prerequisite"));
        assert(!call(voice, "interaction", {{"action", "wave"}}));
        if (test == Case::StaleSequence) {
            ++status.policy_switch.sequence;
            sample();
            assert(auth().at("grant") == 0 && !service.Snapshot(voice).owns_control);
            continue;
        }
        assert(service.Snapshot(voice).request.phase == "accepted");
        if (test == Case::Takeover) {
            assert(call(web, "takeover", revision()));
            assert(service.Command().switch_policy.empty());
        }
        if (test != Case::PrematureReady) status.active_policy = "show";
        status.policy_switch.phase = Phase::READY;
        sample();
        assert(!auth().contains("voice_prerequisite"));
        if (test == Case::Complete) {
            assert(auth().at("grant") == grant && service.Snapshot(voice).request.phase == "completed");
        } else {
            assert(auth().at("grant") == 0 && !service.Snapshot(voice).owns_control);
            assert(service.Snapshot(voice).request.phase != "completed");
        }
    }
}

void TestVoiceMonitor() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.managed_motion = true;
    config.token = "paired";
    config.admin_password_hash = "pbkdf2-sha256:100000:00112233445566778899aabbccddeeff:"
        "ce640bcfa4ac6c9479894ecb9990fe597e6f6e4f6878e84ebbcce384bbb4f7b2";
    config.control_token = "admin";
    config.voice_token = "voice";
    config.navigation_token = "nav";
    Service service(config);
    uint64_t id = 0;
    const auto call = [&](uint64_t session, const std::string &op, const Json &args) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
    };
    const auto connect = [&](const std::string &token, bool monitor = true) {
        const auto session = service.Open();
        assert(call(session, "hello", {{"token", token}, {"voice_monitor", monitor}}));
        return session;
    };
    const auto web = connect("admin"), legacy = connect("admin", false), guest = connect("paired");
    const auto voice = connect("voice"), other = connect("voice"), nav = connect("nav");
    const auto auth = [&](uint64_t session) { return service.StatusMessage(session).at("automation"); };
    const auto events = [&] { return auth(web).at("voice_activity"); };
    assert(!auth(web).contains("voice_activity"));
    assert(call(voice, "voice_register", {{"policies", {"walk"}}}));
    const auto original = auth(web);
    const Json heard = {{"kind", "heard"}, {"text", "握手"}};
    const Json report = {{"voice_events", Json::array({heard})}};
    for (auto sender : {web, other, nav}) assert(call(sender, "status", report));
    assert(events().empty());
    assert(call(voice, "status", report));
    assert(events() == Json::array({heard}));
    for (auto viewer : {legacy, guest, voice, other, nav}) assert(!auth(viewer).contains("voice_activity"));
    assert(call(voice, "status", {{"voice_events", Json::array({1, {{"kind", "grant"}, {"text", "yes"}},
        {{"kind", "heard"}, {"text", std::string(481, 'x')}}, {{"kind", "reply"}, {"text", "x"}, {"other", 1}}})}}));
    assert(events().size() == 1);
    for (int i = 0; i < 16; ++i) assert(call(voice, "status", report));
    assert(events().size() == 12);
    assert(call(voice, "status", {{"voice_events", Json::array({{{"kind", "clear"}, {"text", ""}}})}}));
    assert(auth(web) == original);
    assert(call(voice, "status", report));
    service.Disconnect(voice);
    assert(!auth(web).contains("voice_activity"));
    assert(call(other, "voice_register", {{"policies", {"walk"}}}));
    assert(events().empty());
    assert(call(other, "status", report));
    std::this_thread::sleep_for(std::chrono::milliseconds(1050));
    service.Tick();
    assert(!auth(web).contains("voice_activity"));
}

void TestManagedMotion() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Phase = robot_base::InteractionStatus::Phase;
    using Operation = robot_base::InteractionRequest::Operation;
    Config config;
    config.managed_motion = true;
    config.token = "operator";
    config.voice_token = "voice-test";
    config.navigation_token = "navigation-test";
    config.status_timeout = 5;
    config.lease_ms = 5000;
    config.joint_names = {"hip"};
    config.policies.push_back({"walk", false, {-1, -1, -1}, {1, 1, 1}, {{"wave", "Wave"}}});
    config.policies.push_back({"gesture", false, {}, {}, {{"wave", "Wave"}}});
    config.policies.push_back({"other"});
    for (auto &policy : config.policies) policy.switch_group = "body";
    config.voice_action_routes["walk"] = {"other", "gesture"};
    config.voice_action_routes["gesture"] = {"other"};
    config.voice_actions["walk"] = {"wave"};
    Service service(config);
    robot_base::ControlStatus status;
    status.mode = robot_base::ControlMode::RL;
    status.active_policy = "walk";
    status.hmi_connected = true;
    service.UpdateStatus(status, {});
    robot_base::RobotFeedback feedback;
    feedback.available = feedback.fresh = feedback.has_base_imu = true;
    feedback.stream_id = 1;
    feedback.num_dof = 1;
    const auto sample = [&](bool advance = true, double received = 0) {
        service.UpdateStatus(status, {});
        service.Tick();
        ++feedback.packet_sequence;
        if (advance) {
            ++feedback.sequence;
            feedback.received_at_unix_s = received > 0 ? received : UnixTimeSeconds();
        }
        service.UpdateFeedback(feedback);
        service.Tick();
    };
    const auto settle = [&]() {
        sample();
        std::this_thread::sleep_for(std::chrono::milliseconds(215));
        sample();
    };
    uint64_t id = 0;
    const auto call = [&](uint64_t session, const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
    };
    const auto web = service.Open(), second = service.Open(), voice = service.Open(), nav = service.Open();
    const auto automation = [&]() { return service.StatusMessage(web).at("automation"); };
    const auto revision = [&]() { return Json{{"revision", automation().at("revision")}}; };
    const Json velocity = {{"vx", 0.3}, {"vy", 0}, {"wz", 0}};
    const Json wave = {{"action", "wave"}};
    settle();
    assert(!call(web, "hello", {{"token", config.token}, {"name", "voice"}}));
    assert(!call(web, "hello", {{"token", config.token}, {"name", "g1_ros_cmd_vel"}}));
    assert(call(web, "hello", {{"token", config.token}}));
    assert(call(second, "hello", {{"token", config.token}}));
    assert(call(voice, "hello", {{"token", config.voice_token}}));
    assert(call(nav, "hello", {{"token", config.navigation_token}}));
    assert(call(voice, "voice_register", {{"policies", {"walk", "gesture", "other"}}}));
    assert(call(web, "acquire"));
    assert(!call(web, "cancel"));
    assert(call(web, "release"));
    // A velocity-only policy may never acknowledge a spurious cancel on manual release.
    assert(service.Command().interaction.operation == Operation::NONE);
    assert(automation().at("can_grant"));

    // The server drains control status before feedback. A brief excursion
    // between driver samples must invalidate the previous quiet window.
    status.vx = 0.2;
    service.UpdateStatus(status, {});
    status.vx = 0;
    service.UpdateStatus(status, {});
    assert(!automation().at("can_grant"));
    sample();
    const double first = feedback.received_at_unix_s;
    std::this_thread::sleep_for(std::chrono::milliseconds(215));
    sample(true, first + 0.05);  // 215 ms between arrivals, only 50 ms of measured quiet.
    assert(!automation().at("can_grant"));
    sample();
    assert(automation().at("can_grant"));
    sample(true, first + 0.02);  // A newer sequence with a regressing driver clock.
    sample();  // Catching up to the old timestamp must not revive the old window.
    assert(!automation().at("can_grant"));
    settle();
    assert(automation().at("can_grant"));
    assert(call(voice, "status"));

    status.interaction.phase = Phase::PLAYING;
    service.UpdateStatus(status, {});
    status.interaction.phase = Phase::IDLE;
    service.UpdateStatus(status, {});
    assert(!automation().at("can_grant"));
    settle();
    assert(automation().at("can_grant"));
    assert(call(voice, "status"));

    // Releasing a new velocity target before the next sample also breaks continuity.
    assert(call(web, "acquire"));
    assert(call(web, "velocity", {{"vx", 0.01}, {"vy", 0}, {"wz", 0}}));
    assert(call(web, "release"));
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    service.Tick();
    assert(service.Command().vx == 0 && !automation().at("can_grant"));
    settle();
    assert(automation().at("can_grant"));

    // An action may be rejected before a single new driver sample arrives.
    assert(call(web, "acquire"));
    assert(call(web, "interaction", wave));
    status.interaction.sequence = service.Command().interaction.sequence;
    service.UpdateStatus(status, {});
    assert(call(web, "release"));
    assert(!automation().at("can_grant"));
    settle();
    assert(automation().at("can_grant"));
    assert(call(voice, "status"));

    assert(!call(voice, "voice_grant", revision()));
    assert(!call(voice, "acquire", revision()));
    const auto before = revision();
    assert(call(web, "voice_grant", before));
    assert(!call(nav, "acquire", revision()));
    assert(!call(voice, "acquire", before));
    assert(call(voice, "acquire", revision()));
    assert(!call(voice, "velocity", velocity));
    assert(!call(voice, "state", {{"state", "POWER_OFF"}}));
    const auto grant = automation().at("grant");
    const auto switch_to = [&](const char *name) { return call(voice, "policy", {{"policy", name}}); };
    const auto ready = [&](const char *name) {
        status.active_policy = name;
        status.policy_switch = {service.Command().policy_request_sequence,
            robot_base::PolicySwitchStatus::Phase::READY, name, {}};
        sample();
        assert(automation().at("grant") == grant);
    };
    assert(!switch_to("walk"));
    assert(switch_to("gesture"));
    assert(!call(voice, "interaction", wave));
    ready("gesture");
    assert(!call(voice, "interaction", wave));
    settle();
    assert(!call(voice, "interaction", wave));  // Manual-only on gesture.
    assert(!switch_to("other"));
    assert(switch_to("walk"));
    ready("walk");
    settle();
    assert(!switch_to("gesture"));  // No second excursion under the same lease.
    assert(call(voice, "interaction", wave));
    status.interaction.sequence = service.Command().interaction.sequence;
    status.interaction.phase = Phase::PLAYING;
    status.interaction.request_accepted = true;
    sample();
    assert(!call(web, "takeover", before));
    assert(!call(nav, "takeover", revision()));
    assert(call(web, "takeover", revision()));
    assert(service.Snapshot(web).owns_control && automation().at("returning"));
    assert(!call(second, "takeover", revision()));
    assert(!call(voice, "renew") && !call(voice, "interaction", wave));
    assert(service.Command().interaction.operation == Operation::CANCEL);
    status.interaction.sequence = service.Command().interaction.sequence;
    status.interaction.phase = Phase::BLEND_OUT;
    sample();
    assert(call(web, "renew") && !call(web, "velocity", velocity) && !call(web, "interaction", wave));
    status.interaction.phase = Phase::FINISHED;
    sample();
    const double finished = feedback.received_at_unix_s;
    std::this_thread::sleep_for(std::chrono::milliseconds(215));
    sample(true, finished + 0.05);
    assert(automation().at("returning"));
    sample(false);  // Repeated transport packets cannot prove that motion settled.
    assert(automation().at("returning"));
    sample();
    assert(!automation().at("returning") && call(web, "release"));
    status.interaction.sequence = service.Command().interaction.sequence;
    sample();
    assert(!call(voice, "acquire", revision()));
    assert(call(nav, "acquire", revision()));
    assert(!call(nav, "interaction", wave));
    assert(call(nav, "velocity", velocity));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    sample();
    const double before_takeover = feedback.received_at_unix_s;
    assert(call(web, "takeover", revision()));
    assert(service.Command().vx > 0);  // The input was revoked, the ramp is still decelerating.
    assert(!call(nav, "velocity", velocity));
    assert(call(web, "release"));
    assert(!call(web, "navigation_resume", revision()));
    assert(automation().at("braking"));
    // A walking policy may step in place even after its velocity reference reaches zero.
    feedback.joint_vel[0] = 2;
    feedback.angular_velocity[2] = 0.5;
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
    sample(true, before_takeover);  // A buffered pre-takeover frame cannot start the new window.
    std::this_thread::sleep_for(std::chrono::milliseconds(215));
    sample();
    assert(automation().at("braking") && !automation().at("can_resume"));
    settle();
    assert(!automation().at("can_grant") && automation().at("can_resume"));
    assert(automation().at("navigation_paused") && !call(nav, "acquire", revision()));
    const auto paused = revision();
    assert(call(web, "navigation_resume", paused));
    assert(!call(nav, "acquire", paused));
    assert(call(nav, "acquire", revision()));
    service.Disconnect(nav);
    assert(automation().at("navigation_paused"));
    service.Disconnect(voice);
    assert(automation().at("voice") == "offline");
}

void TestTeleop() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.token = "teleop-test";
    config.status_timeout = 5;
    config.lease_ms = 5000;
    config.teleop.slow_limits = Velocity{0.6, 0.5, 1};
    config.teleop.fast_limits = Velocity{1.5, 0.5, 1};
    config.policies.push_back({"walk", false, {-0.3, -0.5, -1}, {1.5, 0.5, 1}, {}});
    Service service(config);
    robot_base::ControlStatus status;
    status.mode = robot_base::ControlMode::RL;
    status.active_policy = "walk";
    status.hmi_connected = true;
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    auto session = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    assert(call("hello", {{"token", config.token}}).at("ok"));
    assert(call("acquire").at("ok"));
    const auto input = [&](double vx, int ttl = 300) {
        return call("teleop", {{"vx", vx}, {"vy", 0}, {"wz", 0}, {"valid_for_ms", ttl}});
    };
    const auto tick = [&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        service.UpdateStatus(status, {});
        service.Tick();
    };
    assert(input(1).at("data").at("target_velocity").at("vx") == 0.6);
    tick();
    const auto first = service.Command().vx;
    assert(first > 0 && first <= 0.1);
    assert(call("preset", {{"name", "fast"}}).at("ok"));
    assert(input(1).at("data").at("target_velocity").at("vx") == 1.5);
    assert(input(-1).at("data").at("target_velocity").at("vx") == -0.3);
    tick();
    assert(service.Command().vx < first);  // Reversal brakes before accelerating.
    assert(input(1).at("ok"));
    for (int i = 0; i < 4; ++i) tick();
    const auto before_release = service.Command().vx;
    assert(before_release > 0);
    assert(call("release").at("ok"));
    assert(!service.Snapshot(session).owns_control);
    assert(service.Command().vx > 0 && service.Snapshot().target_velocity.vx == 0);
    for (int i = 0; i < 10; ++i) tick();
    assert(service.Command().vx == 0 && service.Snapshot().target_velocity.vx == 0);
    assert(call("acquire").at("ok"));
    assert(service.Command().vx == 0);  // New ownership cannot replay expired input.
    assert(input(1, 50).at("ok"));
    tick();
    assert(service.Command().vx > 0);
    for (int i = 0; i < 8; ++i) tick();
    assert(service.Command().vx == 0 && service.Snapshot(session).owns_control);
    assert(input(1).at("ok"));
    tick();
    assert(call("stop").at("code") == "bad_request");
    assert(service.Snapshot(session).owns_control && service.Command().vx > 0);
    robot_base::FaultStatus fault;
    fault.latched = true;
    service.UpdateStatus(status, fault);
    service.Tick();
    assert(service.Command().vx == 0);
    assert(!input(1).at("ok"));
    service.UpdateStatus(status, {});
    service.Tick();
    assert(service.Command().vx == 0);
    assert(DecodeStatus(Encode(service.Snapshot())).command_velocity.vx == 0);

    config.policies[0].client_smoothing = false;
    Service delegated(config);
    delegated.UpdateStatus(status, {});
    delegated.UpdateStatus(status, {});
    const auto owner = delegated.Open();
    id = 0;
    const auto send = [&](const std::string &op, Json args) {
        return delegated.Handle(owner, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    assert(send("hello", {{"token", config.token}}).at("ok"));
    assert(send("acquire", Json::object()).at("ok"));
    assert(send("teleop", {{"vx", 1}, {"vy", 0}, {"wz", 0}}).at("ok"));
    assert(std::abs(delegated.Command().vx - 0.6) < 1e-6);
    assert(send("teleop", {{"vx", 0}, {"vy", 0}, {"wz", 0}}).at("ok"));
    assert(delegated.Command().vx == 0);
}

void TestMotionRearm() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.token = "motion-rearm-test";
    config.status_timeout = 5;
    config.lease_ms = 5000;
    config.policies.push_back({"stand", false, {-0.2, 0, -1}, {0.7, 0, 1}, {}});
    Service service(config);
    robot_base::ControlStatus status;
    status.mode = robot_base::ControlMode::RL;
    status.hmi_connected = true;
    status.active_policy = "stand";
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    const auto owner = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(owner, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    assert(call("hello", {{"token", config.token}}).at("ok"));
    assert(call("acquire").at("ok"));
    const auto velocity = [&](double vx, double vy = 0) {
        return call("velocity", {{"vx", vx}, {"vy", vy}, {"wz", 0}});
    };
    const auto lock = [&](uint64_t sequence) {
        status.policy_switch = {0, robot_base::PolicySwitchStatus::Phase::READY, "stand",
            robot_base::kMotionRearmPrefix + std::to_string(sequence) + "] "};
        service.UpdateStatus(status, {});
    };
    assert(velocity(.5).at("ok"));
    lock(10);
    assert(DecodeStatus(Encode(service.Snapshot())).motion_rearm_required);
    assert(service.Command().vx == 0 && service.Command().motion_rearm_sequence == 0);
    assert(velocity(.5).at("code") == "neutral_required");
    assert(velocity(0, .2).at("code") == "neutral_required");
    assert(service.Command().motion_rearm_sequence == 0);
    assert(velocity(0).at("ok"));
    assert(service.Command().motion_rearm_sequence == 10);
    lock(10);
    assert(velocity(.5).at("code") == "neutral_required" && service.Command().motion_rearm_sequence == 10);
    lock(11);
    assert(service.Command().motion_rearm_sequence == 0);
    assert(velocity(0).at("ok") && service.Command().motion_rearm_sequence == 11);
    status.policy_switch = {};
    service.UpdateStatus(status, {});
    assert(!service.Snapshot().motion_rearm_required);
    assert(service.Command().motion_rearm_sequence == 0 && service.Snapshot().target_velocity.vx == 0);
    assert(velocity(.5).at("code") == "ok" && service.Snapshot().target_velocity.vx == .5);
}

void TestAdministrator() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    Config config;
    config.token = "public-pairing-test";
    config.control_token = "local-control-test";
    config.admin_password_hash = "pbkdf2-sha256:100000:00112233445566778899aabbccddeeff:"
        "ce640bcfa4ac6c9479894ecb9990fe597e6f6e4f6878e84ebbcce384bbb4f7b2";
    config.full_audio = true;
    Service service(config);
    const auto browser = service.Open("preview-test-ticket"), terminal = service.Open();
    uint64_t request_id = 0;
    const auto call = [&](uint64_t session, const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++request_id}, {"op", op}, {"args", args}});
    };
    robot_base::ControlStatus status;
    status.hmi_connected = true;
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    assert(call(browser, "hello", {{"token", config.token}}).at("ok"));
    assert(call(terminal, "hello", {{"token", config.control_token}}).at("ok"));
    assert(!service.StatusMessage(browser).at("admin") && service.StatusMessage(terminal).at("admin"));
    assert(!service.PreviewAuthorized("preview-test-ticket"));
    assert(service.Catalog().at("admin_required"));
    assert(service.Catalog().dump().find(config.admin_password_hash) == std::string::npos);
    assert(call(browser, "status").at("ok"));
    for (const auto *op : {"acquire", "stop", "cancel", "ack", "velocity", "interaction", "planner",
            "planner_stop", "audio_ticket"})
        assert(call(browser, op).at("code") == "admin_required");
    assert(call(browser, "state", {{"state", "POWER_OFF"}}).at("code") == "admin_required");
    assert(call(terminal, "acquire").at("ok"));
    const auto await_login = [&] {
        for (int i = 0; i < 1000 && service.StatusMessage(browser).at("admin_login_pending"); ++i) {
            // Password work runs independently while normal service requests continue.
            service.UpdateStatus(status, {});
            assert(call(terminal, "renew").at("ok"));
            service.Tick();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        assert(!service.StatusMessage(browser).at("admin_login_pending"));
    };
    assert(call(browser, "admin_login", {{"password", "wrong"}}).at("code") == "pending");
    await_login();
    assert(!service.StatusMessage(browser).at("admin"));
    assert(service.StatusMessage(browser).at("admin_login_error") == "incorrect_password");
    assert(call(browser, "admin_login", {{"password", "test-admin-only"}}).at("ok"));
    await_login();
    assert(service.StatusMessage(browser).at("admin") && !service.Snapshot(browser).owns_control);
    assert(service.PreviewAuthorized("preview-test-ticket") && !service.PreviewAuthorized(config.token));
    assert(call(terminal, "release").at("ok"));
    assert(call(browser, "acquire").at("ok"));
    const auto device = call(browser, "audio_ticket", {{"kind", "device"}}).at("data").at("ticket").get<std::string>();
    assert(!service.TakeAudioTicket(device, "tts"));
    assert(service.TakeAudioTicket(device, "device") && !service.TakeAudioTicket(device, "device"));
    const auto tts = call(browser, "audio_ticket", {{"kind", "tts"}}).at("data").at("ticket").get<std::string>();
    assert(call(browser, "admin_logout").at("ok"));
    assert(!service.TakeAudioTicket(tts, "tts"));
    assert(!service.PreviewAuthorized("preview-test-ticket"));
    assert(!service.StatusMessage(browser).at("admin") && !service.Snapshot(browser).owns_control);
    assert(service.Command().key == 0);
    assert(call(browser, "acquire").at("code") == "admin_required");
    assert(call(terminal, "acquire").at("ok"));
    for (int i = 0; i < 3; ++i) {
        assert(call(browser, "admin_login", {{"password", "wrong"}}).at("ok"));
        await_login();
    }
    assert(call(browser, "admin_login", {{"password", "test-admin-only"}}).at("code") == "rate_limited");
    assert(DecodeStatus(service.StatusMessage(browser)).state == "POWER_OFF");
    config.admin_password_hash = "invalid";
    bool rejected = false;
    try { Service invalid(config); } catch (const std::exception &) { rejected = true; }
    assert(rejected);
}

void TestTrajectory() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    char directory[] = "/tmp/operator-trajectory-XXXXXX";
    assert(mkdtemp(directory));
    const std::filesystem::path root(directory);
    const auto path = root / "runtime.yaml";
    std::ofstream(path) << "robot_base: {name: test}\n"
        "behavior_manager:\n  trajectory:\n    enabled: true\n"
        "    catalog_file: linglong.yaml\n    catalog: upper_body_actions\n";
    std::ofstream(root / "linglong.yaml") << "upper_body_actions:\n"
        "  action_names: [wave, bow]\n  actions:\n    wave: {display_name: Wave}\n";
    std::ofstream(path, std::ios::app) << "operator_service: {booth_profile: booth.yaml, hotspot_profile_name: demo}\n";
    std::ofstream(root / "booth.yaml") << "title: Visitor tour\nsteps:\n"
        "  - {id: intro, label: Welcome, action: wave, text: Hello, aliases: [Welcome]}\n"
        "  - {id: bye, label: Goodbye, action: wave, text: Farewell}\n";
    auto config = LoadConfig(path.string());
    assert(config.hotspot_profile_name == "demo" && config.hotspot_profile_uuid.empty());
    assert(config.trajectory_enabled && config.policies.empty());
    assert(config.actions.size() == 2 && config.actions[0].key == "wave");
    assert(config.actions[0].display_name == "Wave" && config.actions[1].display_name == "bow");
    config.token = "trajectory-test";
    Service service(config);
    const auto session = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
    };
    assert(call("hello", {{"token", config.token}}));
    assert(service.Catalog().at("trajectory_enabled").get<bool>());
    assert(service.Catalog().at("policies").empty());
    assert(service.Catalog().at("actions").size() == 2);
    robot_base::ControlStatus status;
    status.hmi_connected = true;
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    assert(call("acquire"));
    assert(!call("policy", {{"policy", "wave"}}));
    assert(!call("interaction", {{"action", "wave"}}));
    assert(!call("state", {{"state", "TRAJECTORY"}}));
    status.mode = robot_base::ControlMode::ZERO;
    service.UpdateStatus(status, {});
    assert(!call("state", {{"state", "TRAJECTORY"}}));
    status.zero_ready = true;
    service.UpdateStatus(status, {});
    assert(!call("state", {{"state", "RL"}}));
    assert(call("state", {{"state", "TRAJECTORY"}}));
    assert(service.Command().key == 3);
    service.Tick();
    assert(service.Command().key == 3);
    status.mode = robot_base::ControlMode::TRAJECTORY;
    service.UpdateStatus(status, {});
    assert(service.Command().key == 0 && service.Snapshot().request.phase == "completed");
    const auto decoded = DecodeStatus(Encode(service.Snapshot()));
    assert(decoded.state == "TRAJECTORY" && decoded.trajectory_enabled && decoded.policy.empty());
    assert(decoded.rl_hz == 0 && decoded.velocity.vx == 0);
    auto legacy = Encode(Status{});
    legacy.erase("trajectory_enabled");
    assert(!DecodeStatus(legacy).trajectory_enabled);
    assert(!call("velocity", {{"vx", 1}, {"vy", 0}, {"wz", 0}}));
    assert(!call("reference_start"));
    assert(!call("interaction", {{"action", "unknown"}}));
    const auto booth = service.Catalog().at("booth");
    assert(booth.at("title") == "Visitor tour" && booth.at("steps").size() == 2);
    assert(booth.at("steps")[0].at("aliases")[0] == "Welcome");
    assert(booth.at("steps")[1].at("id") == "bye");
    assert(!call("interaction", {{"action", "bow"}, {"booth_step", "intro"}}));
    const auto reply = service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", "interaction"},
        {"args", {{"action", "wave"}, {"booth_step", "bye"}}}});
    const auto ticket = reply.at("data").at("booth_ticket").get<std::string>();
    assert(!service.TakeBoothNarration(ticket));
    service.Tick();
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::START);
    status.interaction = {service.Command().interaction.sequence, true,
        robot_base::InteractionStatus::Phase::PLAYING, 0.3F, "wave"};
    service.UpdateStatus(status, {});
    assert(service.Snapshot().request.phase == "completed");
    assert(!service.TakeBoothNarration("wrong-ticket"));
    assert(service.TakeBoothNarration(ticket).value() == "Farewell");
    assert(!service.TakeBoothNarration(ticket));
    const auto action_sequence = service.Command().interaction.sequence;
    assert(!call("booth_voice_ticket", {{"sequence", 0}}));
    const auto retry = service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", "booth_voice_ticket"},
        {"args", {{"sequence", service.Snapshot().request.sequence}}}});
    assert(service.TakeBoothNarration(retry.at("data").at("ticket")).value() == "Farewell");
    assert(service.Command().interaction.sequence == action_sequence);
    assert(!call("interaction", {{"action", "bow"}}));
    assert(call("cancel"));
    service.Tick();
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::CANCEL);
    status.interaction.sequence = service.Command().interaction.sequence;
    status.interaction.phase = robot_base::InteractionStatus::Phase::IDLE;
    service.UpdateStatus(status, {});
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::NONE);
    assert(call("interaction", {{"action", "bow"}}));
    service.Disconnect(session);
    service.Tick();
    assert(service.Snapshot().request.phase == "cancelled");
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::CANCEL);

    std::filesystem::remove(root / "linglong.yaml");
    bool rejected = false;
    try { (void)LoadConfig(path.string()); } catch (const std::exception &) { rejected = true; }
    assert(rejected);
    std::ofstream(path) << "behavior_manager:\n  trajectory:\n    enabled: true\n"
        "    action_names: [wave]\n    actions:\n      wave: {display_name: Wave}\n";
    const auto inline_config = LoadConfig(path.string());
    assert(inline_config.trajectory_enabled && inline_config.actions.size() == 1);
    assert(inline_config.actions[0].key == "wave" && inline_config.actions[0].display_name == "Wave");
    std::ofstream(path) << "behavior_manager: {trajectory: {enabled: false}}\n";
    assert(!LoadConfig(path.string()).trajectory_enabled);
    assert(LoadConfig(path.string()).voice_chat_port == 0);
    std::ofstream(path) << "operator_service: {voice_chat_port: 8442}\n";
    const auto voice_config = LoadConfig(path.string());
    assert(voice_config.voice_chat_port == 8442);
    assert(Service(voice_config).Catalog().at("voice_chat_port").get<int>() == 8442);
    std::ofstream(path) << "operator_service: {voice_chat_port: 70000}\n";
    rejected = false;
    try { (void)LoadConfig(path.string()); } catch (const std::exception &) { rejected = true; }
    assert(rejected);
    std::ofstream(path) << "rl_policy:\n  onnx_infer:\n"
        "    policy_names: [motions]\n    policies:\n"
        "      motions:\n        display_name: Motion mode\n        switch_group: whole_body\n"
        "        policy_actions:\n          idle_policy: idle\n          action_names: [wave, bow]\n"
        "          actions:\n            wave: {policy: wave_model, display_name: Wave}\n"
        "            bow: {policy: bow_model, display_name: Bow}\n"
        "      idle: {}\n      wave_model: {}\n      bow_model: {}\n";
    const auto modes = LoadConfig(path.string());
    assert(modes.policies.size() == 1 && modes.policies.front().name == "motions");
    assert(modes.policies.front().display_name == "Motion mode");
    assert(!modes.policies.front().manual_reference && modes.policies.front().actions.size() == 2);
    assert(modes.policies.front().actions[0].key == "wave" && modes.policies.front().actions[0].display_name == "Wave");
    assert(Service(modes).Catalog().at("policies").size() == 1);
    std::filesystem::remove_all(root);
}
// The catalog and the request checks follow the environment reported by the driver.
void TestStartupModes() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Mode = robot_base::ControlMode;
    using Environment = robot_base::RuntimeEnvironment;
    for (bool seat : {false, true}) {
        Config config;
        config.token = "seat-test";
        config.status_timeout = 2;
        config.lease_ms = 3000;
        config.policies.push_back({"stand", false, {-0.2, 0, -1}, {0.7, 0, 1}, {}});
        config.seat_environments = {seat, seat};
        const auto signal = std::filesystem::temp_directory_path() /
            ("sim_startup_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        config.sim_startup_file = signal.string();
        Service service(config);
        robot_base::ControlStatus status;
        status.mode = Mode::ZERO;
        status.zero_ready = true;
        status.active_policy = "stand";
        status.hmi_connected = true;
        status.environment = Environment::REAL;
        service.UpdateStatus(status, {});
        service.UpdateStatus(status, {});
        const auto session = service.Open();
        uint64_t id = 0;
        const auto call = [&](const std::string &op, const Json &args = Json::object()) {
            return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
        };
        assert(call("hello", {{"token", config.token}}).at("ok"));
        assert(call("acquire").at("ok"));
        const Json home = {{"state", "HOME"}};
        const Json sit = {{"state", "HOME"}, {"sit_down", true}};
        const Json seated = {{"mode", "seated"}};
        assert(!call("startup", seated).at("ok"));
        status.mode = Mode::POWER_OFF;
        status.zero_ready = false;
        service.UpdateStatus(status, {});
        assert(call("startup", seated).at("ok") == seat);
        if (seat) {
            assert(service.Command().key == robot_base::kCommandSeatedStartup);
            status.seated_startup = true;
            service.UpdateStatus(status, {});
            assert(service.StatusMessage(session).at("startup") == "seated");
            assert(service.Command().key == 0);
            const Json damp = {{"state", "DAMP"}};
            assert(!call("state", damp).at("ok"));
            status.seat_ready = true;
            status.packet_sequence = 110;
            service.UpdateStatus(status, {});
            assert(service.Command().key == 0);
            assert(call("state", damp).at("ok"));
            assert(service.Command().key == 1);
            const auto refused = service.Command().seat_request_sequence;
            service.MarkCommandSent();
            service.Tick();
            assert(refused == 110 && service.Command().seat_request_sequence == refused);
            status.seat_ready = false;
            ++status.packet_sequence;
            service.UpdateStatus(status, {});
            assert(service.Snapshot().request.phase == "cancelled" && service.Command().key == 0);
            assert(service.Command().seat_request_sequence == refused);
            status.seat_ready = true;
            ++status.packet_sequence;
            service.UpdateStatus(status, {});
            assert(service.Command().key == 0);
            assert(call("state", damp).at("ok"));
            assert(service.Command().seat_request_sequence == status.packet_sequence);
            // A newly started HMI continues in control's sequence space.
            Service restarted(config);
            restarted.UpdateStatus(status, {});
            ++status.packet_sequence;
            restarted.UpdateStatus(status, {});
            assert(restarted.Command().key == 0);
            assert(restarted.Command().seat_request_sequence == service.Command().seat_request_sequence);
            const auto client = restarted.Open();
            const auto send = [&](const std::string &op, const Json &args) {
                return restarted.Handle(client, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok");
            };
            assert(send("hello", {{"token", config.token}}) && send("acquire", Json::object()));
            assert(send("state", damp));
            assert(restarted.Command().seat_request_sequence == status.packet_sequence);
            assert(restarted.Command().seat_request_sequence > service.Command().seat_request_sequence);
            status.seat_ready = false;
            service.UpdateStatus(status, {});
            assert(call("startup", {{"mode", "suspended"}}).at("ok"));
            assert(service.Command().key == robot_base::kCommandSuspendedStartup);
            status.seated_startup = false;
            service.UpdateStatus(status, {});
        }
        status.environment = Environment::SIMULATION;
        status.seated_startup = seat;
        service.UpdateStatus(status, {});
        assert(!std::filesystem::exists(signal));  // Hardware selection never requests a sim restart.
        assert(!call("startup", {{"mode", "invalid"}}).at("ok"));
        status.mode = Mode::DAMP;
        service.UpdateStatus(status, {});
        if (seat) {
            using Phase = robot_base::PolicySwitchStatus::Phase;
            assert(call("policy", {{"policy", "stand"}}).at("ok"));
            status.policy_switch = {service.Command().policy_request_sequence, Phase::PREPARING, "stand", {}};
            service.UpdateStatus(status, {});
            assert(!call("state", home).at("ok"));
            status.policy_switch.phase = Phase::READY;
            service.UpdateStatus(status, {});
            assert(!call("state", home).at("ok"));  // Still waiting for posture.
        }
        assert(!call("startup", seated).at("ok"));
        status.seat_ready = seat;
        ++status.packet_sequence;
        service.UpdateStatus(status, {});
        assert(service.Command().key == 0);  // No delayed execution of an earlier request.
        assert(call("state", home).at("ok"));
        assert(service.Command().key == 4);
        assert((service.Command().seat_request_sequence != 0) == seat);
        status.mode = Mode::HOME;
        status.seat_ready = false;
        status.interaction.progress = 0;
        service.UpdateStatus(status, {});
        status.mode = Mode::RL;
        service.UpdateStatus(status, {});
        assert(!call("state", home).at("ok"));
        status.seat_ready = seat;
        status.active_policy = "other";
        service.UpdateStatus(status, {});
        assert(!call("state", sit).at("ok"));
        status.active_policy = "stand";
        service.UpdateStatus(status, {});
        assert(!call("state", home).at("ok"));
        assert(call("state", sit).at("ok") == seat);
        if (!seat) continue;
        assert(service.Command().key == robot_base::kCommandSitDown);
        assert(call("velocity", {{"vx", 0.1}, {"vy", 0}, {"wz", 0}}).at("ok"));
        assert(service.Snapshot().request.phase == "cancelled" && service.Command().key == 0);
        assert(call("velocity", {{"vx", 0}, {"vy", 0}, {"wz", 0}}).at("ok"));
        // Neutral changes the target. Wait for the service ramp before requesting a seat again.
        for (int i = 0; i < 150 && service.Command().vx != 0; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            service.Tick();
        }
        assert(service.Command().vx == 0);
        assert(call("state", sit).at("ok"));
        service.MarkCommandSent();
        // A delayed acknowledgement can arrive after 500 ms with feedback and control still valid.
        std::this_thread::sleep_for(std::chrono::milliseconds(550));
        service.Tick();
        assert(service.Snapshot().request.phase == "accepted");
        assert(service.Command().key == robot_base::kCommandSitDown);
        status.mode = Mode::HOME;
        status.interaction.progress = 0.9f;
        service.UpdateStatus(status, {});
        assert(service.Snapshot().request.phase == "completed" && service.Command().key == 0);
        assert(!call("state", {{"state", "ZERO"}}).at("ok"));
        status.interaction.progress = 1;
        status.seat_ready = false;
        service.UpdateStatus(status, {});
        assert(!call("state", {{"state", "ZERO"}}).at("ok"));
        status.seat_ready = true;
        ++status.packet_sequence;
        service.UpdateStatus(status, {});
        assert(service.Command().key == 0);
        assert(call("state", {{"state", "ZERO"}}).at("ok"));
        assert(service.Command().seat_request_sequence != 0);
        status.mode = Mode::ZERO;
        status.zero_ready = true;
        service.UpdateStatus(status, {});
        assert(!call("state", home).at("ok"));
        assert(call("state", sit).at("ok"));
        status.seat_ready = false;
        service.UpdateStatus(status, {});
        assert(service.Snapshot().request.phase == "cancelled" && service.Command().key == 0);
        status.seat_ready = true;
        service.UpdateStatus(status, {});
        assert(service.Command().key == 0);
        assert(call("state", sit).at("ok"));
        status.mode = Mode::HOME;
        service.UpdateStatus(status, {});
        status.mode = Mode::POWER_OFF;
        service.UpdateStatus(status, {});
        assert(call("startup", {{"mode", "suspended"}}).at("ok"));
        assert(service.StatusMessage(session).at("restarting"));
        assert(!call("state", {{"state", "DAMP"}}).at("ok"));
        std::string choice;
        std::ifstream(signal) >> choice;
        assert(choice == "suspended");
        std::filesystem::remove(signal);
    }
}

void TestEnvironment() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Environment = robot_base::RuntimeEnvironment;
    const auto root = std::filesystem::temp_directory_path() /
        ("operator_environment_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(root);
    const auto path = root / "config.yaml";
    std::ofstream(path) << "rl_policy:\n  onnx_infer:\n"
        "    policy_names: [walk, show]\n    policies:\n"
        "      walk:\n        policy_adapter: {type: sonic, catalog: walk_actions}\n"
        "      show:\n        enabled_in: [sim]\n        switch_group: whole_body\n"
        "        policy_actions:\n          idle_policy: walk\n          action_names: [wave]\n"
        "          actions:\n            wave: {policy: wave_model}\n"
        "      wave_model: {}\n"
        "walk_actions:\n  action_names: [stand, flip]\n  actions:\n"
        "    stand: {display_name: Stand}\n    flip: {display_name: Flip, enabled_in: [sim]}\n";
    {
        // Driver tasks follow the policy's own actions, on the listed policies only.
        const auto with_task = root / "task.yaml";
        std::filesystem::copy_file(path, with_task);
        std::ofstream(with_task, std::ios::app) << "behavior_manager:\n  driver_tasks:\n    action_names: [pick]\n"
            "    actions:\n      pick: {display_name: Pick, enabled_in: [sim], policies: [walk]}\n";
        const auto loaded = LoadConfig(with_task.string());
        assert(loaded.policies[0].actions.size() == 3 && loaded.policies[1].actions.size() == 1);
        assert(loaded.policies[0].actions[2].key == "pick" && loaded.policies[0].actions[2].display_name == "Pick");
        const auto environments = loaded.action_environments.at("walk").at("pick");
        assert(environments.simulation && !environments.real);
    }
    auto config = LoadConfig(path.string());
    std::filesystem::remove_all(root);
    assert(config.policies.size() == 2 && config.policies[0].actions.size() == 2);
    config.token = "environment-test";
    config.status_timeout = 5;
    config.lease_ms = 5000;
    Service service(config);
    // Until the driver reports its backend only unrestricted entries are listed.
    auto catalog = service.Catalog();
    assert(catalog.at("environment") == "unknown" && catalog.at("policies").size() == 1);
    assert(catalog.at("policies")[0].at("name") == "walk" && catalog.at("policies")[0].at("actions").size() == 1);
    robot_base::ControlStatus status;
    status.active_policy = "walk";
    status.hmi_connected = true;
    status.environment = Environment::REAL;
    const auto revision = service.CatalogRevision();
    service.UpdateStatus(status, {});
    service.UpdateStatus(status, {});
    assert(service.CatalogRevision() == revision + 1);
    catalog = service.Catalog();
    assert(catalog.at("environment") == "real" && catalog.at("policies").size() == 1);
    assert(catalog.at("policies")[0].at("actions").size() == 1 &&
        catalog.at("policies")[0].at("actions")[0].at("key") == "stand");
    assert(service.Snapshot().environment == "real");
    const auto session = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    assert(call("hello", {{"token", config.token}}).at("data").at("catalog").at("policies").size() == 1);
    assert(call("acquire").at("ok"));
    auto reply = call("policy", {{"policy", "show"}});
    assert(!reply.at("ok") && reply.at("code") == "unavailable");
    status.mode = robot_base::ControlMode::RL;
    service.UpdateStatus(status, {});
    reply = call("interaction", {{"action", "flip"}});
    assert(!reply.at("ok") && reply.at("code") == "unavailable");
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::NONE);
    status.environment = Environment::SIMULATION;
    service.UpdateStatus(status, {});
    assert(service.CatalogRevision() == revision + 2);
    catalog = service.Catalog();
    assert(catalog.at("environment") == "sim" && catalog.at("policies").size() == 2);
    assert(catalog.at("policies")[0].at("actions").size() == 2);
    assert(DecodeStatus(service.StatusMessage(session)).environment == "sim");
    assert(call("interaction", {{"action", "flip"}}).at("ok"));
    assert(service.Command().interaction.action == "flip");
    // A selected policy that the environment disables cannot enter RL.
    status.mode = robot_base::ControlMode::ZERO;
    status.zero_ready = true;
    status.active_policy = "show";
    status.environment = Environment::REAL;
    service.UpdateStatus(status, {});
    assert(call("release").at("ok"));
    assert(call("acquire").at("ok"));
    reply = call("state", {{"state", "RL"}});
    assert(!reply.at("ok") && reply.at("code") == "unavailable");
}
void TestPlanner() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Environment = robot_base::RuntimeEnvironment;
    using Phase = robot_base::PlannerStatus::Phase;
    using Operation = robot_base::PlannerRequest::Operation;
    const auto root = std::filesystem::temp_directory_path() /
        ("operator_planner_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(root);
    const auto path = root / "config.yaml";
    const std::string yaml = "rl_policy:\n  onnx_infer:\n"
        "    policy_names: [track, plain]\n    policies:\n"
        "      track:\n"
        "        command:\n          limits: {max_vx: 0.2, max_vy: 0.2, max_wz: 0.2}\n"
        "        policy_adapter:\n          type: sonic\n          catalog: track_actions\n"
        "          planners: [walker, writer, lab]\n          auto_planner: lab\n"
        "      plain: {}\n"
        "track_actions:\n  action_names: [wave]\n  actions:\n    wave: {display_name: Wave}\n"
        "motion_planners:\n"
        "  walker:\n    display_name: 行走规划\n    type: walker_model\n"
        "    command:\n      limits: {min_vx: -0.3, max_vx: 0.8, max_vy: 0.5, max_wz: 1.0}\n"
        "      teleop: {slow_limits: [0.4, 0.2, 0.5], fast_limits: [0.8, 0.5, 1.0]}\n"
        "      smoothing: false\n"
        "  writer: {type: text_to_motion, category: offline}\n"
        "  lab: {type: lab_model, enabled_in: [sim]}\n";
    const auto load = [&](const std::string &text) {
        std::ofstream(path) << text;
        return LoadConfig(path.string());
    };
    const auto rejected = [&](std::string text, const std::string &from, const std::string &to) {
        const auto at = text.find(from);
        assert(at != std::string::npos);
        text.replace(at, from.size(), to);
        try {
            load(text);
        } catch (const std::exception &) {
            return true;
        }
        return false;
    };
    const auto near = [](double value, double expected) { return std::abs(value - expected) < 1e-6; };
    assert(rejected(yaml, "[walker, writer, lab]", "[walker, ghost]"));   // Not registered.
    assert(rejected(yaml, "[walker, writer, lab]", "[walker, walker]"));  // Listed twice.
    assert(rejected(yaml, "[walker, writer, lab]", "walker"));            // Not a list.
    assert(rejected(yaml, "category: offline", "category: sometimes"));
    assert(rejected(yaml, "slow_limits: [0.4, 0.2, 0.5]", "slow_limits: [0.9, 0.2, 0.5]"));
    assert(rejected(yaml, "min_vx: -0.3, max_vx: 0.8, max_vy: 0.5, max_wz: 1.0", "max_vx: 0.8"));
    assert(rejected(yaml, "type: walker_model\n", ""));
    assert(rejected(yaml, "[walker, writer, lab]", "{walker: true}"));
    assert(rejected(yaml, "[walker, writer, lab]", "[walker, [writer]]"));
    auto config = load(yaml);
    std::filesystem::remove_all(root);
    assert(config.policies.size() == 2 && config.policies[1].planners.empty());
    assert(config.policies[0].planners.size() == 3 && config.policies[0].auto_planner == "lab");
    {
        const auto &walker = config.policies[0].planners[0];
        assert(walker.name == "walker" && walker.display_name == "行走规划");
        assert(walker.category == "realtime" && walker.type == "walker_model" && !walker.client_smoothing);
        assert(near(walker.minimum.vx, -0.3) && near(walker.maximum.vx, 0.8));
        assert(near(walker.minimum.vy, -0.5) && near(walker.maximum.wz, 1.0));
        assert(walker.slow_limits->vx == 0.4 && walker.fast_limits->wz == 1.0);
        const auto &writer = config.policies[0].planners[1];
        assert(writer.name == "writer" && writer.display_name == "writer" && writer.category == "offline");
        assert(writer.client_smoothing && !writer.slow_limits && writer.maximum.vx == 0);
    }
    config.token = "planner-test";
    config.status_timeout = 5;
    config.lease_ms = 5000;
    Service service(config);
    const auto planners = [&] { return service.Catalog().at("policies")[0].at("planners"); };
    const auto auto_planner = [&] {
        return service.Catalog().at("policies")[0].at("auto_planner").get<std::string>();
    };
    // Until the driver reports its backend the simulation-only planner is hidden.
    assert(planners().size() == 2 && auto_planner().empty());
    assert(service.Catalog().at("policies")[1].at("planners").empty());
    robot_base::ControlStatus status;
    status.active_policy = "plain";
    status.hmi_connected = true;
    status.environment = Environment::SIMULATION;
    const auto update = [&] { service.UpdateStatus(status, {}); };
    update();
    update();
    assert(planners().size() == 3 && auto_planner() == "lab");
    {
        const auto decoded = DecodePolicy(service.Catalog().at("policies")[0]);
        assert(decoded.planners.size() == 3 && decoded.auto_planner == "lab");
        const auto &walker = decoded.planners[0];
        assert(walker.name == "walker" && walker.display_name == "行走规划");
        assert(walker.category == "realtime" && walker.type == "walker_model" && !walker.client_smoothing);
        assert(near(walker.minimum.vx, -0.3) && near(walker.maximum.vx, 0.8) && walker.HasSpeedModes());
        assert(walker.slow_limits->vx == 0.4 && walker.fast_limits->vx == 0.8);
        assert(decoded.planners[1].category == "offline" && !decoded.planners[1].HasSpeedModes());
        assert(decoded.planners[2].name == "lab");
        // Catalogs of older services carry no planner fields.
        auto legacy = service.Catalog().at("policies")[0];
        legacy.erase("planners");
        legacy.erase("auto_planner");
        assert(DecodePolicy(legacy).planners.empty() && DecodePolicy(legacy).auto_planner.empty());
        Json status_message = Encode(service.Snapshot());
        status_message.erase("planner");
        assert(DecodeStatus(status_message).planner.phase == "IDLE" && !DecodeStatus(status_message).planner.Engaged());
    }
    const auto session = service.Open();
    uint64_t id = 0;
    const auto call = [&](const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    const auto refused = [&](const std::string &code, const std::string &op, const Json &args = Json::object()) {
        const auto reply = call(op, args);
        return !reply.at("ok").get<bool>() && reply.at("code") == code;
    };
    const auto snapshot = [&] { return DecodeStatus(Encode(service.Snapshot(session))); };
    const auto idle = [&] { return service.Command().planner.operation == Operation::NONE &&
        service.Command().planner.planner.empty() && service.Command().planner.argument.empty(); };
    assert(call("hello", {{"token", config.token}}).at("ok"));
    assert(call("acquire").at("ok"));
    // Planners run inside RL and belong to the active policy.
    assert(refused("not_ready", "planner", {{"name", "walker"}}));
    assert(refused("not_ready", "planner_stop"));
    status.mode = robot_base::ControlMode::RL;
    update();
    assert(refused("bad_request", "planner", {{"name", "walker"}}));
    status.active_policy = "track";
    update();
    assert(refused("bad_request", "planner"));
    assert(refused("bad_request", "planner", {{"name", "ghost"}}));
    assert(refused("bad_request", "planner",
        {{"name", "writer"}, {"argument", std::string(robot_base::kPlannerArgumentMaxLength + 1, 'x')}}));
    assert(refused("bad_request", "planner", {{"name", "writer"}, {"argument", "two\nlines"}}));
    status.environment = Environment::REAL;
    update();
    assert(planners().size() == 2 && auto_planner().empty());
    assert(refused("unavailable", "planner", {{"name", "lab"}}));
    status.environment = Environment::SIMULATION;
    status.interaction.phase = robot_base::InteractionStatus::Phase::PLAYING;
    update();
    assert(refused("not_ready", "planner", {{"name", "walker"}}));  // An action is playing.
    status.interaction.phase = robot_base::InteractionStatus::Phase::IDLE;
    update();
    assert(idle() && service.Command().planner.sequence == 0);
    for (const bool sent : {false, true}) {
        for (const bool expired : {false, true}) {
            auto pending_config = config;
            pending_config.request_timeout = 0;
            Service pending(pending_config);
            pending.UpdateStatus(status, {});
            pending.UpdateStatus(status, {});
            const auto peer = pending.Open();
            const auto invoke = [&](uint64_t id, const std::string &op, const Json &args) {
                return pending.Handle(peer, {{"v", 1}, {"id", id}, {"op", op}, {"args", args}}).at("ok");
            };
            assert(invoke(1, "hello", {{"token", config.token}}));
            assert(invoke(2, "acquire", Json::object()));
            assert(invoke(3, "planner", {{"name", "writer"}}));
            const auto start = pending.Command().planner.sequence;
            if (sent) pending.MarkCommandSent();
            if (expired) pending.Tick();
            else pending.Disconnect(peer);
            const auto cancelled = pending.Command().planner;
            assert(cancelled.operation == (sent ? Operation::STOP : Operation::NONE));
            assert(cancelled.planner.empty() && cancelled.argument.empty());
            assert(!sent || cancelled.sequence > start);
            assert(pending.Snapshot().request.phase == (expired ? "expired" : "cancelled"));
        }
    }
    // Stopping when nothing runs is answered without asking control.
    auto reply = call("planner_stop");
    assert(reply.at("ok") && reply.at("code") == "ok" && idle());

    // Velocity follows the policy until the planner reports RUNNING.
    const auto teleop = [&](double vx, double vy = 0, double wz = 0) {
        return call("teleop", {{"vx", vx}, {"vy", vy}, {"wz", wz}}).at("data").at("target_velocity");
    };
    assert(near(teleop(1).at("vx"), 0.08));
    reply = call("planner", {{"name", "walker"}});
    assert(reply.at("ok") && reply.at("code") == "accepted");
    assert(reply.at("data").at("request").at("operation") == "planner");
    const auto start_sequence = service.Command().planner.sequence;
    assert(start_sequence == 1 && service.Command().planner.operation == Operation::START);
    assert(service.Command().planner.planner == "walker" && service.Command().planner.argument.empty());
    assert(snapshot().request.phase == "accepted" && snapshot().request.operation == "planner");
    assert(refused("busy", "planner_stop"));
    status.planner.sequence = start_sequence;
    status.planner.request_accepted = true;
    status.planner.phase = Phase::LOADING;
    status.planner.planner = "walker";
    update();
    assert(snapshot().request.phase == "completed" && idle());
    assert(snapshot().planner.name == "walker" && snapshot().planner.phase == "LOADING");
    assert(snapshot().planner.Engaged() && snapshot().planner.accepted &&
        snapshot().planner.sequence == start_sequence);
    assert(near(teleop(1).at("vx"), 0.08));
    // The planner holds the reference: actions wait, another planner cannot start.
    assert(refused("not_ready", "interaction", {{"action", "wave"}}));
    assert(refused("not_ready", "cancel"));
    assert(refused("not_ready", "planner", {{"name", "writer"}}));
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::NONE);
    status.planner.phase = Phase::WARMING;
    update();
    assert(snapshot().planner.phase == "WARMING" && snapshot().planner.Engaged());
    assert(call("preset", {{"name", "fast"}}).at("ok") && snapshot().teleop_preset == "fast");
    const auto preset_sequence = snapshot().teleop_preset_sequence;

    // RUNNING: velocity commands use the planner's range, presets and smoothing.
    status.planner.phase = Phase::RUNNING;
    status.planner.plan_count = 3;
    status.planner.plan_rate_hz = 9.5F;
    status.planner.last_plan_ms = 104.0F;
    status.planner.reference_remaining_s = 1.25F;
    update();
    assert(service.Command().vx == 0);
    assert(snapshot().teleop_preset == "slow" && snapshot().teleop_preset_sequence == preset_sequence + 1);
    assert(snapshot().planner.phase == "RUNNING" && snapshot().planner.plan_count == 3);
    assert(snapshot().planner.plan_rate_hz == 9.5 && snapshot().planner.last_plan_ms == 104.0);
    assert(snapshot().planner.reference_remaining_s == 1.25);
    auto target = teleop(1, -1);
    assert(near(target.at("vx"), 0.4) && near(target.at("vy"), -0.2));
    assert(near(service.Command().vx, 0.4) && near(service.Command().vy, -0.2));  // Not ramped.
    assert(call("preset", {{"name", "fast"}}).at("ok"));
    assert(near(teleop(1).at("vx"), 0.8) && near(teleop(-1).at("vx"), -0.3));
    reply = call("velocity", {{"vx", 9}, {"vy", 0}, {"wz", -9}});
    assert(near(reply.at("data").at("target_velocity").at("vx"), 0.8));
    assert(near(reply.at("data").at("target_velocity").at("wz"), -1.0));
    assert(refused("not_ready", "interaction", {{"action", "wave"}}));
    // A velocity-driven planner keeps running on a zero command when control is released.
    assert(call("release").at("ok"));
    assert(idle() && service.Command().vx == 0 && service.Command().wz == 0);
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::CANCEL);
    update();
    assert(call("acquire").at("ok"));

    reply = call("planner_stop");
    assert(reply.at("ok") && reply.at("code") == "accepted");
    assert(service.Command().planner.operation == Operation::STOP &&
        service.Command().planner.sequence == start_sequence + 1 && service.Command().planner.planner.empty());
    status.planner.sequence = start_sequence + 1;
    status.planner.phase = Phase::STOPPING;
    update();
    assert(snapshot().request.phase == "completed" && snapshot().request.operation == "planner_stop" && idle());
    assert(snapshot().planner.Engaged() && refused("not_ready", "interaction", {{"action", "wave"}}));
    assert(near(teleop(1).at("vx"), 0.08));  // The policy's range again.
    status.planner.phase = Phase::READY;
    status.planner.plan_count = 0;
    update();
    assert(!snapshot().planner.Engaged());
    reply = call("planner_stop");
    assert(reply.at("ok") && reply.at("code") == "ok" && idle());
    // Actions are available again; a planner cannot start while one plays.
    assert(call("interaction", {{"action", "wave"}}).at("ok"));
    status.interaction.sequence = service.Command().interaction.sequence;
    status.interaction.request_accepted = true;
    status.interaction.phase = robot_base::InteractionStatus::Phase::PLAYING;
    update();
    assert(refused("not_ready", "planner", {{"name", "walker"}}));
    status.interaction.phase = robot_base::InteractionStatus::Phase::FINISHED;
    update();

    // Control rejects a start: the request reports control's reason.
    assert(call("planner", {{"name", "walker"}}).at("ok"));
    status.planner.sequence = service.Command().planner.sequence;
    status.planner.request_accepted = false;
    status.planner.detail = "planner thread is busy";
    update();
    assert(snapshot().request.phase == "rejected" && snapshot().request.message == "planner thread is busy" && idle());
    assert(!snapshot().planner.accepted && snapshot().planner.detail == "planner thread is busy");

    // A failed planner is not engaged; a stop request clears the failure.
    status.planner.phase = Phase::FAILED;
    status.planner.detail = "model file not found";
    update();
    assert(snapshot().planner.phase == "FAILED" && !snapshot().planner.Engaged());
    assert(snapshot().planner.detail == "model file not found");
    reply = call("planner_stop");
    assert(reply.at("code") == "accepted" && service.Command().planner.operation == Operation::STOP);
    status.planner = {};
    status.planner.sequence = service.Command().planner.sequence;
    status.planner.request_accepted = true;
    update();
    assert(snapshot().request.phase == "completed" && snapshot().planner.phase == "IDLE" && idle());

    // Offline planner: the argument travels with the request; the generated
    // motion ends when the operator's control ends.
    const std::string text(robot_base::kPlannerArgumentMaxLength, 'x');
    assert(call("planner", {{"name", "writer"}, {"argument", text}}).at("ok"));
    const auto generate_sequence = service.Command().planner.sequence;
    assert(service.Command().planner.operation == Operation::START &&
        service.Command().planner.planner == "writer" && service.Command().planner.argument == text);
    status.planner.sequence = generate_sequence;
    status.planner.phase = Phase::GENERATING;
    status.planner.planner = "writer";
    update();
    assert(snapshot().request.phase == "completed" && snapshot().planner.phase == "GENERATING" && idle());
    assert(refused("not_ready", "planner", {{"name", "writer"}, {"argument", "again"}}));
    assert(call("release").at("ok"));
    assert(service.Command().planner.operation == Operation::STOP &&
        service.Command().planner.sequence == generate_sequence + 1);
    // The pending stop is dropped once control leaves RL.
    status.mode = robot_base::ControlMode::DAMP;
    status.planner = {};
    update();
    service.Tick();
    assert(idle() && snapshot().planner.phase == "IDLE");

    // A running instruction must not keep moving after the controlling session disconnects.
    auto language = config;
    auto &entry = language.policies[0].planners[0];
    entry.instruction_mode = true;
    entry.presets = {{"open", "Open", {}, "Fridge", {"打开冰箱"}}};
    language.sim_goals[{entry.name, "open"}] = 2;
    language.asr_port = 5583;
    language.asr_token = "not-for-the-web";
    language.preview_paths = {{"track:" + entry.name, "preview_task"}};
    Service controlled(language);
    status.mode = robot_base::ControlMode::RL;
    status.active_policy = "track";
    status.environment = robot_base::RuntimeEnvironment::SIMULATION;
    controlled.UpdateStatus(status, {});
    controlled.UpdateStatus(status, {});
    const auto peer = controlled.Open();
    const auto invoke = [&](const std::string &op, const Json &args) {
        return controlled.Handle(peer, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
    };
    assert(invoke("hello", {{"token", config.token}}) && invoke("acquire", Json::object()));
    const auto task = DecodePolicy(controlled.Catalog().at("policies")[0]).planners[0];
    assert(task.instruction_mode && task.presets.front().group == "Fridge");
    assert(task.presets.front().aliases.front() == "打开冰箱");
    assert(controlled.Catalog().dump().find(language.asr_token) == std::string::npos);
    assert(!invoke("instruction_mic", {{"action", "start"}}));
    assert(controlled.PreviewPath().empty());
    assert(invoke("planner", {{"name", entry.name}}));
    assert(controlled.Command().planner.argument.empty());
    status.planner.phase = Phase::RUNNING;
    status.planner.planner = entry.name;
    status.planner.request_accepted = true;
    status.planner.sequence = controlled.Command().planner.sequence;
    controlled.UpdateStatus(status, {});
    controlled.Tick();
    assert(!invoke("planner", {{"name", entry.name}, {"argument", "   "}}));
    assert(!invoke("planner", {{"name", entry.name}, {"argument", "close the drawer"}}));
    assert(!invoke("planner", {{"name", entry.name}, {"argument", "开冰箱"}}));
    assert(controlled.Command().planner.argument.empty());
    assert(invoke("planner", {{"name", entry.name}, {"argument", "open"}}));
    status.planner.sequence = controlled.Command().planner.sequence;
    controlled.UpdateStatus(status, {});
    controlled.Tick();
    assert(controlled.Snapshot(peer).planner.preset_argument == "open");
    assert(invoke("instruction_mic", {{"action", "start"}}));
    assert(!invoke("instruction_mic", {{"action", "open"}}));
    assert(!controlled.InstructionSession(controlled.Open()));
    assert(controlled.InstructionSession(peer) == status.planner.sequence);
    status.environment = robot_base::RuntimeEnvironment::REAL;
    controlled.UpdateStatus(status, {});
    assert(!controlled.InstructionSession(peer));
    assert(!controlled.Catalog().at("instruction_asr").get<bool>());
    robot_base::RobotFeedback sim;
    sim.stream_id = 42;
    sim.available = sim.fresh = true;
    const auto observe = [&](uint32_t goals, double age = 0) {
        sim.sim_goals = goals;
        ++sim.packet_sequence;
        ++sim.sequence;
        sim.received_at_unix_s = UnixTimeSeconds() - age;
        controlled.UpdateFeedback(sim);
    };
    observe(2);
    assert(controlled.Command().planner.operation == Operation::NONE);
    status.environment = robot_base::RuntimeEnvironment::SIMULATION;
    controlled.UpdateStatus(status, {});
    assert(controlled.PreviewPath() == "preview_task");
    observe(1);
    observe(2, 10);
    sim.fresh = false;
    observe(2);
    sim.fresh = true;
    assert(controlled.Command().planner.operation == Operation::NONE);
    observe(2);
    const auto stop = controlled.Command().planner;
    assert(stop.operation == Operation::START && stop.planner == entry.name && stop.argument.empty());
    observe(2);
    assert(controlled.Command().planner.sequence == stop.sequence);
    status.planner.sequence = stop.sequence;
    controlled.UpdateStatus(status, {});
    controlled.Tick();
    observe(2);
    assert(controlled.Command().planner.operation == Operation::NONE);
    assert(controlled.Snapshot(peer).planner.preset_argument.empty());
    assert(controlled.Snapshot(peer).planner.detail.find("Open") != std::string::npos);
    assert(invoke("planner", {{"name", entry.name}, {"argument", "open"}}));
    observe(2);
    assert(controlled.Command().planner.argument == "open");
    controlled.Disconnect(peer);
    assert(!controlled.InstructionSession(peer));
    assert(controlled.Command().planner.operation == Operation::STOP);
    status.planner.phase = Phase::STOPPING;
    controlled.UpdateStatus(status, {});
    assert(controlled.PreviewPath().empty());
}
// An action of the catalog can name a planner instead of a motion file.
void TestPlannerAction() {
    using namespace operator_service;  // NOLINT(build/namespaces)
    using Environment = robot_base::RuntimeEnvironment;
    using Phase = robot_base::PlannerStatus::Phase;
    using ActionPhase = robot_base::InteractionStatus::Phase;
    using ActionOperation = robot_base::InteractionRequest::Operation;
    using Operation = robot_base::PlannerRequest::Operation;
    const auto path = std::filesystem::temp_directory_path() /
        ("operator_planner_action_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const std::string yaml = R"(
rl_policy:
    onnx_infer:
        policy_names: [track, other]
        policies:
            track: {policy_adapter: {type: sonic, catalog: body_actions, planners: [follow, walker, lab]}}
            other: {policy_adapter: {type: sonic, catalog: body_actions, planners: [walker]}}
body_actions:
    action_names: [stand, teleop, stroll]
    actions:
        stand: {display_name: Stand, file: stand}
        teleop: {display_name: 遥操, planner: follow}
        stroll: {planner: walker, enabled_in: [sim]}
motion_planners:
    follow: {type: brain, enabled_in: [sim]}
    walker: {type: walker_model}
    lab: {type: lab_model}
)";
    const auto load = [&](const std::string &from = "", const std::string &to = "") {
        auto text = yaml;
        const auto at = text.find(from);
        assert(at != std::string::npos);
        std::ofstream(path) << text.replace(at, from.size(), to);
        return LoadConfig(path.string());
    };
    const auto error = [&](const std::string &from, const std::string &to) {
        try {
            load(from, to);
        } catch (const std::exception &e) {
            return std::string(e.what());
        }
        return std::string();
    };
    assert(error("planner: follow}", "planner: ghost}").find("teleop.planner") != std::string::npos);
    assert(error("planner: follow}", "planner: ''}").find("teleop.planner") != std::string::npos);
    assert(error("planner: follow}", "planner: follow, file: teleop}").find("teleop") != std::string::npos);
    auto config = load();
    std::filesystem::remove(path);
    config.token = "operator";
    config.voice_token = "voice";
    config.status_timeout = config.lease_ms = 5000;
    Service service(config);
    const auto listed = [&](int policy) {
        const auto catalog = service.Catalog();
        std::vector<std::string> keys;
        for (const auto &action : catalog.at("policies")[policy].at("actions")) keys.push_back(action.at("key"));
        return keys;
    };
    using Keys = std::vector<std::string>;
    // Both the action and its planner must be enabled in the reported environment.
    assert(listed(0) == Keys{"stand"} && listed(1) == Keys{"stand"});
    robot_base::ControlStatus status;
    status.mode = robot_base::ControlMode::RL;
    status.active_policy = "track";
    status.hmi_connected = true;
    status.environment = Environment::REAL;
    const auto update = [&] { service.UpdateStatus(status, {}); };
    update();
    update();
    assert(listed(0) == Keys{"stand"} && listed(1) == Keys{"stand"});
    status.environment = Environment::SIMULATION;
    update();
    // A policy that does not accept the planner does not offer its action.
    assert((listed(0) == Keys{"stand", "teleop", "stroll"}) && (listed(1) == Keys{"stand", "stroll"}));
    {
        const auto entry = service.Catalog().at("policies")[0];
        assert(!entry.at("actions")[0].contains("planner") && entry.at("actions")[1].at("planner") == "follow");
        const auto actions = DecodePolicy(entry).actions;
        assert(actions[0].planner.empty() && actions[1].planner == "follow" && actions[1].display_name == "遥操");
    }
    const auto session = service.Open();
    uint64_t id = 0;
    const auto call = [&](uint64_t from, const std::string &op, const Json &args = Json::object()) {
        const auto reply = service.Handle(from, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
        return reply.at("code").get<std::string>();
    };
    const auto teleop = [&] { return call(session, "interaction", {{"action", "teleop"}}); };
    const auto command = [&] { return service.Command(); };
    const auto untouched = [&] {
        return command().planner.operation == Operation::NONE &&
            command().interaction.operation == ActionOperation::NONE;
    };
    assert(call(session, "hello", {{"token", config.token}}) == "ok" && call(session, "acquire") == "ok");
    for (const auto *invalid : {"ghost", ""})
        assert(call(session, "interaction", {{"action", invalid}}) == "not_ready");
    assert(call(session, "interaction", {{"action", 3}}) == "bad_request" && untouched());
    status.environment = Environment::REAL;
    update();
    assert(teleop() == "unavailable" && untouched());
    status.environment = Environment::SIMULATION;
    status.active_policy = "other";
    update();
    assert(teleop() == "not_ready" && untouched());
    status.active_policy = "track";
    status.interaction.phase = ActionPhase::PLAYING;
    update();
    assert(teleop() == "not_ready" && untouched());  // Another action plays.
    status.interaction.phase = ActionPhase::IDLE;
    status.mode = robot_base::ControlMode::ZERO;
    update();
    assert(teleop() == "not_ready" && untouched());
    status.mode = robot_base::ControlMode::RL;
    update();

    // Starting the action starts its planner; no motion file is requested.
    assert(teleop() == "accepted" && service.Snapshot().request.operation == "planner");
    assert(command().planner.operation == Operation::START && command().planner.planner == "follow");
    assert(command().planner.argument.empty() && command().interaction.operation == ActionOperation::NONE);
    status.planner.planner = "follow";
    status.planner.request_accepted = true;
    const auto acknowledge = [&](Phase phase) {
        status.planner.sequence = command().planner.sequence;
        status.planner.phase = phase;
        update();
        assert(service.Snapshot().request.phase == "completed" && untouched());
    };
    acknowledge(Phase::WARMING);
    // Cancelling the action stops the planner in every phase, also after it failed.
    for (const auto phase : {Phase::WARMING, Phase::RUNNING, Phase::FAILED}) {
        status.planner.phase = phase;
        update();
        if (phase != Phase::FAILED) assert(teleop() == "not_ready");  // It runs already.
        assert(untouched() && call(session, "cancel") == "accepted");
        assert(service.Snapshot().request.operation == "planner_stop");
        assert(command().planner.operation == Operation::STOP);
        assert(command().interaction.operation == ActionOperation::NONE);
        acknowledge(Phase::READY);
    }
    // A failed planner can be started again without clearing the failure first.
    status.planner.phase = Phase::FAILED;
    update();
    assert(teleop() == "accepted" && command().planner.operation == Operation::START);
    acknowledge(Phase::RUNNING);
    // A zero velocity does not end teleoperation, so its planner stops when the operator leaves.
    for (const auto phase : {Phase::WARMING, Phase::RUNNING}) {
        status.planner.phase = phase;
        update();
        assert(untouched() && call(session, "release") == "ok");
        assert(command().planner.operation == Operation::STOP);
        status.interaction.sequence = command().interaction.sequence;
        status.planner.sequence = command().planner.sequence;
        status.planner.phase = Phase::READY;
        update();
        service.Tick();
        assert(untouched() && call(session, "acquire") == "ok");
    }
    // Velocity limits change nothing for a planner whose reference comes from another process.
    for (const std::string type : {"brain", "latent_stream"}) {
        auto limited = load("{type: brain, enabled_in: [sim]}", "{type: " + type +
            ", enabled_in: [sim], command: {limits: {max_vx: 0.5, max_vy: 0.3, max_wz: 1.0}}}");
        std::filesystem::remove(path);
        limited.token = config.token;
        limited.status_timeout = limited.lease_ms = 5000;
        Service following(limited);
        status.planner.phase = Phase::RUNNING;
        following.UpdateStatus(status, {});
        following.UpdateStatus(status, {});
        const auto peer = following.Open();
        const auto accepted = [&](const std::string &op, const Json &args = Json::object()) {
            return following.Handle(peer, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}}).at("ok").get<bool>();
        };
        assert(accepted("hello", {{"token", config.token}}) && accepted("acquire"));
        assert(following.Command().planner.operation == Operation::NONE);
        following.Disconnect(peer);
        assert(following.Command().planner.operation == Operation::STOP);
    }
    // Planners that no action names are stopped in their own list only.
    status.planner.planner = "lab";
    status.planner.phase = Phase::RUNNING;
    update();
    assert(teleop() == "not_ready" && call(session, "cancel") == "not_ready" && untouched());
    // Without a planner, cancelling keeps addressing the motion files.
    status.planner = {};
    update();
    assert(call(session, "cancel") == "accepted");
    assert(command().interaction.operation == ActionOperation::CANCEL);
    assert(command().planner.operation == Operation::NONE);

    // Speech never hands the robot to a planner, whatever the policy's list of spoken actions says.
    config.managed_motion = true;
    config.joint_names = {"hip"};
    config.voice_actions["track"] = {"teleop"};
    Service managed(config);
    status = {};
    status.mode = robot_base::ControlMode::RL;
    status.active_policy = "track";
    status.hmi_connected = true;
    status.environment = Environment::SIMULATION;
    robot_base::RobotFeedback feedback;
    feedback.available = feedback.fresh = feedback.has_base_imu = true;
    feedback.stream_id = feedback.num_dof = 1;
    const auto sample = [&] {
        managed.UpdateStatus(status, {});
        feedback.sequence = ++feedback.packet_sequence;
        feedback.received_at_unix_s = UnixTimeSeconds();
        managed.UpdateFeedback(feedback);
        managed.Tick();
    };
    sample();
    std::this_thread::sleep_for(std::chrono::milliseconds(215));
    sample();
    const auto web = managed.Open(), voice = managed.Open();
    const auto request = [&](uint64_t from, const std::string &op, const Json &args = Json::object()) {
        return managed.Handle(from, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
    };
    const auto revision = [&] {
        return Json{{"revision", managed.StatusMessage(voice).at("automation").at("revision")}};
    };
    assert(request(web, "hello", {{"token", config.token}}).at("ok"));
    assert(request(voice, "hello", {{"token", config.voice_token}}).at("ok"));
    assert(request(voice, "voice_register", {{"policies", {"track"}}}).at("ok"));
    assert(request(web, "voice_grant", revision()).at("ok") && request(voice, "acquire", revision()).at("ok"));
    assert(request(voice, "interaction", {{"action", "teleop"}}).at("message") == "action is not enabled for voice");
    assert(managed.Command().planner.operation == Operation::NONE);
}
} // namespace

int main(int argc, char **argv) {
    TestHotspotProfile();
    TestHotspotLogin();
    TestRobotFeedback();
    TestVoiceMonitor();
    TestManagedMotion();
    TestVoicePrerequisite();
    TestTeleop();
    TestMotionRearm();
    TestAdministrator();
    TestTrajectory();
    TestEnvironment();
    TestStartupModes();
    TestPlanner();
    TestPlannerAction();
    using operator_service::Config;
    using operator_service::DecodeStatus;
    using operator_service::Encode;
    using operator_service::Json;
    using operator_service::Service;
    if (argc > 1) {
        const auto loaded = operator_service::LoadConfig(argv[1]);
        assert(loaded.action_preview_root.empty());
        assert(!Service(loaded).Catalog().at("action_previews").get<bool>());
        assert(loaded.teleop.deadzone == 0.08);
        assert(loaded.teleop.acceleration.vy == 0.7);
        assert(loaded.teleop.deceleration.wz == 2.5);
        assert(loaded.teleop.slow_limits->vx == 0.05);
        assert(loaded.teleop.fast_limits->vx == 0.1);
        const auto teleop = Service(loaded).Catalog().at("teleop");
        assert(teleop.at("slow_limits").at("vy") == 0.04);
        assert(teleop.at("fast_limits").at("wz") == 0.2);
        assert(!loaded.policies.at(0).client_smoothing);
        const auto policy = Service(loaded).Catalog().at("policies").at(0);
        assert(!policy.at("client_smoothing").get<bool>());
        assert(!operator_service::DecodePolicy(policy).client_smoothing);
        assert(operator_service::DecodePolicy(policy).display_name == policy.at("name"));
        auto labelled = policy;
        labelled["display_name"] = "走跑运控";
        assert(operator_service::DecodePolicy(labelled).display_name == "走跑运控");
        labelled.erase("display_name");
        assert(operator_service::DecodePolicy(labelled).display_name == policy.at("name"));
        auto legacy = policy;
        legacy.erase("client_smoothing");
        legacy.erase("service_smoothing");
        assert(operator_service::DecodePolicy(legacy).client_smoothing);
        auto presets = operator_service::DecodePolicy(policy);
        assert(presets.slow_limits->vx == 0.05 && presets.fast_limits->vx == 0.1);
        presets.slow_limits = operator_service::Velocity{0.7, 0.4, 1};
        presets.fast_limits = presets.slow_limits;
        const auto decoded = operator_service::DecodePolicy(Encode(presets));
        assert(decoded.slow_limits->vx == 0.7 && decoded.fast_limits->vy == 0.4);
    }
    Config config;
    config.terminal_only = false;
    config.robot = "test";
    config.token = "test-token";
    config.public_url = "http://127.0.0.1:8765";
    config.lease_ms = 80;
    config.status_timeout = 0.08;
    config.request_timeout = 0.08;
    config.policies.push_back({"test_policy", true, {-0.1, -0.2, -0.3}, {0.1, 0.2, 0.3}, {{"wave", "Wave"}}});
    config.policies.back().client_smoothing = false;
    {
        Service offline(config);
        const auto spectator = offline.Open();
        uint64_t id = 0;
        const auto request = [&](const std::string &op, const Json &args) {
            return offline.Handle(spectator, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
        };
        assert(!request("state", {{"state", "POWER_OFF"}})["ok"].get<bool>());
        assert(request("hello", {{"token", config.token}, {"name", "spectator"}})["ok"].get<bool>());
        assert(!offline.Snapshot(spectator).online && !offline.Snapshot(spectator).owns_control);
        assert(!request("state", {{"state", "RL"}})["ok"].get<bool>());
        assert(request("state", {{"state", "POWER_OFF"}})["code"] == "not_ready");
        assert(offline.Command().key == 0 && !offline.Snapshot(spectator).owns_control);
    }
    Service service(config);
    assert(!service.Catalog().at("teleop").contains("slow_limits"));
    assert(!service.Catalog().at("policies").at(0).at("client_smoothing").get<bool>());
    const auto alice = service.Open(), bob = service.Open();
    uint64_t alice_id = 0, bob_id = 0;
    const auto call = [&](uint64_t session, uint64_t *id, const std::string &op, const Json &args = Json::object()) {
        return service.Handle(session, {{"v", 1}, {"id", ++*id}, {"op", op}, {"args", args}});
    };
    assert(!call(alice, &alice_id, "acquire")["ok"].get<bool>());
    assert(!call(alice, &alice_id, "client_event", {{"event", "direction_down"}})["ok"].get<bool>());
    assert(!call(alice, &alice_id, "hello", {{"token", "wrong"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "hello", {{"token", config.token}, {"name", "alice"}})["ok"].get<bool>());
    assert(call(bob, &bob_id, "hello", {{"token", config.token}, {"name", "bob"}})["ok"].get<bool>());
    robot_base::ControlStatus status;
    status.active_policy = "test_policy";
    status.hmi_connected = true;
    const auto update = [&] { service.UpdateStatus(status, {}); };
    update();
    assert(!call(alice, &alice_id, "acquire")["ok"].get<bool>());
    update();
    status.hmi_connected = false;
    update();
    assert(!service.Snapshot().online);
    assert(!call(alice, &alice_id, "acquire")["ok"].get<bool>());
    status.hmi_connected = true;
    update();
    assert(call(alice, &alice_id, "state", {{"state", "DAMP"}})["code"] == "not_owner");
    service.Disconnect(0);  // Closing a normal HTTP request must not generate a cancel.
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::NONE);
    assert(call(alice, &alice_id, "acquire")["ok"].get<bool>());
    assert(!call(bob, &bob_id, "acquire")["ok"].get<bool>());
    assert(!call(bob, &bob_id, "client_event",
        {{"event", "teleop_preset"}, {"detail", "fast"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "client_event",
        {{"event", "teleop_preset"}, {"detail", "fast"}})["ok"].get<bool>());
    const auto preset = DecodeStatus(Encode(service.Snapshot(alice)));
    assert(preset.teleop_preset == "fast" && preset.teleop_preset_sequence == 1);
    assert(!call(alice, &alice_id, "client_event",
        {{"event", "teleop_preset"}, {"detail", "other"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "state", {{"state", "DAMP"}})["ok"].get<bool>());
    const auto pending = service.Snapshot(alice).request.sequence;
    for (const auto *target : {"POWER_OFF", "DAMP", "HOME", "ZERO", "RL", "TRAJECTORY"})
        assert(call(bob, &bob_id, "state", {{"state", target}})["code"] == "not_owner");
    for (const auto *op : {"stop", "cancel", "release", "renew", "ack", "planner_stop", "velocity", "policy"})
        assert(call(bob, &bob_id, op)["code"] == "not_owner");
    assert(service.Snapshot(alice).owns_control && service.Snapshot().request.sequence == pending);
    assert(service.Command().key == 1 && service.Snapshot().request.phase == "accepted");
    assert(call(alice, &alice_id, "state", {{"state", "POWER_OFF"}})["ok"].get<bool>());
    update();
    assert(service.Command().key == -1);
    assert(service.Snapshot(alice).request.phase == "accepted");
    service.MarkCommandSent();
    update();
    assert(service.Command().key == 0);
    assert(service.Snapshot(alice).request.phase == "completed");
    assert(call(alice, &alice_id, "state", {{"state", "DAMP"}})["ok"].get<bool>());
    assert(service.Command().key == 1);
    assert(service.Snapshot(alice).request.phase == "accepted");
    status.mode = robot_base::ControlMode::DAMP;
    update();
    assert(service.Snapshot(alice).request.phase == "completed");
    assert(service.Command().key == 0);
    assert(service.Snapshot(alice).owns_control);
    assert(!call(alice, &alice_id, "state", {{"state", "RL"}})["ok"].get<bool>());
    status.mode = robot_base::ControlMode::ZERO;
    status.zero_ready = false;
    update();
    assert(!call(alice, &alice_id, "state", {{"state", "RL"}})["ok"].get<bool>());
    status.zero_ready = true;
    update();
    assert(!call(alice, &alice_id, "state", {{"state", "TRAJECTORY"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "state", {{"state", "RL"}})["ok"].get<bool>());
    status.mode = robot_base::ControlMode::RL;
    update();
    assert(
        call(alice, &alice_id, "velocity", {{"vx", 9}, {"vy", -9}, {"wz", 0}, {"valid_for_ms", 50}})["ok"].get<bool>());
    assert(service.Command().vx > 0.09F && service.Command().vx < 0.11F);
    assert(service.Command().vy < -0.19F);
    assert(call(bob, &bob_id, "stop")["code"] == "not_owner");
    assert(call(bob, &bob_id, "state", {{"state", "POWER_OFF"}})["code"] == "not_owner");
    assert(call(bob, &bob_id, "client_event", {{"event", "page_hidden"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "client_event",
        {{"event", "direction_down"}, {"detail", "w\n"}})["ok"].get<bool>());
    assert(!call(alice, &alice_id, "client_event", {{"event", "unrecognized"}})["ok"].get<bool>());
    assert(!call(alice, &alice_id, "client_event",
        {{"event", "ui_error"}, {"detail", std::string(1025, 'x')}})["ok"].get<bool>());
    assert(service.Command().vx > 0.09F && service.Command().vy < -0.19F);
    assert(service.Snapshot(alice).owns_control);
    std::this_thread::sleep_for(std::chrono::milliseconds(55));
    update();
    service.Tick();
    assert(service.Command().vx == 0);
    assert(call(alice, &alice_id, "renew")["ok"].get<bool>());
    assert(!call(alice, &alice_id, "interaction", {{"action", "unknown"}})["ok"].get<bool>());
    assert(call(alice, &alice_id, "interaction", {{"action", "wave"}})["ok"].get<bool>());
    status.interaction.sequence = service.Command().interaction.sequence;
    status.interaction.request_accepted = true;
    status.interaction.phase = robot_base::InteractionStatus::Phase::PLAYING;
    update();
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::NONE);
    assert(service.Command().interaction.action.empty());
    const auto interaction = DecodeStatus(Encode(service.Snapshot(alice)));
    assert(interaction.interaction_accepted && interaction.interaction_sequence == status.interaction.sequence);
    assert(call(alice, &alice_id, "cancel")["ok"].get<bool>());
    service.Disconnect(alice);
    assert(service.Snapshot().request.phase == "cancelled");
    assert(service.Command().interaction.operation == robot_base::InteractionRequest::Operation::CANCEL);
    assert(service.Command().key == 0 && service.Command().vx == 0);
    assert(service.Snapshot().state == "RL");
    update();
    assert(call(bob, &bob_id, "acquire")["ok"].get<bool>());
    assert(call(bob, &bob_id, "release")["ok"].get<bool>());
    assert(!service.Snapshot(bob).owns_control);
    assert(!call(bob, &bob_id, "velocity", {{"vx", 0}, {"vy", 0}, {"wz", 0}})["ok"].get<bool>());
    assert(call(bob, &bob_id, "pairing")["data"]["qr_svg"].get<std::string>().find("<svg") == 0);
    const auto replay = service.Handle(bob, {{"v", 1}, {"id", bob_id}, {"op", "acquire"}});
    assert(!replay["ok"].get<bool>());
    update();
    assert(call(bob, &bob_id, "acquire")["ok"].get<bool>());
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
    service.Tick();
    assert(!service.Snapshot().online && service.Snapshot().owner.empty());
    assert(service.Command().key == 0 && service.Command().vx == 0);
    assert(DecodeStatus(Encode(service.Snapshot())).state == "RL");
    {
        Config cameras = config;
        cameras.preview_paths = {{"walk", "preview_walk"}, {"climb", "preview_climb"}};
        Service camera_service(cameras);
        robot_base::ControlStatus live;
        for (const auto &policy : {"walk", "climb", "stand"}) {
            const auto revision = camera_service.CatalogRevision();
            live.active_policy = policy;
            camera_service.UpdateStatus(live, {});
            assert(camera_service.CatalogRevision() == revision + 1);
            const auto catalog = camera_service.Catalog();
            const auto expected = cameras.preview_paths.count(policy) ? policy : "";
            assert(catalog.at("preview_policy") == expected);
            assert(catalog.at("preview_paths").size() == 2);
            camera_service.UpdateStatus(live, {});
            assert(camera_service.CatalogRevision() == revision + 1);
        }
    }
    {
        Config live_config = config;
        live_config.policies[0].switch_group = "compatible";
        auto peer = live_config.policies[0];
        peer.name = "peer";
        live_config.policies.push_back(peer);
        peer.name = "incompatible";
        peer.switch_group.clear();
        live_config.policies.push_back(peer);
        Service live(live_config);
        const auto session = live.Open();
        uint64_t id = 0;
        const auto request = [&](const std::string &op, const Json &args) {
            return live.Handle(session, {{"v", 1}, {"id", ++id}, {"op", op}, {"args", args}});
        };
        assert(request("hello", {{"token", config.token}, {"name", "live"}})["ok"].get<bool>());
        robot_base::ControlStatus running;
        running.mode = robot_base::ControlMode::RL;
        running.active_policy = "test_policy";
        running.hmi_connected = true;
        live.UpdateStatus(running, {});
        live.UpdateStatus(running, {});
        assert(request("acquire", Json::object())["ok"].get<bool>());
        assert(!request("policy", {{"policy", "hidden"}})["ok"].get<bool>());
        assert(!request("policy", {{"policy", "incompatible"}})["ok"].get<bool>());
        assert(request("velocity", {{"vx", 0.1}, {"vy", 0.0}, {"wz", 0.0}})["ok"].get<bool>());
        running.interaction.phase = robot_base::InteractionStatus::Phase::PLAYING;
        live.UpdateStatus(running, {});
        assert(request("policy", {{"policy", "peer"}})["ok"].get<bool>());
        assert(live.Command().vx == 0 && live.Command().switch_policy == "peer");
        assert(operator_service::DecodePolicy(live.Catalog()["policies"][0]).switch_group == "compatible");
    }
    std::puts(
        "operator service tests passed: auth, stale cache, lease, readiness, limits, disconnect, stop, replay, QR, "
        "planners");
}
