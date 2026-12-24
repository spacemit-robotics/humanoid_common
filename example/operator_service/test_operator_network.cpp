/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_operator_network.cpp
 * @brief Real WebSocket SDK round-trip against an isolated synthetic control
 * endpoint
 */
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cassert>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem> // NOLINT(build/c++17): the operator service uses C++17.
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <yaml-cpp/yaml.h>

#include "operator_client.h"
#include "service.h"
#include "transport_executor.h"

namespace {
void CheckPairingPathConflicts(operator_service::Config config, const std::filesystem::path &dir) {
    const auto base = dir / "credential";
    config.credential_file = base.string();
    config.qr_file = (dir / "access.svg").string();
    config.connection_file = (dir / "connection.json").string();
    const auto rejected = [](operator_service::Config candidate) {
        try {
            operator_service::PreparePairing(&candidate);
        } catch (const std::runtime_error &error) {
            return std::string(error.what()).find("distinct paths") != std::string::npos;
        }
        return false;
    };

    auto conflict = config;
    conflict.qr_file = (dir / "." / "credential.voice").string();
    assert(rejected(conflict));
    assert(!std::filesystem::exists(dir));
    for (const auto &path : {"credential.voice/sub/access.svg", "credential.voice/../access.svg",
            "credential.control/qr", "connection.json.lock/qr"}) {
        conflict.qr_file = (dir / path).string();
        assert(rejected(conflict));
        assert(!std::filesystem::exists(dir));
    }
    conflict = config;
    conflict.credential_file = (dir / "access.svg" / "credential").string();
    assert(rejected(conflict));
    assert(!std::filesystem::exists(dir));

    // Reject even a dangling alias that would resolve after creating dir.
    const auto alias = dir.parent_path() / "alias";
    std::filesystem::create_directory_symlink(dir, alias);
    conflict = config;
    conflict.qr_file = (alias / "." / "credential.voice").string();
    assert(rejected(conflict));
    assert(!std::filesystem::exists(dir));

    operator_service::PreparePairing(&config);
    assert(rejected(conflict));
    conflict = config;
    conflict.connection_file = (dir / "nested" / ".." / "credential.voice").string();
    assert(rejected(conflict));
    conflict = config;
    conflict.credential_file = (dir / "new" / "credential").string();
    conflict.qr_file = (alias / "new" / "credential.navigation").string();
    assert(rejected(conflict));
    assert(!std::filesystem::exists(dir / "new"));
    auto restart = config;
    operator_service::PreparePairing(&restart);
    assert(restart.voice_token == config.voice_token && restart.navigation_token == config.navigation_token);
}

void CheckPairingRoles(operator_service::Config config, const std::filesystem::path &dir) {
    const auto device = dir / "device";
    config.credential_file = (device / "credential").string();
    config.qr_file = (device / "qr" / "access.svg").string();
    config.connection_file = (dir / "run" / "connection.json").string();
    const auto previous = umask(0022);
    operator_service::PreparePairing(&config);
    umask(previous);
    for (const auto &path : {dir, device, device / "qr", dir / "run"})
        assert(std::filesystem::status(path).permissions() == std::filesystem::perms::owner_all);

    const auto voice = config.credential_file + ".voice";
    std::filesystem::remove(config.qr_file);
    for (const auto &duplicate : {config.token, config.control_token, config.navigation_token}) {
        std::ofstream(voice) << duplicate;
        auto copy = config;
        try {
            operator_service::PreparePairing(&copy);
            assert(false);
        } catch (const std::runtime_error &error) {
            const std::string message = error.what();
            assert(message.find("rotate .voice") != std::string::npos && message.find(duplicate) == std::string::npos);
        }
        assert(!std::filesystem::exists(config.qr_file));
    }
    std::filesystem::remove(voice);
    auto rotated = config;
    operator_service::PreparePairing(&rotated);
    assert(rotated.voice_token != config.voice_token && rotated.navigation_token == config.navigation_token);
    assert(rotated.token == config.token && rotated.control_token == config.control_token);
}

bool Wait(const std::function<bool()> &predicate) {
    for (int i = 0; i < 60; ++i) {
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}
boost::beast::http::response<boost::beast::http::string_body> Get(
    unsigned short port, const std::string &path, const std::string &host, const std::string &origin = "",
    boost::beast::http::verb method = boost::beast::http::verb::get) {
    namespace http = boost::beast::http;
    boost::asio::io_context io;
    boost::beast::tcp_stream stream(io);
    stream.expires_after(std::chrono::seconds(2));
    stream.connect({boost::asio::ip::make_address("127.0.0.1"), port});
    http::request<http::empty_body> request(method, path, 11);
    request.set(http::field::host, host);
    if (!origin.empty()) request.set(http::field::origin, origin);
    http::write(stream, request);
    boost::beast::flat_buffer buffer;
    http::response_parser<http::string_body> parser;
    parser.skip(method == http::verb::head);
    http::read(stream, buffer, parser);
    return parser.release();
}
} // namespace

int main(int argc, char *argv[]) {
    assert(argc >= 3);
    const bool real_terminal = argc > 3 && std::string(argv[3]) == "--terminal-only";
    bool terminal_only = real_terminal;
    bool simulation = false;
    bool trajectory = false;
    bool administrator = false;
    bool shm = false;
    for (int i = 3; i < argc; ++i) {
        simulation = simulation || std::string(argv[i]) == "--sim";
        trajectory = trajectory || std::string(argv[i]) == "--trajectory";
        administrator = administrator || std::string(argv[i]) == "--admin";
        shm = shm || std::string(argv[i]) == "--shm";
    }
    const auto active_state = trajectory ? "TRAJECTORY" : "RL";
    assert(setenv("XDG_RUNTIME_DIR", "/tmp", 1) == 0);
    char directory[] = "/tmp/operator-download-XXXXXX";
    assert(mkdtemp(directory));
    assert(setenv("XDG_STATE_HOME", directory, 1) == 0);
    const auto root = std::filesystem::path(directory) / "web";
    std::filesystem::create_directory(root);
    std::ofstream(root / "teleop.js") << "/* joystick fixture */";
    std::filesystem::create_directory(root / "downloads");
    const auto apk_path = root / "downloads/SpacemiT-Operator.apk";
    const std::string apk_data = "PK" + std::string(65536, 'x');
    std::ofstream(apk_path, std::ios::binary) << apk_data;
    const auto previews = root / "robot" / "previews";
    const std::string clip = std::string(64, 'a') + ".mp4";
    std::filesystem::create_directories(previews / "clips");
    std::ofstream(previews / "manifest.json") << "{}";
    std::ofstream(previews / "clips" / clip) << "preview";
    std::filesystem::create_symlink(apk_path, previews / "clips" / (std::string(64, 'b') + ".mp4"));
    auto yaml = YAML::LoadFile(argv[2]);
    if (shm) {
        yaml["transport"]["type"] = "shm";
        yaml["transport"]["shm"]["prefix"] = "operator_network_" + std::to_string(getpid());
    }
    if (administrator) yaml["operator_service"]["admin_password_hash"] =
        "pbkdf2-sha256:100000:00112233445566778899aabbccddeeff:"
        "ce640bcfa4ac6c9479894ecb9990fe597e6f6e4f6878e84ebbcce384bbb4f7b2";
    if (trajectory) {
        yaml.remove("rl_policy");
        auto config = yaml["behavior_manager"]["trajectory"];
        config["enabled"] = true;
        config["catalog_file"] = "actions.yaml";
        config["catalog"] = "standalone_actions";
        std::ofstream(root / "actions.yaml") << "standalone_actions:\n"
            "  action_names: [wave]\n  actions:\n    wave: {display_name: Wave}\n";
    }
    if (argc > 3 && std::string(argv[3]) == "--paired") {
        auto adapter = yaml["rl_policy"]["onnx_infer"]["policies"]["test_policy"]["policy_adapter"];
        yaml["arm_actions"]["action_names"] = YAML::Clone(adapter["action_names"]);
        yaml["arm_actions"]["actions"] = YAML::Clone(adapter["actions"]);
        adapter.remove("action_names");
        adapter.remove("actions");
        adapter["type"] = "stance_motion";
        adapter["joint_trajectory"]["catalog"] = "arm_actions";
    }
    yaml["operator_service"]["managed_motion"] = administrator || terminal_only;
    yaml["operator_service"]["web_root"] = root.string();
    yaml["robot_base"]["robot_dir"] = "robot";
    yaml["operator_service"]["action_preview_root"] = simulation ? previews.string() : "previews";
    const auto config_path = (root / "config.yaml").string();
    std::ofstream(config_path) << yaml;
    if (administrator) {
        const auto config = operator_service::LoadConfig(config_path);
        CheckPairingPathConflicts(config, std::filesystem::path(directory) / "pairing");
        CheckPairingRoles(config, std::filesystem::path(directory) / "roles");
    }
    auto control = transport::CreateV2(config_path);
    assert(control->Init(config_path, transport::Role::CONTROL));
    auto driver = transport::CreateV2(config_path);
    assert(driver->Init(config_path, transport::Role::DRIVER));
    std::atomic<bool> running{true};
    std::atomic<bool> publish_status{true};
    std::atomic<bool> publish_feedback{true};
    std::atomic<bool> restart_driver{false};
    std::thread producer([&] {
        robot_base::ControlStatus status;
        status.active_policy = trajectory ? "" : "test_policy";
        status.zero_ready = true;
        status.rl_frequency_hz = trajectory ? 0 : 50;
        status.hmi_connected = true;
        auto state = robot_base::RobotData::Create(2);
        state.has_joint_feedback = true;
        state.has_joint_effort = state.has_acceleration = state.has_base_imu = true;
        state.joint_pos[1] = -0.25;
        state.joint_vel[1] = 0.1;
        state.joint_torque[1] = 0.2;
        state.acceleration[2] = 9.81;
        while (running) {
            if (restart_driver.exchange(false)) {
                driver.reset();
                driver = transport::CreateV2(config_path);
                assert(driver->Init(config_path, transport::Role::DRIVER));
                state.time = 0;
            }
            robot_base::Command command;
            uint64_t acknowledge = 0;
            while (control->RecvCommandV2(command, acknowledge)) {
                if (command.key == -1) status.mode = robot_base::ControlMode::POWER_OFF;
                if (command.key == 1) status.mode = robot_base::ControlMode::DAMP;
                if (command.key == 4) status.mode = robot_base::ControlMode::HOME;
                if (command.key == 2) status.mode = robot_base::ControlMode::ZERO;
                if (command.key == 3) status.mode = trajectory
                    ? robot_base::ControlMode::TRAJECTORY : robot_base::ControlMode::RL;
                status.vx = command.vx;
                status.vy = command.vy;
                status.wz = command.wz;
                if (command.interaction.operation != robot_base::InteractionRequest::Operation::NONE) {
                    status.interaction.sequence = command.interaction.sequence;
                    status.interaction.request_accepted = true;
                    status.interaction.phase =
                        command.interaction.operation == robot_base::InteractionRequest::Operation::START
                        ? robot_base::InteractionStatus::Phase::PLAYING
                        : robot_base::InteractionStatus::Phase::IDLE;
                    status.interaction.action = command.interaction.action;
                }
            }
            if (publish_feedback) {
                state.time += 0.02;
                assert(driver->SendStateV2(state, {}));
            }
            if (publish_status) control->SendStatusV2(status, {});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });
    const pid_t child = fork();
    assert(child >= 0);
    if (child == 0) {
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        if (real_terminal)
            execl(argv[1], argv[1], config_path.c_str(), "--real", "--terminal-only", nullptr);
        else
            execl(argv[1], argv[1], config_path.c_str(), simulation ? "--sim" : "--real", nullptr);
        _exit(127);
    }
    const auto file = operator_service::LoadConfig(config_path).connection_file;
    const bool exists = Wait([&] { return access(file.c_str(), R_OK) == 0; });
    if (!exists) {
        running = false;
        producer.join();
        kill(child, SIGTERM);
        waitpid(child, nullptr, 0);
        return 1;
    }
    {
        operator_service::Client alice, bob;
        auto connection = operator_service::Client::ReadConnectionFile(file);
        std::string error;
        assert(Wait([&] {
            try {
                connection = operator_service::Client::ReadConnectionFile(file);
                return alice.Connect(connection, &error);
            } catch (const std::exception &) {
                return false;
            }
        }));
        connection.name = "observer";
        assert(bob.Connect(connection, &error));
        assert(Wait([&] { return alice.LatestStatus().online; }));
        assert(alice.LatestStatus().trajectory_enabled == trajectory);
        if (trajectory) {
            assert(alice.Policies().empty() && alice.LatestStatus().policy.empty());
            assert(alice.Actions().size() == 1 && alice.Actions()[0].display_name == "Wave");
        } else {
            assert(alice.Policies().size() == 1 && alice.Policies()[0].actions.size() == 1);
            assert(alice.Actions().empty());
        }
        assert(alice.AcquireControl().ok);
        assert(!bob.AcquireControl().ok);
        assert(bob.RequestState("DAMP").code == "not_owner");
        assert(bob.RequestState("POWER_OFF").code == "not_owner");
        assert(bob.ReleaseControl().code == "not_owner");
        assert(!alice.LatestRobotFeedback().available && !bob.LatestRobotFeedback().available);
        assert(bob.SubscribeRobotFeedback().ok);
        assert(Wait([&] { return bob.LatestRobotFeedback().fresh; }));
        const auto feedback = bob.LatestRobotFeedback();
        assert(feedback.available && feedback.sequence > 0 && feedback.source_time_s > 0);
        assert(feedback.received_at_unix_s > 1700000000);
        assert(feedback.joint_names == std::vector<std::string>({"joint_a", "joint_b"}));
        assert(feedback.joint_positions[1] == -0.25 && feedback.joint_velocities[1] == 0.1);
        assert(feedback.joint_efforts[1] == 0.2 && feedback.acceleration[2] == 9.81);
        assert(!alice.LatestRobotFeedback().available);
        assert(Wait([&] { return alice.LatestStatus().owns_control; }));
        assert(!bob.LatestStatus().owns_control);
        assert(!bob.SetTeleopPreset("fast").ok);
        assert(!alice.SetTeleopPreset("invalid").ok);
        assert(alice.SetTeleopPreset("fast").ok);
        assert(Wait([&] { return alice.LatestStatus().teleop_preset == "fast"; }));
        assert(alice.SetTeleopPreset("slow").ok);
        for (const auto *target : {"DAMP", "HOME", "ZERO", active_state}) {
            assert(alice.RenewControl().ok);
            assert(alice.RequestState(target).ok);
            assert(Wait([&] { return alice.LatestStatus().state == target; }));
        }
        if (trajectory) {
            assert(!alice.SetVelocity({1, 0, 0}, 300).ok);
        } else {
            assert(alice.SetVelocity({1, 0, 0}, 300).ok);
            assert(Wait([&] { return alice.LatestStatus().velocity.vx > 0.09; }));
            assert(Wait([&] { return alice.LatestStatus().velocity.vx == 0; }));
            assert(alice.SetTeleopPreset("fast").ok);
            assert(alice.PostTeleopInput({1, 0, 0}).code == "queued");
            assert(Wait([&] { return alice.LatestStatus().velocity.vx > 0.09; }));
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < 50; ++i) assert(alice.PostTeleopInput({i == 49 ? 0.0 : 1.0, 0, 0}).ok);
            assert(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(200));
            assert(Wait([&] { return alice.LatestStatus().velocity.vx == 0; }));
            assert(Wait([&] { return alice.LatestVelocityReply().code == "ok"; }));
        }
        auto pairing = operator_service::LoadConfig(config_path);
        assert(pairing.action_preview_root == previews.string());
        const auto host = "127.0.0.1:" + std::to_string(pairing.port);
        const std::string apk_url = "/downloads/SpacemiT-Operator.apk";
        const std::string manifest_url = "/action-previews/manifest.json";
        const std::string clips_url = "/action-previews/clips/";
        assert(Get(pairing.port, "/api/v1/hotspot", host).result_int() == 404);
        if (terminal_only) {
            assert(alice.PairingUrl().empty());
            assert(!YAML::LoadFile(file)["voice_token"].as<std::string>().empty());
            assert(!std::filesystem::exists(pairing.credential_file + ".voice"));
            for (const auto *path : {"/", "/app.js", "/teleop.js", "/api/v1/local-session", "/pairing.svg"})
                assert(Get(pairing.port, path, host).result_int() == 404);
            assert(Get(pairing.port, apk_url, host).result_int() == 404);
            assert(Get(pairing.port, manifest_url, host).result_int() == 404);
            assert(Get(pairing.port, clips_url + clip, host).result_int() == 404);
        } else {
            namespace http = boost::beast::http;
            const auto script = Get(pairing.port, "/teleop.js", host);
            assert(script.result_int() == 200 && script.body() == "/* joystick fixture */");
            assert(script[http::field::content_type] == "text/javascript");
            const auto manifest = Get(pairing.port, manifest_url, host);
            assert(manifest.result_int() == 200 && manifest.body() == "{}");
            assert(manifest[http::field::content_type] == "application/json");
            assert(manifest[http::field::cache_control] == "no-store");
            const auto movie = Get(pairing.port, clips_url + clip, host);
            assert(movie.result_int() == 200 && movie.body() == "preview");
            assert(movie[http::field::content_type] == "video/mp4");
            assert(Get(pairing.port, clips_url + clip, host, "", http::verb::head).body().empty());
            assert(Get(pairing.port, clips_url + clip, host, "", http::verb::post).result_int() == 404);
            for (const auto &bad : {std::string(64, 'b') + ".mp4", std::string(64, 'c') + ".mp4",
                    clip + "?a=1", "../" + clip, clip.substr(1), std::string("../manifest.json")})
                assert(Get(pairing.port, clips_url + bad, host).result_int() == 404);
            std::ofstream(previews / "manifest.json") << "{\"version\":1}";
            assert(Get(pairing.port, manifest_url, host).body() == "{\"version\":1}");
            const auto header = Get(pairing.port, apk_url, host, "", http::verb::head);
            assert(header.result_int() == 200 && header.body().empty());
            assert(header[http::field::content_length] == std::to_string(apk_data.size()));
            const auto download = Get(pairing.port, apk_url, host);
            assert(download.result_int() == 200 && download.body() == apk_data);
            assert(download[http::field::content_type] == "application/vnd.android.package-archive");
            assert(Get(pairing.port, apk_url, host, "", http::verb::post).result_int() == 404);
            assert(Get(pairing.port, "/downloads/../config.yaml", host).result_int() == 404);
            std::filesystem::remove(apk_path);
            assert(Get(pairing.port, apk_url, host).result_int() == 404);
            assert(Get(pairing.port, apk_url, host, "", http::verb::head).result_int() == 404);
            operator_service::PreparePairing(&pairing);
            assert(operator_service::Service(pairing).Catalog().at("action_previews").get<bool>());
            assert(alice.PairingUrl().find("/#token=" + pairing.token) != std::string::npos);
            const auto bootstrap = Get(pairing.port, "/api/v1/local-session", host);
            assert(bootstrap.result_int() == 200 && bootstrap.body().find(pairing.token) != std::string::npos);
            if (administrator) {
                const auto voice = YAML::LoadFile(file)["voice_token"].as<std::string>();
                assert(!voice.empty() && voice == pairing.voice_token && voice != pairing.navigation_token);
                assert(voice != pairing.token && voice != connection.token);
                assert(bootstrap.body().find(voice) == std::string::npos);
                assert(alice.PairingUrl().find(voice) == std::string::npos);
                assert(pairing.token != connection.token && pairing.control_token == connection.token);
                assert(bootstrap.body().find(connection.token) == std::string::npos);
                operator_service::Client public_client;
                auto public_connection = connection;
                public_connection.token = pairing.token;
                assert(public_client.Connect(public_connection, &error));
                assert(public_client.AcquireControl().code == "admin_required");
                assert(public_client.SubscribeRobotFeedback().ok);
                assert(Wait([&] { return public_client.LatestRobotFeedback().fresh; }));
                assert(public_client.RequestState("POWER_OFF").code == "admin_required");
                assert(public_client.RequestState("DAMP").code == "admin_required");
            }
            for (const auto *path : {"/api/v1/local-session", "/pairing.svg"}) {
                assert(Get(pairing.port, path, host).result_int() == 200);
                assert(Get(pairing.port, path, "untrusted.example:" + std::to_string(pairing.port)).result_int() == 403);
                assert(Get(pairing.port, path, host, "http://untrusted.example").result_int() == 403);
            }
            const auto saved_token = pairing.token;
            const auto saved_qr = operator_service::PairingSvg(operator_service::PairingUrl(pairing));
            operator_service::PreparePairing(&pairing);
            assert(pairing.token == saved_token);
            if (administrator) {
                auto fresh = operator_service::LoadConfig(config_path);
                operator_service::PreparePairing(&fresh);
                assert(fresh.voice_token == pairing.voice_token);
                const auto path = fresh.credential_file + ".voice";
                assert(std::filesystem::status(path).permissions() ==
                    (std::filesystem::perms::owner_read | std::filesystem::perms::owner_write));
                std::filesystem::remove(path);
                operator_service::PreparePairing(&fresh);
                assert(fresh.voice_token != pairing.voice_token && fresh.navigation_token == pairing.navigation_token);
                assert(fresh.token == pairing.token && fresh.control_token == pairing.control_token);
            }
            assert((administrator ? pairing.control_token : pairing.token) == connection.token);
            assert(operator_service::PairingSvg(operator_service::PairingUrl(pairing)) == saved_qr);
        }
        alice.Disconnect();
        assert(Wait([&] { return bob.LatestStatus().owner.empty(); }));
        assert(bob.LatestStatus().state == active_state && bob.LatestStatus().velocity.vx == 0);
        assert(bob.AcquireControl().ok);
        assert(bob.StartInteraction("wave").ok);
        const bool playing = Wait([&] { return bob.LatestStatus().interaction_phase == "PLAYING"; });
        if (!playing) {
            const auto s = bob.LatestStatus();
            std::fprintf(stderr, "action status: state=%s owner=%s phase=%s request=%s %s\n", s.state.c_str(),
                s.owner.c_str(), s.interaction_phase.c_str(), s.request.phase.c_str(), s.request.message.c_str());
            std::fprintf(stderr, "client error: %s\n", bob.LastError().c_str());
        }
        assert(playing);
        assert(bob.CancelInteraction().ok);
        assert(Wait([&] { return bob.LatestStatus().interaction_phase == "IDLE"; }));
        assert(bob.LatestStatus().owns_control);
        assert(bob.ReleaseControl().ok);
        assert(Wait([&] { return !bob.LatestStatus().owns_control; }));
        if (shm || (argc == 4 && std::string(argv[3]) == "--real")) {
            const auto previous = bob.LatestRobotFeedback().stream_id;
            assert(previous != 0);
            publish_feedback = false;
            assert(Wait([&] { return !bob.LatestRobotFeedback().fresh; }));
            assert(bob.LatestStatus().online && bob.LatestRobotFeedback().available);
            restart_driver = true;
            publish_feedback = true;
            assert(Wait([&] {
                const auto feedback = bob.LatestRobotFeedback();
                return feedback.fresh && feedback.stream_id != previous;
            }));
        }
        publish_status = false;
        assert(Wait([&] { return !bob.LatestRobotFeedback().fresh; }));
        assert(bob.LatestRobotFeedback().available);
        assert(Wait([&] { return !bob.LatestStatus().online; }));
        publish_status = true;
        assert(Wait([&] { return bob.LatestRobotFeedback().fresh; }));
        assert(bob.SubscribeRobotFeedback(false).ok && !bob.LatestRobotFeedback().fresh);
        assert(!bob.LatestRobotFeedback().available);
        bob.Disconnect();
        assert(!bob.LatestRobotFeedback().fresh);
        assert(bob.Connect(connection, &error));
        assert(Wait([&] { return bob.LatestStatus().online; }));
        assert(!bob.LatestRobotFeedback().available);
        assert(bob.SubscribeRobotFeedback().ok);
        assert(Wait([&] { return bob.LatestRobotFeedback().fresh; }));
        bob.Disconnect();
        connection.token = "wrong";
        assert(!alice.Connect(connection, &error));
        std::puts("operator network tests passed: native client, FSM request, "
            "limits, expiry, disconnect, action, authentication, access mode");
    }
    running = false;
    producer.join();
    kill(child, SIGTERM);
    waitpid(child, nullptr, 0);
    std::filesystem::remove_all(directory);
    return 0;
}
