/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file vla_runtime.cpp
 * @brief 大脑进程：订阅相机流和机器人状态，运行动作模型，向 control 的规划器发布动作段
 */

#include <chrono>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "action_models.h"
#include "robot_base.h"
#include "runtime_logger.h"
#include "vla_bridge.h"

namespace {

volatile std::sig_atomic_t g_running = 1;

void OnSignal(int) { g_running = 0; }

void PrintUsage(const char *program, std::ostream &output) {
    output << "Usage: " << program << " <config.yaml> [--replay FILE.npz [--replay-latency MS]]\n";
    output << "Options:\n";
    output << "  <config.yaml>         Robot configuration file with a vla_runtime node\n";
    output << "  --replay FILE.npz     Publish recorded action chunks instead of running the model\n";
    output << "  --replay-latency MS   Time each replayed chunk takes, default 0\n";
    output << "  -h, --help            Show this help\n";
}

}  // namespace

int main(int argc, char *argv[]) {
    if (argc < 2 || std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
        PrintUsage(argv[0], argc < 2 ? std::cerr : std::cout);
        return argc < 2 ? 1 : 0;
    }

    const std::string yaml_path = argv[1];
    std::unique_ptr<runtime_logging::Session> logging_session;
    try {
        std::string replay;
        double replay_latency_ms = 0.0;
        bool latency_given = false;
        for (int i = 2; i < argc; ++i) {
            const std::string option = argv[i];
            if (option == "--replay" && i + 1 < argc && replay.empty()) {
                replay = argv[++i];
            } else if (option == "--replay-latency" && i + 1 < argc && !latency_given) {
                std::size_t parsed = 0;
                const std::string value = argv[++i];
                replay_latency_ms = std::stod(value, &parsed);
                if (parsed != value.size()) throw std::runtime_error("invalid --replay-latency: " + value);
                latency_given = true;
            } else {
                throw std::runtime_error("unexpected option: " + option);
            }
        }
        if (latency_given && replay.empty()) throw std::runtime_error("--replay-latency needs --replay");

        const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
        logging_session = std::make_unique<runtime_logging::Session>(yaml_file, yaml_path, "vla");
        robot_base::ThreadLoop::FromYaml(yaml_file, "vla_main").Apply();
        vla_runtime::BridgeConfig config = vla_runtime::BridgeConfig::FromYaml(yaml_file);

        const auto load_started = std::chrono::steady_clock::now();
        std::unique_ptr<vla_runtime::ActionModel> model = replay.empty()
            ? vla_runtime::LoadInferenceModel(yaml_file)
            : vla_runtime::LoadReplayModel(replay, replay_latency_ms);
        // Initialize lazy kernels before opening any action channel. Never consume a replay chunk.
        const auto loaded = std::chrono::steady_clock::now();
        const bool warmed = replay.empty() && vla_runtime::WarmupInferenceModel(yaml_file, config, *model);
        std::ostringstream ready;
        ready << "vla runtime started: " << (replay.empty() ? "model loaded in " : "replay loaded in ")
            << std::fixed << std::setprecision(1)
            << std::chrono::duration<double>(loaded - load_started).count() << " s";
        if (warmed) {
            ready << "; warmup " << std::chrono::duration<double>(std::chrono::steady_clock::now() - loaded).count()
                << " s";
        }
        ready << "; camera " << config.camera_endpoint << ", robot state " << config.state_endpoint
            << ", action chunks on " << config.action_endpoint;
        vla_runtime::Bridge bridge(std::move(config), std::move(model));

        std::signal(SIGINT, OnSignal);
        std::signal(SIGTERM, OnSignal);
        runtime_logging::Log(runtime_logging::Level::kInfo, ready.str());
        const int result = bridge.Run([]() { return g_running != 0; });
        runtime_logging::Log(runtime_logging::Level::kInfo, "vla runtime stopped");
        return result;
    } catch (const std::exception &error) {
        if (logging_session) {
            runtime_logging::Log(runtime_logging::Level::kError, error.what());
        } else {
            std::cerr << "[vla_runtime] " << error.what() << "\n";
        }
        return 1;
    }
}
