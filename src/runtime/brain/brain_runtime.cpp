/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_runtime.cpp
 * @brief 大脑进程：加载配置的算法并运行大脑会话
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

#include "session.h"
#include "robot_base.h"
#include "runtime_logger.h"

namespace {

volatile std::sig_atomic_t g_running = 1;

void OnSignal(int) { g_running = 0; }

void PrintUsage(const char *program, std::ostream &output) {
    output << "Usage: " << program << " <config.yaml> [--replay FILE.npz [--replay-latency MS]]\n";
    output << "Options:\n";
    output << "  <config.yaml>         Robot configuration file with a registered brain source\n";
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
        const auto start = std::chrono::steady_clock::now();
        auto setup = brain_runtime::LoadSource(yaml_file, {replay, replay_latency_ms});
        std::ostringstream ready;
        ready << "vla runtime started, brain ready in " << std::fixed << std::setprecision(1)
            << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
            << " s, state " << setup.config.state_endpoint << ", " << setup.config.reference_type
            << " on " << setup.config.action_endpoint;
        brain_runtime::Session bridge(std::move(setup));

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
