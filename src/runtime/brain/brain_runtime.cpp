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

#include "brain_service/session.h"
#include "robot_base.h"
#include "runtime_logger.h"

namespace {

volatile std::sig_atomic_t g_running = 1;

void OnSignal(int) { g_running = 0; }

void PrintUsage(const char *program, std::ostream &output) {
    output << "Usage: " << program << " <config.yaml> [source options]\n";
    output << brain_runtime::SourceUsage();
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
        const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
        const auto name = brain_runtime::SourceName(yaml_file);
        logging_session = std::make_unique<runtime_logging::Session>(yaml_file, yaml_path, name);
        robot_base::ThreadLoop::FromYaml(yaml_file, name + "_main").Apply();
        const auto start = std::chrono::steady_clock::now();
        auto setup = brain_runtime::LoadSource(yaml_file, brain_runtime::Options(argv + 2, argv + argc));
        std::ostringstream ready;
        ready << name << " runtime started, brain ready in " << std::fixed << std::setprecision(1)
            << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
            << " s, state " << setup.config.state_endpoint << ", " << setup.config.reference_type
            << " on " << setup.config.action_endpoint;
        brain_runtime::Session bridge(std::move(setup));

        std::signal(SIGINT, OnSignal);
        std::signal(SIGTERM, OnSignal);
        runtime_logging::Log(runtime_logging::Level::kInfo, ready.str());
        const int result = bridge.Run([]() { return g_running != 0; });
        runtime_logging::Log(runtime_logging::Level::kInfo, name + " runtime stopped");
        return result;
    } catch (const std::exception &error) {
        if (logging_session) {
            runtime_logging::Log(runtime_logging::Level::kError, error.what());
        } else {
            std::cerr << "[brain_runtime] " << error.what() << "\n";
        }
        return 1;
    }
}
