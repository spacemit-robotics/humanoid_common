/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file driver_runtime.cpp
 * @brief Transport-facing runtime for selectable robot driver backends
 */

#include <csignal>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "driver_backend.h"
#include "robot_base.h"
#include "runtime_logger.h"
#include "transport_executor.h"

namespace {

volatile std::sig_atomic_t g_running = 1;

void OnSignal(int) { g_running = 0; }

void PrintUsage(const char *program, std::ostream &output) {
    output << "Usage: " << program << " <config.yaml> [--backend mujoco|whole_body]\n";
    output << "Options:\n";
    output << "  <config.yaml>  Robot configuration file\n";
    output << "  --backend     Override driver.backend for this process\n";
    output << "  --scene FILE  MuJoCo scene under the robot resources/xml directory\n";
    output << "  -h, --help     Show this help\n";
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
        std::optional<std::string> backend_override;
        std::string scene_override;
        for (int i = 2; i < argc; ++i) {
            if (std::string(argv[i]) == "--scene" && i + 1 < argc) {
                if (!scene_override.empty()) throw std::runtime_error("scene specified more than once");
                scene_override = argv[++i];
                continue;
            }
            if (std::string(argv[i]) != "--backend" || i + 1 >= argc)
                throw std::runtime_error("expected --backend mujoco|whole_body");
            if (backend_override) throw std::runtime_error("backend specified more than once");
            backend_override = argv[++i];
        }
        if (backend_override) (void)driver_runtime::ParseBackendKind(backend_override);
        const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
        logging_session = std::make_unique<runtime_logging::Session>(
            yaml_file, yaml_path, "driver");
        const auto backend_setting = backend_override ? backend_override :
            yaml_file.Read<std::string>("driver.backend");
        const auto backend_kind = driver_runtime::ParseBackendKind(backend_setting);
        if (yaml_file.Read<bool>("simulation.mujoco.start_seated").value_or(false) &&
            backend_kind != driver_runtime::BackendKind::MUJOCO)
            throw std::runtime_error("simulated initial posture cannot be used with a hardware driver");
        if (!driver_runtime::BackendIsCompiled(backend_kind)) {
            throw std::runtime_error("selected driver backend is unavailable in this build");
        }
        auto driver_thread = robot_base::ThreadLoop::FromYaml(yaml_file, "driver_main");
        // A second simulation scene and its rendering buffers can exceed the process's locked-memory limit.
        if (backend_kind == driver_runtime::BackendKind::MUJOCO) driver_thread.lock_memory = false;
        driver_thread.Apply();
        auto backend = driver_runtime::CreateBackend(backend_kind, yaml_path, scene_override);

        auto transport = transport::CreateV2(yaml_path);
        if (!transport->Init(yaml_path, transport::Role::DRIVER))
            throw std::runtime_error("failed to initialize driver transport");

        std::signal(SIGINT, OnSignal);
        std::signal(SIGTERM, OnSignal);
        runtime_logging::Log(runtime_logging::Level::kInfo, "driver runtime started");
        runtime_logging::Log(runtime_logging::Level::kInfo,
            std::string("effective driver backend: ") +
                (backend_kind == driver_runtime::BackendKind::MUJOCO ? "mujoco" : "whole_body"));

        const auto publish_state = [&](const robot_base::RobotData &state,
                const robot_base::FaultStatus &fault) {
            return transport->SendStateV2(state, fault);
        };
        const auto receive_command = [&]() -> std::optional<robot_base::ControlCmd> {
            robot_base::ControlCmd latest;
            robot_base::ControlCmd received;
            bool has_command = false;
            while (transport->RecvControl(received)) {
                latest = std::move(received);
                has_command = true;
            }
            if (!has_command) return std::nullopt;
            return latest;
        };

        const int result = backend->Run(
            publish_state, receive_command, []() { return g_running != 0; });
        runtime_logging::Log(runtime_logging::Level::kInfo, "driver runtime stopped");
        return result;
    } catch (const std::exception &error) {
        if (logging_session) {
            runtime_logging::Log(runtime_logging::Level::kError, error.what());
        } else {
            std::cerr << "[driver_runtime] " << error.what() << "\n";
        }
        return 1;
    }
}
