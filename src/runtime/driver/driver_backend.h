/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file driver_backend.h
 * @brief Private driver-runtime backend contract
 */

#ifndef DRIVER_BACKEND_H
#define DRIVER_BACKEND_H

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "robot_base.h"

namespace driver_runtime {

// EX_TEMPFAIL: initialization ended before the command loop was entered.
// Launchers may retry this startup failure, never an ordinary runtime failure.
constexpr int kHardwareInitUnavailable = 75;

enum class BackendKind {
    MUJOCO,
    WHOLE_BODY,
};

using PublishStateCallback =
    std::function<bool(const robot_base::RobotData &,
        const robot_base::FaultStatus &)>;
using ReceiveCommandCallback =
    std::function<std::optional<robot_base::ControlCmd>()>;
using ContinueCallback = std::function<bool()>;

class DriverBackend {
public:
    virtual ~DriverBackend() = default;
    virtual int Run(const PublishStateCallback &publish_state,
        const ReceiveCommandCallback &receive_command,
        const ContinueCallback &should_continue) = 0;
};

BackendKind ParseBackendKind(const robot_base::YamlFile &yaml_file);
BackendKind ParseBackendKind(const std::optional<std::string> &backend);
bool BackendIsCompiled(BackendKind kind);
void ConfigureDriverThread(BackendKind kind, robot_base::ThreadLoop &thread);
std::unique_ptr<DriverBackend> CreateBackend(BackendKind kind, const std::string &yaml_path,
    const std::string &scene_override = "");

}  // namespace driver_runtime

#endif  // DRIVER_BACKEND_H
