/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file driver_backend_factory.cpp
 * @brief Driver-runtime backend selection and factory
 */

#include <stdexcept>

#include "driver_backend.h"

namespace driver_runtime {

#ifdef HAS_MUJOCO_BACKEND
std::unique_ptr<DriverBackend> CreateMujocoBackend(const std::string &yaml_path, const std::string &scene);
#endif
#ifdef HAS_WHOLE_BODY_BACKEND
std::unique_ptr<DriverBackend> CreateWholeBodyBackend(const std::string &yaml_path);
#endif

BackendKind ParseBackendKind(const std::optional<std::string> &backend) {
    const std::string name = backend.value_or("mujoco");
    if (name == "mujoco") return BackendKind::MUJOCO;
    if (name == "whole_body") return BackendKind::WHOLE_BODY;
    throw std::runtime_error("unsupported driver.backend: " + name);
}

BackendKind ParseBackendKind(const robot_base::YamlFile &yaml_file) {
    return ParseBackendKind(yaml_file.Read<std::string>("driver.backend"));
}

bool BackendIsCompiled(BackendKind kind) {
    switch (kind) {
        case BackendKind::MUJOCO:
#ifdef HAS_MUJOCO_BACKEND
            return true;
#else
            return false;
#endif
        case BackendKind::WHOLE_BODY:
#ifdef HAS_WHOLE_BODY_BACKEND
            return true;
#else
            return false;
#endif
    }
    return false;
}

void ConfigureDriverThread(BackendKind kind, robot_base::ThreadLoop &thread) {
    if (kind != BackendKind::MUJOCO) return;
    // A second scene and its rendering buffers can exceed the locked-memory limit.
    thread.lock_memory = false;
#if defined(__x86_64__)
    // Physics and rendering workers inherit driver_main's mask. Keep the launcher's
    // CPU set on PCs when the shared robot config pins the hardware driver to one CPU.
    thread.cpu_id = -1;
    if (thread.cpu_affinity.size() == 1) thread.cpu_affinity.clear();
#endif
}

std::unique_ptr<DriverBackend> CreateBackend(BackendKind kind, const std::string &yaml_path,
    const std::string &scene_override) {
    if (!scene_override.empty() && kind != BackendKind::MUJOCO)
        throw std::runtime_error("--scene is only supported by the MuJoCo backend");
    switch (kind) {
        case BackendKind::MUJOCO:
#ifdef HAS_MUJOCO_BACKEND
            return CreateMujocoBackend(yaml_path, scene_override);
#else
            throw std::runtime_error("driver.backend=mujoco was not compiled");
#endif
        case BackendKind::WHOLE_BODY:
#ifdef HAS_WHOLE_BODY_BACKEND
            return CreateWholeBodyBackend(yaml_path);
#else
            throw std::runtime_error("driver.backend=whole_body was not compiled");
#endif
    }
    throw std::runtime_error("invalid driver backend kind");
}

}  // namespace driver_runtime
