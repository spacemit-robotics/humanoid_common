/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file mujoco_height_map.h
 * @brief Publish yaw-aligned reference terrain from a MuJoCo scene.
 */
#ifndef MUJOCO_HEIGHT_MAP_H
#define MUJOCO_HEIGHT_MAP_H
#include <functional>
#include <memory>
#include <string>
#include "robot_base.h"

namespace perception::height_map {
class SimTerrain {
public:
    explicit SimTerrain(const robot_base::YamlFile &yaml);
    ~SimTerrain();
    std::function<void()> Prepare(const void *model);
    void Draw(void *scene) const;
    void Observe(double time, const void *model, const void *data);
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace perception::height_map
#endif  // MUJOCO_HEIGHT_MAP_H
