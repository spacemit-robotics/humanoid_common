/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file mujoco_depth_publisher.h
 * @brief On-demand MuJoCo depth and preview publisher.
 */

#ifndef MUJOCO_DEPTH_PUBLISHER_H
#define MUJOCO_DEPTH_PUBLISHER_H

#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "sim_depth.h"
namespace perception {
class MujocoDepthPublisher {
    public:
    explicit MujocoDepthPublisher(std::string endpoint, const SimDepthConfig &config = {});
    ~MujocoDepthPublisher();
    void Prepare(const void *model);
    void Observe(double time, const void *data,
            const std::vector<std::pair<int, float>> *visibility = nullptr);

    private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace perception

#endif // MUJOCO_DEPTH_PUBLISHER_H
