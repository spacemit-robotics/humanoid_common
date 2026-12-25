/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_camera_publisher.h
 * @brief 把 MuJoCo 场景中的具名相机渲染成 RGB 相机流
 */

#ifndef MUJOCO_CAMERA_PUBLISHER_H
#define MUJOCO_CAMERA_PUBLISHER_H

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "robot_base.h"

namespace perception {

/** @brief simulation.mujoco.cameras 的一项 */
struct SimCameraConfig {
    std::string name;      ///< 相机流名，写入每一帧
    std::string camera;    ///< 场景模型中的相机名
    std::string endpoint;  ///< 发布地址，如 tcp://*:5565
    int width = 320;
    int height = 240;
    double fps = 20.0;     ///< 发布帧率上限 (Hz)，按仿真时间计
    std::vector<int> geom_groups;  ///< 可见的 geom 分组；为空时用 MuJoCo 默认分组
    bool shadows = true;   ///< 渲染阴影
};

/** @brief 读取 simulation.mujoco.cameras；未配置时返回空列表，取值不合法时抛出异常。 */
std::vector<SimCameraConfig> LoadSimCameras(const robot_base::YamlFile &yaml_file);

/**
 * @brief 仿真相机流发布端
 *
 * Observe() 在物理线程每步调用，只在到达帧间隔且有订阅端时复制一份位姿，不等待渲染。
 * 渲染和发送在自己的线程完成，使用独立的离屏 GL 上下文。帧的时间戳是所复制位姿的
 * 仿真时间，时钟域为 "sim"。场景中没有该相机或离屏渲染不可用时记录一条错误，
 * 相机流停止发布，仿真继续运行。
 */
class MujocoCameraPublisher {
public:
    explicit MujocoCameraPublisher(SimCameraConfig config);
    ~MujocoCameraPublisher();

    MujocoCameraPublisher(const MujocoCameraPublisher &) = delete;
    MujocoCameraPublisher &operator=(const MujocoCameraPublisher &) = delete;

    /** @param model, data 当前物理步的 mjModel / mjData，只在调用期间读取 */
    void Prepare(const void *model);
    void Observe(double time, const void *model, const void *data,
            const std::vector<std::pair<int, float>> *visibility = nullptr);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace perception

#endif  // MUJOCO_CAMERA_PUBLISHER_H
