/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_scene_task.h
 * @brief 按场景模型自带的任务定义判定仿真任务是否完成
 */

#ifndef MUJOCO_SCENE_TASK_H
#define MUJOCO_SCENE_TASK_H

#include <cstdint>
#include <memory>
#include <string>

namespace perception {

/**
 * @brief 场景任务的观察器
 *
 * 任务由场景 XML 的 custom 字段给出，针对场景里的一个铰链或滑动关节：
 *
 *     <custom>
 *       <text name="scene_task" data="任务说明"/>
 *       <text name="scene_task_joint" data="关节名"/>
 *       <text name="scene_task_condition" data="at_least"/>      <!-- 或 at_most -->
 *       <numeric name="scene_task_success" data="closed open fraction hold_time"/>
 *     </custom>
 *
 * 开度 = (关节位置 − closed) / (open − closed)，限制在 [0, 1]。开度连续 hold_time 秒
 * 不低于（at_least）或不高于（at_most）fraction 即判定完成，之后保持完成，直到仿真重置。
 *
 * 连续仿真另支持 custom/text sim_goal_1..32。值依次为保持秒数和条件：
 * box 物体 参考体 中心xyz 半尺寸xyz；或 max_ge/max_le 阈值 关节名...（从零位算最大行程比例）。
 * Observe() 在物理线程每步读取位姿和关节；日志由后台线程写出。场景没有任务定义时
 * 观察器不工作；定义不完整或关节不存在时记录一条错误，仿真继续运行。
 */
class MujocoSceneTask {
public:
    MujocoSceneTask();
    ~MujocoSceneTask();

    MujocoSceneTask(const MujocoSceneTask &) = delete;
    MujocoSceneTask &operator=(const MujocoSceneTask &) = delete;

    /** @param model, data 当前物理步的 mjModel / mjData，只在调用期间读取 */
    void Observe(double time, const void *model, const void *data);

    uint32_t Goals() const;   ///< 当前满足的 sim_goal_1..32，离开区域或关节回退时清除对应位
    bool Active() const;       ///< 场景带有可用的任务定义
    bool Succeeded() const;    ///< 本轮仿真中任务已判定完成
    double Fraction() const;   ///< 最近一步的开度
    double HeldSeconds() const;  ///< 条件已连续满足的时长 (s)
    const std::string &Error() const;  ///< 任务定义不可用的原因；可用或没有定义时为空

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace perception

#endif  // MUJOCO_SCENE_TASK_H
