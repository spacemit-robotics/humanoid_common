/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_visual_grasp.h
 * @brief 头部 RGB-D 双臂抓放任务的状态机，在物理线程上接管上半身和夹爪目标
 */

#ifndef MUJOCO_VISUAL_GRASP_H
#define MUJOCO_VISUAL_GRASP_H

#include <mujoco/mujoco.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "grasp_policy.h"
#include "mujoco_camera_publisher.h"
#include "robot_base.h"

namespace visual_grasp {

// Physics thread only, except for the planners, which own their threads and data.
// The left arm sorts the red cube, then the right arm sorts the blue one. The
// policy keeps the legs. The task never reads the simulated object pose for its
// targets, only camera frames, encoders and the simulated finger contacts.
class MujocoVisualGrasp {
public:
    // Copies the newest frame after the given sequence. False when there is none.
    using FrameSource = std::function<bool(std::uint64_t, perception::RgbdFrame *)>;

    /**
     * Builds the kinematics and planner threads of both arms, so call it before the
     * control loop starts. The model must outlive this object.
     * @throws std::invalid_argument when the config or the scene does not fit the task
     */
    MujocoVisualGrasp(Config config, const mjModel *model, FrameSource frames);
    ~MujocoVisualGrasp();
    MujocoVisualGrasp(const MujocoVisualGrasp &) = delete;
    MujocoVisualGrasp &operator=(const MujocoVisualGrasp &) = delete;

    // Ends the task at once, for leaving RL. The simulator keeps the last gripper targets.
    void Reset();
    // Starts the task from the beginning. False while one is running.
    bool Start(double time);
    // Ends the task early, at once while the policy still has the arms. An empty hand
    // withdraws. A held object is placed first, and the next one is left alone. After an
    // abort this withdraws an empty hand, while a held object stays held. Repeated calls
    // are harmless.
    void Cancel();
    // Call on every physics step while the RL policy is active. The output is the
    // seed with the upper body targets replaced while a task is running.
    void Update(double time, const robot_base::ControlCmd &seed, const mjData *data,
        robot_base::ControlCmd *output);

    // Running() ends when the policy has every joint again.
    bool Running() const;
    // Joints that the policy should treat as held. Empty during HAND_BACK already, so
    // that its reference returns to its own motion while the targets still fade. The
    // fading targets contain the output of the policy. As its reference they would feed
    // that output back, and the arms start to swing.
    std::uint64_t TakeoverMask() const;
    const Status &GetStatus() const;
    // Left and right gripper targets while the task holds the joints, otherwise empty.
    // The targets of the policy then apply, and without any the simulator keeps the last.
    const std::vector<double> &GetAuxiliaryTargetPos() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

// Passes the request that every command repeats to the task and reports how the task
// goes. The driver only sees the newest command, so any request can be missed. Physics
// thread only.
class GraspRequests {
public:
    explicit GraspRequests(std::string action) : action_(std::move(action)) {}

    // Forgets the last request and its answer, for leaving RL.
    void Reset();
    // Handles each sequence once. A running task ends early when it is no longer requested.
    void Handle(double time, const robot_base::InteractionRequest &request, MujocoVisualGrasp *task);
    // Call after every update of the task.
    void Report(const MujocoVisualGrasp &task);
    // Answer to the last handled request. The detail tells why the task failed.
    const robot_base::InteractionStatus &GetAnswer() const { return answer_; }
    const std::string &GetDetail() const { return detail_; }

private:
    std::string action_, detail_;
    robot_base::InteractionStatus answer_;
    bool requested_ = false;  // the controller still asks for the task
};

}  // namespace visual_grasp

#endif  // MUJOCO_VISUAL_GRASP_H
