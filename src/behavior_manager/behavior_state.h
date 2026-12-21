/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file behavior_state.h
 * @brief 行为状态基类与接口定义
 *
 * 定义行为状态的抽象基类 State，规定所有具体状态（POWER_OFF、DAMP、HOME、ZERO、RL、SAFETY）
 * 的生命周期接口（OnEnter、Run、CheckTransition、OnExit）和数据指针注入机制。
 */

#ifndef BEHAVIOR_STATE_H
#define BEHAVIOR_STATE_H

#include <array>
#include <optional>

#include "../include/behavior_manager.h"

namespace behavior_manager {

// ==================== 状态基类 ====================

class State {
public:
    virtual ~State() = default;

    // 进入状态
    virtual void OnEnter() = 0;
    virtual std::string EntryError(const robot_base::RobotData &) const { return {}; }
    virtual std::string PrepareEntry(const robot_base::RobotData &sensor) { return EntryError(sensor); }
    // 状态执行（每控制周期调用）
    virtual void Run(float control_dt, float rl_dt) = 0;
    // 检查状态切换条件
    virtual StateName CheckTransition() = 0;
    // 退出状态
    virtual void OnExit() = 0;
    // Quiesce a replaced state; expensive destruction may happen off the control thread.
    virtual void SuspendForReplacement() { OnExit(); }
    virtual bool ReadyForPolicySwitch() const { return false; }
    virtual void RequestPolicySwitch(bool requested, bool cancel_playback = false) {
        (void)requested;
        (void)cancel_playback;
    }
    virtual void EnableInputFallback() {}
    virtual robot_base::PolicyInputStatus InputStatus() const { return {}; }
    virtual bool PolicyFinished() const { return false; }
    virtual std::optional<std::array<double, 2>> SimulationActionLimits() const { return std::nullopt; }
    virtual void OnPolicyHandoff() { OnEnter(); }
    // 当前状态是否已满足进入 RL 的前置条件（仅 ZERO 覆盖）
    virtual bool ReadyForRl() const { return false; }
    // A preparation trajectory can request its own blend into the policy.
    virtual std::optional<double> RlEntryDuration() const { return std::nullopt; }
    // 当前状态内部产生的安全故障（仅故障状态覆盖）
    virtual robot_base::FaultStatus CurrentFault() const { return {}; }
    // 当前 RL 内部交互动作状态（其余状态返回 IDLE）
    virtual robot_base::InteractionStatus CurrentInteractionStatus() const {
        return {};
    }
    // 当前 RL 内部参考动作规划器状态（其余状态返回 IDLE）
    virtual robot_base::PlannerStatus CurrentPlannerStatus() const { return {}; }

    StateName name;

protected:
    robot_base::RobotData *sensor_ = nullptr;  // 传感器数据指针（由 FSM 注入）
    robot_base::Command *command_ = nullptr;   // 命令数据指针
    ControlOutput *output_ = nullptr;          // 控制输出指针

    std::optional<double> entry_duration_;
    friend class FSM;  // FSM 负责注入数据指针
};

}  // namespace behavior_manager

#endif  // BEHAVIOR_STATE_H
