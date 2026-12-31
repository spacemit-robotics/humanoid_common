/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file behavior_manager.h
 * @brief 行为管理器 - FSM 状态机控制
 *
 * 提供基于有限状态机的机器人行为管理，支持上电、回零、RL 控制等状态。
 * 完全由 YAML 配置驱动，与具体机器人型号解耦。
 */
#ifndef BEHAVIOR_MANAGER_H
#define BEHAVIOR_MANAGER_H

#include <memory>
#include <string>
#include <array>
#include <vector>

#include "robot_base.h"
namespace behavior_manager {

/**
 * @brief 状态枚举
 */
enum class StateName {
    POWER_OFF,  ///< 完全失力：关节零力矩（ESC 随时可触发）
    DAMP,       ///< 阻尼保持：kp=0, kd=配置值，软性支撑防硬倒
    ZERO,       ///< 回零位：平滑到 RL 训练初始位置
    RL,         ///< RL 控制：异步推理输出动作
    SAFETY,     ///< 安全保护：IMU 倾角/关节限位触发
    HOME,       ///< 机型复位：平滑到 robot_base.default_joint_pos
    TRAJECTORY  ///< 固定底座关节轨迹播放，不运行 RL
};

/**
 * @brief 状态名转字符串
 * @param s 状态枚举
 * @return 状态名称字符串
 */
const char *StateNameStr(StateName s);

/**
 * @brief 控制输出
 */
struct ControlOutput {
    robot_base::ActuationMode actuation_mode = robot_base::ActuationMode::HYBRID;
    std::vector<double> target_pos;  ///< 目标关节位置 (rad)
    std::vector<double> target_vel;  ///< 目标关节速度 (rad/s)
    std::vector<double> target_torque;  ///< HYBRID: 前馈力矩；TORQUE: 直接目标力矩 (Nm)
    std::vector<double> kp, kd;      ///< PD 参数
    /// 附属关节目标位置 (rad)；为空表示当前状态不给附属关节下发目标
    std::vector<double> aux_target_pos;
    bool enable = false;             ///< 使能标志
    robot_base::InteractionRequest task;  ///< 交给 driver 执行的动作请求，每个周期重复给出
};

// ==================== 对外接口 ====================

/**
 * @brief 行为管理器 — 公开接口
 *
 * 封装 FSM + ThreadLoop + 状态注册，提供简洁的对外 API。
 * application 层仅需与此类交互。
 */
class BehaviorManagerClass {
public:
    /**
     * @brief 构造函数
     * @param config_path 机器人配置文件路径（YAML）
     */
    explicit BehaviorManagerClass(const std::string &config_path);
    ~BehaviorManagerClass();

    // 禁止拷贝
    BehaviorManagerClass(const BehaviorManagerClass &) = delete;
    BehaviorManagerClass &operator=(const BehaviorManagerClass &) = delete;

    /**
     * @brief 初始化（加载配置、注册状态、初始化 FSM）
     */
    void Init();

    /**
     * @brief 执行一步控制
     * @param control_dt 控制周期 (s)，对应主循环频率
     * @param rl_dt RL 推理周期 (s)，对应训练时的推理频率
     */
    void Step(float control_dt, float rl_dt);

    /**
     * @brief 设置传感器数据
     */
    void SetSensorData(const robot_base::RobotData &data);

    /**
     * @brief 设置与当前传感器帧关联的 driver/backend 故障
     */
    void SetSensorFault(const robot_base::FaultStatus &fault);

    /**
     * @brief 设置命令
     */
    void SetCommand(const robot_base::Command &cmd);

    /**
     * @brief 设置运行时命令，HMI 断连时的中性命令不代表操作员松开了按键
     * @param cmd 控制命令，断连时由调用方清除过期请求
     * @param hmi_connected 命令是否来自在线的 HMI
     */
    void SetCommand(const robot_base::Command &cmd, bool hmi_connected);

    /**
     * @brief 在合并同批 HMI 消息前记录坐姿请求结束，防止后到的旧包覆盖松键通知
     */
    void ObserveSeatRelease(uint32_t sequence);

    /**
     * @brief 在 POWER_OFF 下确认已经恢复的锁存故障
     */
    void AcknowledgeFault(uint64_t sequence);

    /**
     * @brief 获取控制输出
     */
    const ControlOutput &GetOutput() const;

    /**
     * @brief 获取当前状态名
     */
    StateName CurrentState() const;

    /**
     * @brief ZERO 回零是否完成、当前是否可请求进入 RL
     */
    bool IsZeroReady() const;
    bool SeatedStartup() const;
    bool SeatReady() const;

    /**
     * @brief 获取当前生效策略名
     */
    std::string CurrentPolicyName() const;
    std::array<float, 3> CurrentVelocity() const;

    /** @brief 当前用户选择的策略入口；执行目录内动作时保持入口名称。 */
    std::string CurrentPolicySelectionName() const;

    /** @brief 获取最近一次策略切换请求的处理结果，供 HMI 确认或显示失败。 */
    robot_base::PolicySwitchStatus CurrentPolicySwitchStatus() const;

    /**
     * @brief 获取 RL 实时推理频率（Hz）
     */
    double GetRlFreq() const;

    /**
     * @brief 获取当前活动或锁存故障
     */
    robot_base::FaultStatus CurrentFault() const;

    /**
     * @brief 获取当前 RL 内部交互动作状态
     */
    robot_base::InteractionStatus CurrentInteractionStatus() const;

    /**
     * @brief 获取 RL 状态内参考动作规划器的状态
     *
     * 当前状态或策略无法处理的规划器请求在这里以 request_accepted=false 回报。
     */
    robot_base::PlannerStatus CurrentPlannerStatus() const;

    /**
     * @brief 是否正在运行
     */
    bool IsRunning() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace behavior_manager

#endif  // BEHAVIOR_MANAGER_H
