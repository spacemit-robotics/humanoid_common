/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file state_factory.h
 * @brief 状态工厂函数声明
 *
 * 各状态的创建函数，供 BehaviorManager 注册使用。
 */

#ifndef STATE_FACTORY_H
#define STATE_FACTORY_H

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "behavior_state.h"  // 内部实现，位于 src/
#include "joint_trajectory.h"
#include "policy_adapter/policy_adapter.h"
#include "robot_base.h"      // robot_base::ThreadLoop
#include "rl_service.h"      // rl_policy::PolicyExecutorConfig
namespace behavior_manager {

using RLRuntimeClock = std::chrono::steady_clock;

struct SeatPosture {
    std::array<size_t, 2> hips, knees;
    double recovery_hip_margin = 0;
    double damp_max_rear_pitch = 0;
    std::array<double, 2> recovery_tilt_limits{0.35, 0.65};
    static bool UprightForSeat(const robot_base::RobotData &s);
    bool Seated(const robot_base::RobotData &s) const;
    bool CanRecover(const robot_base::RobotData &s) const;
    bool Standing(const robot_base::RobotData &s) const;
    static bool Still(const robot_base::RobotData &s);

private:
    bool LegsBent(const robot_base::RobotData &s, double hip_margin) const;
};

SeatPosture LoadSeatPosture(const YAML::Node &config, const std::vector<std::string> &joint_names);
std::unique_ptr<State> CreateSeatState(const YAML::Node &profile, const SeatPosture &posture, bool rise,
    const std::vector<double> &lower, const std::vector<double> &upper);

struct ZeroTransitionConfig {
    StateName next_state = StateName::RL;
    double move_duration = 3.0;
    double position_tolerance = 0.15;
    double velocity_tolerance = 0.10;
    double settle_duration = 0.20;
    std::vector<std::string> joint_names;
};

enum class RLRuntimeEventType {
    RELEASE,
    INFERENCE_START,
    INFERENCE_FINISH,
    ACTION_PUBLISHED,
    ACTION_APPLIED,
    INFERENCE_DISCARDED,
};

struct RLRuntimeEvent {
    RLRuntimeEventType type;
    std::uint64_t release_sequence;
    RLRuntimeClock::time_point timestamp;
};

/**
 * @brief StateRL 可选的低开销运行观测接口。
 *
 * 生产路径默认不注入 observer。benchmark 注入时，事件在 StateRL 的真实控制线程
 * 和推理线程边界产生；实现不得阻塞、分配内存或抛出异常。
 */
class RLRuntimeObserver {
public:
    virtual ~RLRuntimeObserver() = default;

    virtual void OnRuntimeInitialized(
        const rl_policy::InferenceRuntimeInfo &runtime) = 0;
    virtual void OnRuntimeEvent(const RLRuntimeEvent &event) noexcept = 0;
};

// StateRL 的配置结构（需要在工厂函数中传入）
struct RLConfig {
    // 完整透传底层执行器配置，避免新增 RL YAML 字段时在 common 层漏传。
    rl_policy::PolicyExecutorConfig policy;
    std::string policy_name;
    std::array<double, 3> command_init = {0.0, 0.0, 0.0};
    double rl_dt = 0.02;                      // 策略推理周期（秒）
    int infer_decimation = 4;                  // 推理降频
    robot_base::ThreadLoop infer_thread_cfg;  // 推理线程配置（robot_base.threads.rl_infer）
    double max_roll = 0.7;                    // 最大翻滚角 (rad)
    double max_pitch = 0.7;                   // 最大俯仰角 (rad)
    double first_action_timeout_s = 0.0;      // 首帧 action 最长等待时间，0 表示不启用
    double max_action_age_s = 0.0;            // 已发布 action 最大可用年龄，0 表示不启用
    double inference_deadline_s = 0.0;        // 单次推理 deadline，0 表示不启用
    bool discard_late_inference = false;     // 丢弃过期结果，等待下一份最新观测

    // ---- 策略输入协议适配（可选；type 为空表示普通 RL 策略）----
    policy_adapter::Config policy_adapter;
    std::vector<double> zero_target_pos;  // ZERO 阶段目标位姿（可选，空则用 rl_default_pos）
    double entry_target_transition_duration = 0.0;  // RL 入场目标位置过渡时长（秒）
    double switch_transition_duration = 0.0;  // Live handoff position and gain blend, seconds.

    // 可选目标位置限位，按机器人关节顺序，单位 rad；两组为空时禁用。
    std::vector<double> target_position_lower;
    std::vector<double> target_position_upper;
    double target_limit_margin = 0.0;
    std::vector<std::string> joint_names;  // robot_base.joint_names，仅用于截幅诊断

    // ---- RL 策略增益 ----
    std::vector<double> kp;
    std::vector<double> kd;

    // ---- 运行时统计（由 behavior_manager 注入）----
    std::atomic<double> *rl_freq_hz = nullptr;
    RLRuntimeObserver *runtime_observer = nullptr;  // 非持有；仅在 StateRL 生命周期内使用
};

/**
 * @brief 从机型 YAML 装配一个策略对应的完整 StateRL 配置。
 */
RLConfig LoadRLStateConfig(const std::string &yaml_path,
    const std::string &policy_name,
    const std::string &robot_dir);

void ValidateRLTargetPositionLimits(const RLConfig &config);

// 工厂函数
std::unique_ptr<State> CreateStatePowerOff();
std::unique_ptr<State> CreateStateDamp(const std::vector<double> &damp_kd);
std::unique_ptr<State> CreateStateHome(const std::vector<double> &default_pos,
        double gain_ramp_duration,
        double move_duration,
        const std::vector<double> &kp,
        const std::vector<double> &kd,
        const std::vector<double> &target_lower = {},
        const std::vector<double> &target_upper = {});
std::unique_ptr<State> CreateStateZero(const std::vector<double> &default_pos,
                                        const ZeroTransitionConfig &transition_config,
                                        const std::vector<double> &kp,
                                        const std::vector<double> &kd);
std::unique_ptr<State> CreateStateRl(const RLConfig &cfg);
std::unique_ptr<State> CreateStateTrajectory(const joint_trajectory::Config &config,
    const std::vector<double> &ready_position,
    const std::vector<double> &kp, const std::vector<double> &kd);
std::unique_ptr<State> CreatePreparedStateRl(const RLConfig &cfg);
std::unique_ptr<State> CreateStateSafety(double release_duration,
    const robot_base::FaultStatus *fault);

}  // namespace behavior_manager

#endif  // STATE_FACTORY_H
