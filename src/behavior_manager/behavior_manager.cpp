/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file behavior_manager.cpp
 * @brief BehaviorManager 实现
 *
 * 封装 FSM + 状态注册 + 数据管理。
 * application 层仅需与此类交互。
 *
 * 配置：behavior_manager 命名空间
 */

#include "behavior_manager.h"  // 对外接口，位于 include/

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "behavior_fsm.h"      // 内部实现，位于 src/
#include "planner_catalog.h"
#include "policy_adapter/policy_adapter.h"
#include "driver_task.h"
#include "policy_availability.h"
#include "runtime_logger.h"
#include "runtime_timing.h"
#include "state_factory.h"     // 内部实现，位于 src/
namespace behavior_manager {

const char *StateNameStr(StateName s) {
    switch (s) {
    case StateName::POWER_OFF:
        return "POWER_OFF";
    case StateName::DAMP:
        return "DAMP";
    case StateName::ZERO:
        return "ZERO";
    case StateName::RL:
        return "RL";
    case StateName::SAFETY:
        return "SAFETY";
    case StateName::HOME:
        return "HOME";
    case StateName::TRAJECTORY:
        return "TRAJECTORY";
    default:
        return "UNKNOWN";
    }
}

namespace {

double MonotonicTimeSeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct SafetyMonitorConfig {
    double max_roll = 0.0;
    double max_pitch = 0.0;
    double max_angular_velocity = 0.0;
};

enum class SafetyMonitorFault : int32_t {
    kInvalidState = 1,
    kBodyAttitude = 2,
    kAngularVelocity = 3,
};

bool AllFinite(const std::vector<double> &values) {
    return std::all_of(values.begin(), values.end(),
        [](double value) { return std::isfinite(value); });
}

template <std::size_t Size>
bool AllFinite(const std::array<double, Size> &values) {
    return std::all_of(values.begin(), values.end(),
        [](double value) { return std::isfinite(value); });
}

double QuaternionNormSquared(const std::array<double, 4> &quaternion) {
    double norm_squared = 0.0;
    for (double value : quaternion) norm_squared += value * value;
    return norm_squared;
}

void ValidateJointVector(const std::vector<double> &values,
        int num_dof,
        const std::string &path) {
    if (static_cast<int>(values.size()) != num_dof) {
        throw std::runtime_error("[BehaviorManager] " + path + " 维度与 num_dof 不一致");
    }
    for (double value : values) {
        if (!std::isfinite(value)) {
            throw std::runtime_error("[BehaviorManager] " + path + " 包含非有限值");
        }
    }
}

void ValidateGainVector(const std::vector<double> &values,
                        int num_dof,
                        const std::string &path) {
    ValidateJointVector(values, num_dof, path);
    if (std::any_of(values.begin(), values.end(), [](double value) { return value < 0.0; })) {
        throw std::runtime_error("[BehaviorManager] " + path + " 包含负增益");
    }
}

ZeroTransitionConfig LoadZeroTransitionConfig(
        const robot_base::YamlFile &yaml, double move_duration_fallback) {
    const std::string base = "behavior_manager.zero";
    ZeroTransitionConfig config;
    config.move_duration = yaml.Read<double>(base + ".move_duration")
        .value_or(move_duration_fallback);
    config.position_tolerance = yaml.Read<double>(
        base + ".position_tolerance").value_or(0.15);
    config.velocity_tolerance = yaml.Read<double>(
        base + ".velocity_tolerance").value_or(0.10);
    config.settle_duration = yaml.Read<double>(
        base + ".settle_duration").value_or(0.20);
    config.joint_names = yaml.Read<std::vector<std::string>>(
        "robot_base.joint_names").value_or(std::vector<std::string>{});

    const auto positive_finite = [](double value) {
        return std::isfinite(value) && value > 0.0;
    };
    if (!positive_finite(config.move_duration) ||
        !positive_finite(config.position_tolerance) ||
        !positive_finite(config.velocity_tolerance) ||
        !positive_finite(config.settle_duration)) {
        throw std::runtime_error(
            "[BehaviorManager] " + base + " 到位参数无效");
    }
    return config;
}

struct ActionReference {
    std::string file;
    std::array<double, 2> sim_tilt{};

    bool operator!=(const ActionReference &other) const {
        return file != other.file || sim_tilt != other.sim_tilt;
    }
};

struct PreparedPolicyStates {
    ActionReference reference;
    std::string policy_name;
    std::string model_path;
    std::unique_ptr<State> zero;
    std::unique_ptr<State> rl;
    std::unique_ptr<PreparedPolicyStates> reserve;
};

PreparedPolicyStates PreparePolicyStates(
        const std::string &config_path,
        const std::string &policy_name,
        const std::string &robot_dir,
        robot_base::RuntimeEnvironment environment,
        const robot_base::ThreadLoop &infer_thread_cfg,
        const ZeroTransitionConfig &zero_transition_config,
        const std::vector<double> &zero_kp,
        const std::vector<double> &zero_kd,
        std::atomic<double> *rl_freq_hz, const ActionReference &reference = {}) {
    RLConfig config = LoadRLStateConfig(config_path, policy_name, robot_dir);
    if (config.policy_adapter.HasPerception() && environment == robot_base::RuntimeEnvironment::SIMULATION) {
        const auto yaml = robot_base::YamlFile::Load(config_path);
        const auto &source = config.policy_adapter.perceptive.stream;
        const bool local = yaml.Read<std::string>("simulation.mujoco.depth_stream").value_or("perception.depth") == source;
        const auto endpoint = yaml.Read<std::string>(local ? "simulation.mujoco.depth_endpoint" : source + ".sim_endpoint");
        if (endpoint || (local && yaml.Read<bool>(source + ".publish_sim").value_or(false))) {
            if (endpoint) config.policy_adapter.perceptive.endpoint = *endpoint;
            config.policy_adapter.perceptive.clock = "sim";
        }
    }
    if (!reference.file.empty()) config.policy_adapter.reference_file = reference.file;
    if (environment == robot_base::RuntimeEnvironment::SIMULATION && reference.sim_tilt[0] > 0) {
        config.max_roll = reference.sim_tilt[0];
        config.max_pitch = reference.sim_tilt[1];
    }
    config.infer_thread_cfg = infer_thread_cfg;
    config.rl_freq_hz = rl_freq_hz;

    const auto &effective_zero_pos = config.zero_target_pos.empty()
        ? config.policy.rl_default_pos : config.zero_target_pos;
    const auto &effective_zero_kp = zero_kp.empty() ? config.kp : zero_kp;
    const auto &effective_zero_kd = zero_kd.empty() ? config.kd : zero_kd;

    PreparedPolicyStates result;
    result.reference = reference;
    result.policy_name = policy_name;
    result.model_path = config.policy.model_path;
    result.zero = CreateStateZero(effective_zero_pos,
        zero_transition_config, effective_zero_kp, effective_zero_kd);
    result.rl = CreatePreparedStateRl(config);
    return result;
}

}  // namespace

class BehaviorManagerClass::Impl {
public:
    FSM fsm;
    robot_base::RobotData sensor;
    robot_base::FaultStatus sensor_fault;
    robot_base::Command command;
    ControlOutput output;
    std::string config_path;
    std::string robot_dir;  // 机器人资源根目录（绝对路径）
    ZeroTransitionConfig zero_transition_config;
    std::vector<double> zero_kp;
    std::vector<double> zero_kd;
    bool initialized = false;
    std::string pending_policy;               // 待生效的策略名
    std::string active_policy;                // 当前已加载的策略名
    std::unordered_map<std::string, std::string> switch_groups;
    std::unordered_map<std::string, std::string> return_policies;
    std::unordered_set<std::string> selectable_policies;
    using ActionCatalog = std::unordered_map<std::string, std::string>;
    std::unordered_map<std::string, ActionCatalog> policy_actions;
    std::map<std::pair<std::string, std::string>, ActionReference> action_references;
    ActionReference active_reference;

    const ActionReference &RequestedReference(const std::string &policy) const {
        static const ActionReference empty;
        if (policy != action_target || action_target.empty()) return empty;
        const auto it = action_references.find({action_owner, policy_action_status.action});
        return it == action_references.end() ? empty : it->second;
    }
    std::string action_owner;
    std::string action_target;
    bool action_returning = false;
    uint64_t previous_action_sequence = 0;
    robot_base::InteractionStatus policy_action_status;
    // enabled_in：策略及其动作可用的运行环境；动作表以策略名为键，独立 TRAJECTORY 状态用空键
    std::unordered_map<std::string, robot_base::EnvironmentSet> policy_environments;
    std::unordered_map<std::string, std::array<double, 2>> sim_attitude_limits;
    std::unordered_map<std::string, runtime_config::ActionEnvironmentMap> action_environments;
    uint64_t blocked_action_sequence = 0;  // 最近一次因环境不可用而未下发的动作请求
    std::string blocked_action;
    // 由 driver 执行的动作，以策略名为键列出可用的动作名
    std::unordered_map<std::string, std::unordered_set<std::string>> driver_task_actions;
    DriverTask driver_task;
    uint64_t previous_interaction_sequence = 0;  // 最近一次见到的动作请求，非 RL 状态也记录
    uint64_t task_request_sequence = 0;          // 最近一次由 driver 任务应答的请求
    std::string reported_task_detail;
    // 规划器请求由 RL 状态内的跟踪策略处理；无法送达的请求在这里拒绝
    std::unordered_set<std::string> planner_policies;  // 配置了 policy_adapter.planners 的策略
    uint64_t previous_planner_sequence = 0;
    uint64_t withheld_planner_sequence = 0;  // 因 driver 任务运行而未下发的规划器请求
    uint64_t blocked_planner_sequence = 0;
    std::string blocked_planner;
    std::string blocked_planner_detail;
    bool environment_block_reported = false;
    bool hot_switch_requested = false;
    double switch_timeout_s = 30.0;
    double switch_started_s = 0.0;
    struct RecoveryConfig { std::string balance; double timeout_s, slow_after_s, ramp_s; };
    std::unordered_map<std::string, RecoveryConfig> input_recovery;
    std::unique_ptr<PreparedPolicyStates> reserve;
    bool input_warning = false;
    double input_speed_scale = 1;
    uint64_t motion_rearm_sequence = 0;
    bool return_attempted = false;
    bool has_rl = false;                      // 是否配置了 RL 状态
    bool fixed_base = false;
    bool startup_prepare_pending = false;
    bool sensor_received = false;
    std::atomic<double> rl_freq_hz{0.0};      // RL 实时推理频率（Hz）
    robot_base::ThreadLoop infer_thread_cfg;  // 推理线程配置（robot_base.threads.rl_infer）
    std::optional<SeatPosture> seat;
    robot_base::EnvironmentSet seat_environments{false, false};
    std::unique_ptr<State> alternate_home, alternate_zero;
    bool seated_startup = false;
    bool adjusting_seat = false;
    bool return_from_suspended = false;
    bool seat_release_required = false;
    uint32_t last_seat_request = 0;
    runtime_timing::ProgressWatchdog seat_feedback;
    double seat_feedback_timeout_s = 0.0;
    double seat_still_s = 0;

    bool ConsumeSeatRequest(uint32_t sequence) {
        // Control status packet numbers wrap. Repeats and older packets never
        // move the consumed sequence, including after the operator releases.
        const uint32_t advance = sequence - last_seat_request;
        if (!sequence || !advance || (last_seat_request && advance >= (1U << 31))) return false;
        last_seat_request = sequence;
        return true;
    }

    // Swap prebuilt, inactive states only. No profile I/O or policy rebuild in Step().
    void SelectStartup(bool seated) {
        if (seated_startup == seated) return;
        alternate_home = fsm.ReplaceStateDeferred(StateName::HOME, std::move(alternate_home));
        alternate_zero = fsm.ReplaceStateDeferred(StateName::ZERO, std::move(alternate_zero));
        seated_startup = seated;
        seat_still_s = 0;
    }

    bool SeatEnabled() const {
        return seat && sensor.environment != robot_base::RuntimeEnvironment::UNKNOWN &&
            seat_environments.Allows(sensor.environment);
    }
    SafetyMonitorConfig safety_monitor;
    double safety_release_duration = 1.0;
    robot_base::FaultStatus fault;
    uint64_t fault_sequence = 0;
    uint64_t previous_fault_ack_sequence = 0;
    bool fault_block_reported = false;
    uint64_t observed_fault_sequence = 0;
    uint64_t acknowledged_sensor_fault_sequence = 0;
    robot_base::FaultSource acknowledged_sensor_fault_source =
        robot_base::FaultSource::NONE;
    robot_base::FaultCode acknowledged_sensor_fault_code =
        robot_base::FaultCode::NONE;
    int32_t acknowledged_sensor_fault_native_code = 0;
    std::vector<robot_base::FaultStatus> fault_observations;

    // 策略链调度（prerequisite）
    struct PrerequisiteEntry {
        std::string policy;
        double duration;
    };
    std::unordered_map<std::string, PrerequisiteEntry> prerequisite_map;
    std::string final_target_policy;  // 用户最终目标策略；空 = 当前无前置链
    double prerequisite_timer = 0.0;  // 前置策略已运行时长（仅 RL 状态累计）
    bool waiting_prerequisite = false;

    // 边沿检测（control_runtime 每帧重发缓存 cmd，需要识别真实的"用户新请求"）
    std::string prev_switch_policy;          // 上一帧 cmd.switch_policy
    uint64_t prev_policy_request_sequence = 0;
    robot_base::PolicySwitchStatus policy_switch_status;
    StateName prev_fsm_state = StateName::POWER_OFF;  // 上一帧 FSM 状态

    std::future<PreparedPolicyStates> policy_prepare_future;
    std::optional<PreparedPolicyStates> prepared_policy;
    std::vector<std::future<void>> retired_policies;
    std::string preparing_policy;
    ActionReference preparing_reference;
    bool policy_prepare_active = false;
    bool policy_prepare_failed = false;
    bool policy_runtime_ready = false;
    bool policy_prepare_block_reported = false;

    bool RequestedPolicyReady() const {
        return policy_runtime_ready && pending_policy == active_policy &&
            !policy_prepare_active && !prepared_policy;
    }

    bool PolicyEnabled(const std::string &policy) const {
        const auto entry = policy_environments.find(policy);
        return entry == policy_environments.end() || entry->second.Allows(sensor.environment);
    }

    bool ActionEnabled(const std::string &policy, const std::string &action) const {
        const auto catalog = action_environments.find(policy);
        if (catalog == action_environments.end()) return true;
        return runtime_config::ActionEnabled(catalog->second, action, sensor.environment);
    }

    std::string EnvironmentDetail(const std::string &item) const {
        return item + " is not enabled in the " +
            robot_base::RuntimeEnvironmentName(sensor.environment) + " environment";
    }

    // Requests owned by a state or adapter catalog never reach it when the
    // action is disabled here; CurrentInteractionStatus() reports the rejection.
    void BlockUnavailableAction() {
        auto &request = command.interaction;
        if (!action_owner.empty() || request.sequence == 0 ||
            request.operation != robot_base::InteractionRequest::Operation::START ||
            ActionEnabled(has_rl ? active_policy : std::string(), request.action)) return;
        if (blocked_action_sequence != request.sequence) {
            blocked_action_sequence = request.sequence;
            blocked_action = request.action;
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "action request rejected: " + EnvironmentDetail(request.action), false);
        }
        request = {};
    }

    // CurrentPlannerStatus() reports the rejection of a request that no
    // tracker policy can answer in the current state.
    void BlockUnhandledPlannerRequest() {
        const auto request = command.planner;
        if (request.sequence == 0 || request.operation == robot_base::PlannerRequest::Operation::NONE) return;
        // Control repeats the last command, so a withheld request is withheld every time.
        if (request.sequence == withheld_planner_sequence) command.planner = {};
        if (request.sequence == previous_planner_sequence) return;
        previous_planner_sequence = request.sequence;
        std::string detail;
        if (fsm.CurrentState() != StateName::RL) {
            detail = "planner requests are handled in the RL state";
        } else if (driver_task.Running() &&
            request.operation == robot_base::PlannerRequest::Operation::START) {
            detail = "action " + driver_task.Action() + " is running";
            withheld_planner_sequence = request.sequence;
            command.planner = {};
        } else if (!planner_policies.count(active_policy)) {
            detail = "policy " + active_policy + " has no motion planner";
        }
        if (detail.empty()) return;
        blocked_planner_sequence = request.sequence;
        blocked_planner = request.planner;
        blocked_planner_detail = detail;
        runtime_logging::Log(runtime_logging::Level::kWarning,
            "planner request rejected: " + detail, false);
    }

    robot_base::PlannerStatus MergedPlannerStatus() const {
        auto status = fsm.CurrentPlannerStatus();
        if (blocked_planner_sequence <= status.sequence) return status;
        status.sequence = blocked_planner_sequence;
        status.request_accepted = false;
        status.detail = blocked_planner_detail;
        if (status.planner.empty()) status.planner = blocked_planner;
        return status;
    }

    // Why the driver task cannot start now. Empty when it can.
    std::string DriverTaskBlockReason(const std::string &action) const {
        if (fsm.CurrentState() != StateName::RL) return "the robot is not in the RL state";
        if (fault.latched) return "a fault is latched";
        if (command.key != 0) return "a state change is requested";
        if (!ActionEnabled(active_policy, action)) return EnvironmentDetail(action);
        if (hot_switch_requested || waiting_prerequisite || !RequestedPolicyReady())
            return "a policy switch is in progress";
        if (DriverTask::Busy(PolicyInteractionStatus().phase)) return "another action is running";
        using Phase = robot_base::PlannerStatus::Phase;
        const auto planner = fsm.CurrentPlannerStatus().phase;
        if (planner != Phase::IDLE && planner != Phase::READY && planner != Phase::FAILED)
            return "a motion planner holds the reference";
        return {};
    }

    // Takes the requests that belong to a driver task out of the command, so that no
    // adapter answers the same sequence. Control repeats the last command every cycle.
    void HandleDriverTaskRequest() {
        using Operation = robot_base::InteractionRequest::Operation;
        if (driver_task.Running()) {
            command.vx = command.vy = command.wz = 0.0;
            if (command.key == robot_base::kCommandStartReference) command.key = 0;
        }
        const auto request = command.interaction;
        if (request.sequence == 0 || request.operation == Operation::NONE) return;
        if (request.sequence == previous_interaction_sequence) {
            if (request.sequence == task_request_sequence) command.interaction = {};
            return;
        }
        previous_interaction_sequence = request.sequence;
        const auto actions = driver_task_actions.find(active_policy);
        const bool starts_task = request.operation == Operation::START &&
            actions != driver_task_actions.end() && actions->second.count(request.action);
        if (!driver_task.Running() && !starts_task) return;
        task_request_sequence = request.sequence;
        command.interaction = {};
        if (driver_task.Running() && request.operation == Operation::CANCEL) {
            driver_task.Cancel(request.sequence);
            runtime_logging::Log(runtime_logging::Level::kInfo,
                "action " + driver_task.Action() + " cancel requested", false);
            return;
        }
        const std::string reason = driver_task.Running() ?
            "action " + driver_task.Action() + " is running" : DriverTaskBlockReason(request.action);
        if (!reason.empty()) {
            driver_task.Reject(request);
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "action request rejected: " + request.action + ": " + reason, false);
            return;
        }
        driver_task.Start(request, active_policy);
        reported_task_detail.clear();
        command.vx = command.vy = command.wz = 0.0;
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "action " + request.action + " requested from the driver", false);
    }

    // Runs after the state machine, so that no command carries a request out of RL.
    void UpdateDriverTask(double dt) {
        const bool was_running = driver_task.Running();
        const std::string action = driver_task.Action();
        if (fsm.CurrentState() != StateName::RL) {
            if (was_running || !driver_task.GetStatus().action.empty()) driver_task.Abandon();
        } else {
            // The driver was verified with this policy only.
            if (was_running && active_policy != driver_task.Policy()) driver_task.Withdraw();
            driver_task.Update(sensor.task, sensor.task_detail, dt);
        }
        output.task = driver_task.Outgoing();
        if (!was_running) return;
        const auto &detail = driver_task.Detail();
        const bool finished = driver_task.GetStatus().phase == DriverTask::Phase::FINISHED;
        if (!driver_task.Running()) {
            runtime_logging::Log(finished ? runtime_logging::Level::kInfo : runtime_logging::Level::kWarning,
                "action " + action + (finished ? " finished" : " failed") +
                    (detail.empty() ? "" : ": " + detail), false);
        } else if (detail != reported_task_detail && !detail.empty()) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "action " + action + " reports: " + detail, false);
        }
        reported_task_detail = detail;
    }

    robot_base::InteractionStatus MergedInteractionStatus() const {
        const auto policy = PolicyInteractionStatus();
        const auto &task = driver_task.GetStatus();
        if (driver_task.Running() && task.sequence != 0 && DriverTask::Busy(task.phase)) return task;
        if (task.sequence <= policy.sequence) return policy;
        if (!DriverTask::Busy(policy.phase)) return task;
        auto status = policy;
        status.sequence = task.sequence;
        status.request_accepted = task.request_accepted;
        return status;
    }

    robot_base::InteractionStatus PolicyInteractionStatus() const {
        auto status = action_owner.empty() ? fsm.CurrentInteractionStatus() : policy_action_status;
        if (blocked_action_sequence <= status.sequence) return status;
        using Phase = robot_base::InteractionStatus::Phase;
        const bool busy = status.phase == Phase::BLEND_IN || status.phase == Phase::PLAYING ||
            status.phase == Phase::HOLDING || status.phase == Phase::BLEND_OUT;
        // A rejected request must not hide an action that is still running.
        if (!busy) return {blocked_action_sequence, false, Phase::REJECTED, 0.0f, blocked_action};
        status.sequence = blocked_action_sequence;
        status.request_accepted = false;
        return status;
    }

    bool SameSwitchGroup(const std::string &target) const {
        const auto from = switch_groups.find(active_policy);
        const auto to = switch_groups.find(target);
        return from != switch_groups.end() && to != switch_groups.end() &&
            !from->second.empty() && from->second == to->second;
    }

    void StartActionHandoff(const std::string &target) {
        pending_policy = target;
        hot_switch_requested = fsm.CurrentState() == StateName::RL && target != active_policy;
        switch_started_s = MonotonicTimeSeconds();
        waiting_prerequisite = false;
        final_target_policy.clear();
        policy_prepare_failed = false;
        policy_prepare_block_reported = false;
        command.vx = command.vy = command.wz = 0.0;
    }

    void FinishPolicyAction(bool accepted) {
        policy_action_status.request_accepted = accepted;
        policy_action_status.phase = accepted ? robot_base::InteractionStatus::Phase::FINISHED :
            robot_base::InteractionStatus::Phase::REJECTED;
        policy_action_status.progress = accepted ? 1.0f : 0.0f;
        if (policy_action_status.action.empty()) {
            policy_action_status.phase = robot_base::InteractionStatus::Phase::IDLE;
            policy_action_status.progress = 0.0f;
        }
        action_target.clear();
        action_returning = false;
    }

    void HandlePolicyAction(const robot_base::InteractionRequest request) {
        if (action_owner.empty()) return;
        // The catalog owns these requests. Child adapters must not consume the
        // same sequence as an unrelated internal action request.
        command.interaction = {};
        using Operation = robot_base::InteractionRequest::Operation;
        using Phase = robot_base::InteractionStatus::Phase;
        if (request.operation == Operation::NONE || request.sequence == 0 ||
            request.sequence == previous_action_sequence) return;
        previous_action_sequence = request.sequence;
        const bool can_run = fsm.CurrentState() == StateName::RL && !fault.latched && command.key == 0;
        if (request.operation == Operation::CANCEL && can_run &&
            (pending_policy == active_policy || pending_policy == action_target || pending_policy == action_owner)) {
            policy_action_status.sequence = request.sequence;
            policy_action_status.request_accepted = true;
            if (active_policy == action_owner) {
                StartActionHandoff(action_owner);
                FinishPolicyAction(true);
            } else {
                action_returning = true;
                policy_action_status.phase = Phase::BLEND_OUT;
                StartActionHandoff(action_owner);
            }
            return;
        }
        const auto &catalog = policy_actions.at(action_owner);
        const auto action = catalog.find(request.action);
        if (!can_run || request.operation != Operation::START || action == catalog.end() ||
            !ActionEnabled(action_owner, request.action) ||
            !action_target.empty() || active_policy != action_owner || pending_policy != active_policy ||
            !RequestedPolicyReady()) {
            policy_action_status.sequence = request.sequence;
            policy_action_status.request_accepted = false;
            // A rejected second request must not hide a still-running action.
            if (action_target.empty()) {
                policy_action_status.action = request.action;
                policy_action_status.phase = request.action.empty() ? Phase::IDLE : Phase::REJECTED;
                policy_action_status.progress = 0.0f;
            }
            return;
        }
        policy_action_status = {request.sequence, true, Phase::BLEND_IN, 0.0f, request.action};
        action_target = action->second;
        action_returning = false;
        StartActionHandoff(action_target);
    }

    void StartPolicyPreparation(const std::string &policy_name) {
        if (policy_prepare_active || prepared_policy || policy_name.empty()) return;

        const std::string path = config_path;
        const std::string directory = robot_dir;
        const robot_base::ThreadLoop thread_config = infer_thread_cfg;
        const ZeroTransitionConfig transition_config = zero_transition_config;
        const std::vector<double> kp = zero_kp;
        const std::vector<double> kd = zero_kd;
        std::atomic<double> *frequency = &rl_freq_hz;

        const auto reference = RequestedReference(policy_name);
        const auto entry = input_recovery.find(policy_name);
        const std::string balance = entry == input_recovery.end() ? "" : entry->second.balance;
        preparing_policy = policy_name;
        preparing_reference = reference;
        policy_prepare_failed = false;
        policy_prepare_active = true;
        std::cout << "[BehaviorManager] 后台准备 RL 策略: "
            << policy_name << std::endl;
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "preparing RL policy runtime: " + policy_name, false);
        try {
            policy_prepare_future = std::async(std::launch::async,
                [path, policy_name, directory, environment = sensor.environment, thread_config,
                    transition_config, kp, kd, frequency, reference, balance] {
                    robot_base::ThreadLoop::Background("policy_prepare").Apply();
                    auto states = PreparePolicyStates(path, policy_name, directory,
                        environment, thread_config, transition_config, kp, kd, frequency, reference);
                    if (!balance.empty()) {
                        states.reserve = std::make_unique<PreparedPolicyStates>(PreparePolicyStates(
                            path, balance, directory, environment, thread_config, transition_config, kp, kd, frequency));
                        states.rl->EnableInputFallback();
                    }
                    return states;
                });
        } catch (...) {
            policy_prepare_active = false;
            throw;
        }
    }

    void RetirePolicy(std::unique_ptr<State> retired, std::unique_ptr<PreparedPolicyStates> unused = {}) {
        retired_policies.emplace_back(std::async(std::launch::async,
            [state = std::move(retired), backup = std::move(unused)]() mutable {
            robot_base::ThreadLoop::Background("policy_retire").Apply();
            state.reset();
            backup.reset();
        }));
    }

    void InstallPreparedPolicy(PreparedPolicyStates states) {
        if (seated_startup) alternate_zero = std::move(states.zero);
        else fsm.ReplaceState(StateName::ZERO, std::move(states.zero));
        auto old = fsm.ReplaceStateDeferred(StateName::RL, std::move(states.rl));
        RetirePolicy(std::move(old), std::move(reserve));
        reserve = std::move(states.reserve);
        input_warning = false;
        input_speed_scale = 1;
        active_policy = states.policy_name;
        active_reference = std::move(states.reference);
        if (active_policy == action_owner) {
            if (!action_target.empty() || action_returning) FinishPolicyAction(true);
        } else if (!action_target.empty() && active_policy == action_target && !action_returning) {
            policy_action_status.phase = robot_base::InteractionStatus::Phase::PLAYING;
            // Also supports child policies configured for manual reference playback.
            command.key = robot_base::kCommandStartReference;
        } else {
            action_owner = policy_actions.count(active_policy) ? active_policy : "";
            action_target.clear();
            action_returning = false;
            policy_action_status = {};
        }
        return_attempted = false;
        hot_switch_requested = hot_switch_requested && waiting_prerequisite;
        policy_runtime_ready = true;
        policy_prepare_failed = false;
        policy_prepare_block_reported = false;
        prerequisite_timer = 0.0;
        std::cout << "[BehaviorManager] RL 策略已准备: " << active_policy
            << " (" << states.model_path << ")" << std::endl;
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "RL policy runtime prepared: " + active_policy + " (" +
                states.model_path + ")",
            false);
    }

    void HandleInputRecovery(double dt) {
        if (reserve && fsm.CurrentState() == StateName::RL && !fault.latched && command.key == 0) {
            const auto input = fsm.InputStatus();
            const auto &cfg = input_recovery.at(active_policy);
            if ((input.history_delay_s > 0) != input_warning) {
                input_warning = input.history_delay_s > 0;
                runtime_logging::Log(input_warning ? runtime_logging::Level::kWarning : runtime_logging::Level::kInfo,
                    input_warning ? "policy input delayed; keeping " + active_policy :
                                    "policy input restored; continuing " + active_policy, false);
            }
            // Apply to the live command, never replay a released joystick or an expired lease.
            if (input_warning) {
                const double desired = std::clamp(1.0 - (input.history_delay_s - cfg.slow_after_s) / cfg.ramp_s, 0.0, 1.0);
                input_speed_scale = std::min(desired, input_speed_scale);
            } else {
                input_speed_scale = std::min(1.0, input_speed_scale + std::max(0.0, dt) / cfg.ramp_s);
            }
            command.vx *= input_speed_scale;
            command.vy *= input_speed_scale;
            command.wz *= input_speed_scale;
            if (input.frame_age_s >= cfg.timeout_s) {
                auto ready = std::move(reserve);
                const auto target = pending_policy;
                const auto source = active_policy;
                InstallPreparedPolicy(std::move(*ready));
                pending_policy = active_policy;
                hot_switch_requested = false;
                if (target != source && target != active_policy) StartActionHandoff(target);
                motion_rearm_sequence = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
                runtime_logging::Log(runtime_logging::Level::kWarning, "policy input timeout; switched to " + active_policy, false);
            }
        } else {
            input_warning = false;
            input_speed_scale = 1;
        }
        if (motion_rearm_sequence != 0) command.vx = command.vy = command.wz = 0;
    }

    void PollPolicyPreparation() {
        retired_policies.erase(std::remove_if(retired_policies.begin(), retired_policies.end(), [](auto &job) {
            return job.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        }), retired_policies.end());
        if (!retired_policies.empty()) return;
        if (prepared_policy) {
            if (prepared_policy->policy_name != pending_policy ||
                prepared_policy->reference != RequestedReference(pending_policy)) {
                RetirePolicy(std::move(prepared_policy->rl), std::move(prepared_policy->reserve));
                prepared_policy.reset();
                return;
            }
            if (hot_switch_requested && fsm.CurrentState() == StateName::RL &&
                !fault.latched) {
                if (!fsm.ReadyForPolicySwitch()) {
                    if (policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING)
                        policy_switch_status.detail = "waiting for current policy to finish its handoff";
                    return;
                }
                // Validate and capture the target's entry observation just before handoff.
                const auto entry_error = prepared_policy->rl->PrepareEntry(sensor);
                if (!entry_error.empty()) {
                    if (policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING)
                        policy_switch_status.detail = "waiting for target policy: " + entry_error;
                    return;
                }
            }
            if (policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING)
                policy_switch_status.detail.clear();
            InstallPreparedPolicy(std::move(*prepared_policy));
            prepared_policy.reset();
            return;
        }
        if (!policy_prepare_active ||
            policy_prepare_future.wait_for(std::chrono::seconds(0)) !=
                std::future_status::ready) {
            return;
        }

        const std::string completed_policy = preparing_policy;
        const auto completed_reference = std::move(preparing_reference);
        policy_prepare_active = false;
        preparing_policy.clear();
        try {
            PreparedPolicyStates states = policy_prepare_future.get();
            if (hot_switch_requested && (fault.latched || command.key != 0 ||
                    fsm.CurrentState() != StateName::RL)) {
                pending_policy = active_policy;
                hot_switch_requested = false;
                if (policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING) {
                    policy_switch_status.phase = robot_base::PolicySwitchStatus::Phase::REJECTED;
                    policy_switch_status.detail = "running policy switch cancelled by state/fault change";
                }
                RetirePolicy(std::move(states.rl), std::move(states.reserve));
                return;
            }
            if (states.policy_name != pending_policy || states.reference != RequestedReference(pending_policy)) {
                std::cout << "[BehaviorManager] 丢弃已过期的策略准备结果: "
                    << states.policy_name << std::endl;
                RetirePolicy(std::move(states.rl), std::move(states.reserve));
                return;
            }
            prepared_policy.emplace(std::move(states));
        } catch (const std::exception &error) {
            std::cerr << "[BehaviorManager] RL 策略准备失败: "
                << completed_policy << ": " << error.what() << std::endl;
            runtime_logging::Log(runtime_logging::Level::kError,
                "RL policy runtime preparation failed: " + completed_policy +
                    ": " + error.what(),
                false);
            // A newer request may have replaced the failed asynchronous load.
            if (completed_policy != pending_policy || completed_reference != RequestedReference(pending_policy)) return;
            if (policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING) {
                policy_switch_status.phase = robot_base::PolicySwitchStatus::Phase::FAILED;
                policy_switch_status.detail = error.what();
            }
            if (completed_policy != active_policy) {
                if (completed_policy == action_target || completed_policy == action_owner)
                    FinishPolicyAction(false);
                pending_policy = active_policy;
                hot_switch_requested = false;
                final_target_policy.clear();
                waiting_prerequisite = false;
                policy_prepare_failed = false;
            } else {
                policy_prepare_failed = true;
            }
        }
    }

    robot_base::FaultStatus MakeFault(robot_base::FaultSource source,
            robot_base::FaultCode code, const std::string &detail,
            int32_t native_code = 0) const {
        robot_base::FaultStatus result;
        result.active = true;
        result.latched = true;
        result.source = source;
        result.code = code;
        result.native_code = native_code;
        result.detail = detail;
        return result;
    }

    bool IsAcknowledgedSensorFault(const robot_base::FaultStatus &candidate) const {
        return candidate.sequence != 0 &&
            candidate.sequence == acknowledged_sensor_fault_sequence &&
            candidate.source == acknowledged_sensor_fault_source &&
            candidate.code == acknowledged_sensor_fault_code &&
            candidate.native_code == acknowledged_sensor_fault_native_code;
    }

    void ClearAcknowledgedSensorFault() {
        acknowledged_sensor_fault_sequence = 0;
        acknowledged_sensor_fault_source = robot_base::FaultSource::NONE;
        acknowledged_sensor_fault_code = robot_base::FaultCode::NONE;
        acknowledged_sensor_fault_native_code = 0;
    }

    std::optional<robot_base::FaultStatus> EvaluateReportedSensorFault() {
        if (sensor_fault.active) {
            if (IsAcknowledgedSensorFault(sensor_fault)) ClearAcknowledgedSensorFault();
            return sensor_fault;
        }

        if (sensor_fault.latched && !IsAcknowledgedSensorFault(sensor_fault))
            return sensor_fault;
        return std::nullopt;
    }

    std::optional<robot_base::FaultStatus> EvaluateSafetyMonitorFault(StateName state) const {
        const bool base_valid = sensor.IsValid() && std::isfinite(sensor.time) &&
            sensor.time >= 0.0 && AllFinite(sensor.rpy) &&
            AllFinite(sensor.gyro) && AllFinite(sensor.acceleration) &&
            AllFinite(sensor.base_pos) && AllFinite(sensor.base_quat) &&
            QuaternionNormSquared(sensor.base_quat) > 1.0e-12 &&
            AllFinite(sensor.base_vel) && AllFinite(sensor.joint_pos) &&
            AllFinite(sensor.joint_vel);
        const bool optional_vectors_valid =
            (sensor.joint_torque.empty() ||
                (sensor.joint_torque.size() == sensor.joint_pos.size() &&
                    AllFinite(sensor.joint_torque))) &&
            (sensor.joint_temperature.empty() ||
                (sensor.joint_temperature.size() == sensor.joint_pos.size() &&
                    AllFinite(sensor.joint_temperature))) &&
            (sensor.joint_error.empty() ||
                sensor.joint_error.size() == sensor.joint_pos.size());
        if (!base_valid || !optional_vectors_valid) {
            return MakeFault(robot_base::FaultSource::SAFETY_MONITOR,
                robot_base::FaultCode::INVALID_DATA,
                "robot state contains invalid dimensions or non-finite values",
                static_cast<int32_t>(SafetyMonitorFault::kInvalidState));
        }

        if (state != StateName::POWER_OFF && !fixed_base) {
            double roll_limit = safety_monitor.max_roll;
            double pitch_limit = safety_monitor.max_pitch;
            // Use the same limit at preflight and while adjusting after POWER_OFF.
            // Interrupting an active motion with DAMP keeps the normal protection.
            if (state == StateName::DAMP && seated_startup && SeatEnabled() &&
                (fsm.CurrentState() == StateName::POWER_OFF || adjusting_seat) &&
                sensor.rpy[1] < 0 && seat->damp_max_rear_pitch > 0) {
                pitch_limit = seat->damp_max_rear_pitch;
            }
            if (state == StateName::RL && sensor.environment == robot_base::RuntimeEnvironment::SIMULATION) {
                if (const auto limits = fsm.SimulationActionLimits()) {
                    roll_limit = (*limits)[0];
                    pitch_limit = (*limits)[1];
                } else if (active_reference.sim_tilt[0] > 0) {
                    roll_limit = active_reference.sim_tilt[0];
                    pitch_limit = active_reference.sim_tilt[1];
                } else if (const auto it = sim_attitude_limits.find(active_policy); it != sim_attitude_limits.end()) {
                    roll_limit = it->second[0];
                    pitch_limit = it->second[1];
                }
            }
            if ((roll_limit > 0.0 && std::abs(sensor.rpy[0]) > roll_limit) ||
                (pitch_limit > 0.0 && std::abs(sensor.rpy[1]) > pitch_limit)) {
                std::ostringstream detail;
                detail << "body attitude exceeded limit: roll=" << sensor.rpy[0]
                    << ", pitch=" << sensor.rpy[1];
                return MakeFault(robot_base::FaultSource::SAFETY_MONITOR,
                    robot_base::FaultCode::LIMIT_EXCEEDED, detail.str(),
                    static_cast<int32_t>(SafetyMonitorFault::kBodyAttitude));
            }
            if (safety_monitor.max_angular_velocity > 0.0) {
                const auto velocity = std::max_element(
                    sensor.gyro.begin(), sensor.gyro.end(),
                    [](double lhs, double rhs) {
                        return std::abs(lhs) < std::abs(rhs);
                    });
                if (velocity != sensor.gyro.end() &&
                    std::abs(*velocity) > safety_monitor.max_angular_velocity) {
                    std::ostringstream detail;
                    detail << "body angular velocity exceeded limit: "
                        << *velocity << " rad/s";
                    return MakeFault(robot_base::FaultSource::SAFETY_MONITOR,
                        robot_base::FaultCode::LIMIT_EXCEEDED, detail.str(),
                        static_cast<int32_t>(SafetyMonitorFault::kAngularVelocity));
                }
            }
        }

        return std::nullopt;
    }

    void BeginFaultObservationCycle() {
        fault_observations.clear();
    }

    void ObserveFault(const std::optional<robot_base::FaultStatus> &condition) {
        if (!condition || (!condition->active && !condition->latched)) return;
        fault_observations.push_back(*condition);
    }

    bool MatchesCurrentFault(const robot_base::FaultStatus &candidate) const {
        return fault.latched && fault.source == candidate.source &&
            fault.code == candidate.code &&
            fault.native_code == candidate.native_code &&
            observed_fault_sequence == candidate.sequence;
    }

    void LatchFault(const robot_base::FaultStatus &condition) {
        observed_fault_sequence = condition.sequence;
        fault = condition;
        fault.latched = true;
        fault.sequence = ++fault_sequence;
        fault.timestamp_s = MonotonicTimeSeconds();
        runtime_logging::Log(runtime_logging::Level::kError,
            std::string("fault latched: source=") +
                robot_base::FaultSourceName(fault.source) +
                ", code=" + robot_base::FaultCodeName(fault.code) +
                ", detail=" + fault.detail,
            false);
    }

    void ResolveObservedFaults() {
        const auto active_root = std::find_if(
            fault_observations.begin(), fault_observations.end(),
            [this](const robot_base::FaultStatus &candidate) {
                return candidate.active && MatchesCurrentFault(candidate);
            });
        if (fault.latched && fault.active &&
            active_root != fault_observations.end()) {
            return;
        }

        const auto first_active = std::find_if(
            fault_observations.begin(), fault_observations.end(),
            [](const robot_base::FaultStatus &candidate) {
                return candidate.active;
            });
        if (first_active != fault_observations.end()) {
            LatchFault(*first_active);
            return;
        }

        if (fault.latched) {
            fault.active = false;
            return;
        }

        const auto first_latched = std::find_if(
            fault_observations.begin(), fault_observations.end(),
            [](const robot_base::FaultStatus &candidate) {
                return candidate.latched;
            });
        if (first_latched != fault_observations.end()) {
            LatchFault(*first_latched);
        }
    }

    void AcknowledgeFault(uint64_t sequence) {
        if (!fault.latched || fsm.CurrentState() != StateName::POWER_OFF) return;
        if (sequence == 0 || sequence != fault.sequence) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "fault acknowledgement rejected because its sequence is stale", false);
            return;
        }
        if (fault.active || sensor_fault.active) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "fault acknowledgement rejected because the condition is still active",
                false);
            return;
        }
        runtime_logging::Log(runtime_logging::Level::kInfo,
            std::string("fault acknowledged: source=") +
                robot_base::FaultSourceName(fault.source) +
                ", code=" + robot_base::FaultCodeName(fault.code),
            false);
        if (sensor_fault.latched && !sensor_fault.active &&
            sensor_fault.source == fault.source && sensor_fault.code == fault.code &&
            sensor_fault.native_code == fault.native_code &&
            sensor_fault.sequence == observed_fault_sequence) {
            acknowledged_sensor_fault_sequence = sensor_fault.sequence;
            acknowledged_sensor_fault_source = sensor_fault.source;
            acknowledged_sensor_fault_code = sensor_fault.code;
            acknowledged_sensor_fault_native_code = sensor_fault.native_code;
        }
        fault = {};
        observed_fault_sequence = 0;
        fault_block_reported = false;
    }

    void LoadConfig(const std::string &path) {
        config_path = path;

        // 从 YAML 初始化 RobotBase（获取 num_dof 并初始化关节向量大小）
        sensor = robot_base::RobotData::FromYaml(path);
        int num_dof = sensor.num_dof;

        robot_base::YamlFile yaml_file = robot_base::YamlFile::Load(path);
        fixed_base = yaml_file.Read<bool>("robot_base.fixed_base").value_or(false);
        const bool trajectory_enabled = yaml_file.Read<bool>(
            "behavior_manager.trajectory.enabled").value_or(false);
        startup_prepare_pending = yaml_file.Read<bool>(
            "behavior_manager.trajectory.prepare_on_start").value_or(false);
        if (startup_prepare_pending && (!fixed_base || !trajectory_enabled))
            throw std::runtime_error("automatic preparation requires fixed-base trajectory control");
        if (trajectory_enabled && (!fixed_base || yaml_file.Read<std::string>("rl_policy.type"))) {
            throw std::runtime_error(
                "trajectory behavior requires fixed_base=true and no rl_policy");
        }
        if (fixed_base && yaml_file.Read<std::string>("rl_policy.type")) {
            throw std::runtime_error("fixed_base profile cannot enable locomotion RL");
        }

        // 解析 robot_dir（绝对路径）
        robot_dir =
            yaml_file.ToAbsPath(yaml_file.Read<std::string>("robot_base.robot_dir").value());

        // 读取推理线程配置（robot_base.threads.rl_infer）
        infer_thread_cfg = robot_base::ThreadLoop::FromYaml(yaml_file, "rl_infer");

        safety_monitor.max_roll = yaml_file.Read<double>(
            "behavior_manager.safety.max_roll").value_or(0.0);
        safety_monitor.max_pitch = yaml_file.Read<double>(
            "behavior_manager.safety.max_pitch").value_or(0.0);
        safety_monitor.max_angular_velocity = yaml_file.Read<double>(
            "behavior_manager.safety.max_angular_velocity").value_or(0.0);
        safety_release_duration = yaml_file.Read<double>(
            "behavior_manager.safety.release_duration_s").value_or(1.0);
        const std::array<double, 3> safety_limits = {
            safety_monitor.max_roll, safety_monitor.max_pitch,
            safety_monitor.max_angular_velocity};
        if (!AllFinite(safety_limits) ||
            std::any_of(safety_limits.begin(), safety_limits.end(),
                [](double value) { return value < 0.0; })) {
            throw std::runtime_error(
                "[BehaviorManager] behavior_manager.safety 限值无效");
        }
        if (!std::isfinite(safety_release_duration) || safety_release_duration < 0.0) {
            throw std::runtime_error(
                "[BehaviorManager] behavior_manager.safety.release_duration_s 无效");
        }

        // 机器人基本信息（用于日志输出，从 robot_base 获取）
        std::cout << "[BehaviorManager] 机器人: " << sensor.name << ", 自由度: " << num_dof
                << std::endl;

        const auto default_joint_pos =
            yaml_file.Read<std::vector<double>>("robot_base.default_joint_pos").value_or(
                std::vector<double>{});
        const auto robot_kp = yaml_file.Read<std::vector<double>>("robot_base.kp").value_or(
            std::vector<double>{});
        const auto robot_kd = yaml_file.Read<std::vector<double>>("robot_base.kd").value_or(
            std::vector<double>{});
        ValidateJointVector(default_joint_pos, num_dof, "robot_base.default_joint_pos");
        ValidateGainVector(robot_kp, num_dof, "robot_base.kp");
        ValidateGainVector(robot_kd, num_dof, "robot_base.kd");

        // 无 RL 时，ZERO 默认回退到机型默认姿态。
        auto zero_pos_opt = yaml_file.Read<std::vector<double>>("behavior_manager.zero_pos");
        std::vector<double> zero_pos = zero_pos_opt.value_or(default_joint_pos);
        ValidateJointVector(zero_pos, num_dof, "behavior_manager.zero_pos");

        // 加载 PD 参数（仅 damp_kd，RL 策略 kp/kd 由各策略配置独立提供）
        auto load_array = [&](const std::string &key) {
            return yaml_file.Read<std::vector<double>>("behavior_manager." + key)
                .value_or(std::vector<double>{});
        };

        // 缓存状态参数，供初始注册和运行时策略切换共同使用。
        const double legacy_zero_duration =
            yaml_file.Read<double>("behavior_manager.zero_duration").value_or(3.0);
        zero_transition_config = LoadZeroTransitionConfig(
            yaml_file, legacy_zero_duration);
        const double home_gain_ramp_duration =
            yaml_file.Read<double>("behavior_manager.home.gain_ramp_duration").value_or(1.0);
        const double home_move_duration =
            yaml_file.Read<double>("behavior_manager.home.move_duration").value_or(3.0);
        if (!std::isfinite(home_gain_ramp_duration) ||
            home_gain_ramp_duration <= 0.0 ||
            !std::isfinite(home_move_duration) || home_move_duration <= 0.0) {
            throw std::runtime_error(
                "[BehaviorManager] HOME 切换时长配置无效");
        }

        const auto home_kp =
            yaml_file.Read<std::vector<double>>("behavior_manager.home.kp").value_or(robot_kp);
        const auto home_kd =
            yaml_file.Read<std::vector<double>>("behavior_manager.home.kd").value_or(robot_kd);
        ValidateGainVector(home_kp, num_dof, "behavior_manager.home.kp");
        ValidateGainVector(home_kd, num_dof, "behavior_manager.home.kd");
        std::vector<double> home_lower, home_upper;
        // Safety limits require strict YAML parsing: conversion errors must not
        // be interpreted as an omitted optional setting.
        const auto home_node = YAML::LoadFile(path)["behavior_manager"]["home"];
        if (home_node && (home_node["target_position_lower"] || home_node["target_position_upper"])) {
            home_lower = home_node["target_position_lower"].as<std::vector<double>>();
            home_upper = home_node["target_position_upper"].as<std::vector<double>>();
            if (home_lower.empty() || home_upper.empty())
                throw std::runtime_error("HOME target limits must not be empty when configured");
        }
        const auto zero_kp_opt =
            yaml_file.Read<std::vector<double>>("behavior_manager.zero.kp");
        const auto zero_kd_opt =
            yaml_file.Read<std::vector<double>>("behavior_manager.zero.kd");
        if (zero_kp_opt.has_value() != zero_kd_opt.has_value()) {
            throw std::runtime_error(
                "[BehaviorManager] behavior_manager.zero.kp/kd 必须同时配置");
        }
        if (zero_kp_opt) {
            zero_kp = *zero_kp_opt;
            zero_kd = *zero_kd_opt;
            ValidateGainVector(zero_kp, num_dof, "behavior_manager.zero.kp");
            ValidateGainVector(zero_kd, num_dof, "behavior_manager.zero.kd");
        }

        // 初始化输出维度
        output.target_pos.assign(num_dof, 0.0);
        output.target_vel.assign(num_dof, 0.0);
        output.target_torque.assign(num_dof, 0.0);

        // 加载 DAMP 状态阻尼 kd
        std::vector<double> damp_kd = load_array("damp_kd");
        if (damp_kd.empty()) {
            throw std::runtime_error("[BehaviorManager] 缺少配置项 behavior_manager.damp_kd");
        }
        ValidateGainVector(damp_kd, num_dof, "behavior_manager.damp_kd");

        // 注册固定状态
        fsm.AddState(StateName::POWER_OFF, CreateStatePowerOff());
        fsm.AddState(StateName::DAMP, CreateStateDamp(damp_kd));
        const auto profile = yaml_file.Read<std::string>("behavior_manager.seat.profile");
        if (profile) {
            if (fixed_base || !yaml_file.Contains("rl_policy.type") ||
                !yaml_file.Contains("behavior_manager.seat.enabled_in"))
                throw std::runtime_error("seat requires floating-base RL and explicit enabled_in");
            seat_environments = robot_base::EnvironmentSet::FromYaml(yaml_file, "behavior_manager.seat.enabled_in");
            const auto config = YAML::LoadFile(robot_dir + "/" + *profile);
            seat = LoadSeatPosture(config, zero_transition_config.joint_names);
            const double timeout = yaml_file.Read<double>("behavior_manager.safety.driver_state_timeout_s")
                .value_or(0.05);
            const double dt = yaml_file.Read<double>("behavior_manager.control_dt").value_or(0.02);
            if (!std::isfinite(timeout) || timeout <= 0 || !std::isfinite(dt) || dt <= 0)
                throw std::runtime_error("invalid control period or driver state timeout");
            seat_feedback_timeout_s = std::max(2 * dt, timeout);
            if (seat->damp_max_rear_pitch > 0 &&
                (safety_monitor.max_roll <= 0 || safety_monitor.max_pitch <= 0 ||
                seat->recovery_tilt_limits[0] >= safety_monitor.max_roll ||
                seat->recovery_tilt_limits[1] >= std::min(safety_monitor.max_pitch, seat->damp_max_rear_pitch)))
                throw std::runtime_error("seat recovery must stay within damping and HOME attitude limits");
            alternate_home = CreateSeatState(config, *seat, false, home_lower, home_upper);
            alternate_zero = CreateSeatState(config, *seat, true, home_lower, home_upper);
        }
        fsm.AddState(StateName::HOME,
            CreateStateHome(default_joint_pos, home_gain_ramp_duration,
                            home_move_duration, home_kp, home_kd, home_lower, home_upper));

        // RL 状态配置：调用 policy_executor 提供的统一解析接口
        // ZERO 目标位置跟随当前策略，控制增益使用 behavior_manager.zero。
        auto rl_type_opt = yaml_file.Read<std::string>("rl_policy.type");
        if (rl_type_opt) {
            const std::string rl_type = rl_type_opt.value();

            // 当前仅支持 onnx_infer 后端，未来可扩展 torch 等
            if (rl_type != "onnx_infer") {
                throw std::runtime_error("[BehaviorManager] 不支持的 rl_policy type: " + rl_type);
            }

            // 记录初始策略名（pending_policy 与 active_policy 保持一致，避免启动时触发切换）
            active_policy =
                yaml_file.Read<std::string>("rl_policy.onnx_infer.default_policy").value_or("");
            pending_policy = active_policy;

            RLConfig rc =
                LoadRLStateConfig(path, active_policy, robot_dir);
            rc.infer_thread_cfg = infer_thread_cfg;
            rc.rl_freq_hz = &rl_freq_hz;

            // ZERO 状态目标位姿：优先用 zero_target_pos（如果配了），否则用 rl_default_pos
            const auto &effective_zero_pos = rc.zero_target_pos.empty()
                ? rc.policy.rl_default_pos : rc.zero_target_pos;
            const auto &effective_zero_kp = zero_kp.empty() ? rc.kp : zero_kp;
            const auto &effective_zero_kd = zero_kd.empty() ? rc.kd : zero_kd;
            fsm.AddState(StateName::ZERO,
                CreateStateZero(effective_zero_pos, zero_transition_config,
                                effective_zero_kp, effective_zero_kd));

            fsm.AddState(StateName::RL, CreatePreparedStateRl(rc));
            has_rl = true;

            policy_runtime_ready = true;
            std::cout << "[BehaviorManager] RL 策略已准备 ("
                    << rc.policy.model_path << ")" << std::endl;

            // 解析所有策略的可选 prerequisite 子节点，构建策略链 map
            auto policy_names = yaml_file.Read<std::vector<std::string>>(
                "rl_policy.onnx_infer.policy_names").value_or(std::vector<std::string>{});
            selectable_policies.insert(policy_names.begin(), policy_names.end());
            const auto policy_nodes = YAML::LoadFile(path)["rl_policy"]["onnx_infer"]["policies"];
            for (const auto &node : policy_nodes) {
                const auto pname = node.first.as<std::string>();
                if (const auto recovery = node.second["input_recovery"]) {
                    input_recovery[pname] = {recovery["balance_policy"].as<std::string>(),
                        recovery["timeout_s"].as<double>(), recovery["slow_after_s"].as<double>(),
                        recovery["ramp_s"].as<double>()};
                }
                const auto policy = node.second;
                if (policy["sim_use_policy_attitude_limits"].as<bool>(false)) {
                    if (policy["policy_adapter"] && policy["policy_adapter"]["sim_only_action_limits"])
                        throw std::runtime_error(pname + ": conflicting simulation attitude limits");
                    const double roll = policy["max_roll"].as<double>();
                    const double pitch = policy["max_pitch"].as<double>();
                    if (!std::isfinite(roll) || !std::isfinite(pitch) || roll <= 0 || pitch <= 0)
                        throw std::runtime_error(pname + ": expected positive finite max_roll/max_pitch");
                    sim_attitude_limits.emplace(pname, std::array<double, 2>{roll, pitch});
                }
                switch_groups[pname] = yaml_file.Read<std::string>(
                    "rl_policy.onnx_infer.policies." + pname + ".switch_group").value_or("");
                policy_environments[pname] = runtime_config::LoadPolicyEnvironments(yaml_file, pname);
                if (!runtime_config::LoadPolicyPlanners(yaml_file, pname).empty()) {
                    planner_policies.insert(pname);
                }
                action_environments[pname] = runtime_config::LoadActionEnvironments(
                    yaml_file, runtime_config::PolicyActionCatalog(yaml_file, pname));
                for (const auto &task : runtime_config::LoadDriverTaskActions(yaml_file, pname)) {
                    action_environments[pname][task.name] = task.environments;
                    driver_task_actions[pname].insert(task.name);
                }
                return_policies[pname] = yaml_file.Read<std::string>(
                    "rl_policy.onnx_infer.policies." + pname + ".return_policy").value_or("");
                const std::string base = "rl_policy.onnx_infer.policies." + pname + ".prerequisite";
                auto pre_pol = yaml_file.Read<std::string>(base + ".policy");
                auto pre_dur = yaml_file.Read<double>(base + ".duration");
                if (pre_pol && pre_dur && !pre_pol->empty() && *pre_pol != pname) {
                    prerequisite_map[pname] = {*pre_pol, *pre_dur};
                    std::cout << "[BehaviorManager] 策略链: " << pname << " ← " << *pre_pol
                            << " (" << *pre_dur << "s)" << std::endl;
                }
                const auto catalog = node.second["policy_actions"];
                if (catalog) {
                    if (!selectable_policies.count(pname) || !catalog["action_names"] ||
                        !catalog["actions"] || switch_groups[pname].empty())
                        throw std::runtime_error("policy_actions requires a selectable entry and switch_group");
                    auto &actions = policy_actions[pname];
                    for (const auto &name : catalog["action_names"].as<std::vector<std::string>>()) {
                        const auto target = catalog["actions"][name]["policy"].as<std::string>();
                        const auto entry = catalog["actions"][name];
                        if (entry["reference_file"] || entry["sim_attitude_limits"]) {
                            ActionReference ref;
                            if (entry["reference_file"]) {
                                ref.file = policy_adapter::ResolveActionReference(
                                    robot_dir, entry["reference_file"].as<std::string>());
                            }
                            if (entry["sim_attitude_limits"]) {
                                ref.sim_tilt = entry["sim_attitude_limits"].as<std::array<double, 2>>();
                                for (double v : ref.sim_tilt)
                                    if (!(v > 0 && v <= 3.15))
                                        throw std::runtime_error("invalid simulation action tilt limit");
                            }
                            action_references[{pname, name}] = std::move(ref);
                        }
                        if (name.empty() || target.empty() || !actions.emplace(name, target).second)
                            throw std::runtime_error("policy_actions contains an empty or duplicate action");
                    }
                    if (actions.empty()) throw std::runtime_error("policy_actions must not be empty");
                }
            }
            for (const auto &[owner, actions] : policy_actions) {
                const auto idle = policy_nodes[owner]["policy_actions"]["idle_policy"].as<std::string>();
                if (idle == owner || !switch_groups.count(idle) || policy_actions.count(idle) ||
                    switch_groups[idle] != switch_groups[owner] || prerequisite_map.count(idle) ||
                    !return_policies[idle].empty())
                    throw std::runtime_error("policy_actions.idle_policy requires an unchained standby policy "
                        "in the same switch_group");
                if (prerequisite_map.count(owner) || !return_policies[owner].empty())
                    throw std::runtime_error("policy_actions entry must remain active while idle");
                for (const auto &[name, target] : actions) {
                    if (!switch_groups.count(target) || switch_groups[target] != switch_groups[owner] ||
                        selectable_policies.count(target) || policy_actions.count(target) ||
                        prerequisite_map.count(target) || !return_policies[target].empty())
                        throw std::runtime_error("policy_actions child must be a non-selectable, unchained policy "
                            "in the same switch_group: " + owner + "/" + name);
                }
            }
            action_owner = policy_actions.count(active_policy) ? active_policy : "";
            const auto switch_config = YAML::LoadFile(path)["behavior_manager"]["policy_switch"];
            if (switch_config && switch_config["timeout_s"])
                switch_timeout_s = switch_config["timeout_s"].as<double>();
            if (!std::isfinite(switch_timeout_s) || switch_timeout_s <= 0.0)
                throw std::runtime_error("policy_switch.timeout_s must be positive");
            for (const auto &[name, target] : return_policies) {
                if (!target.empty() && (name == target || !switch_groups.count(target) ||
                    switch_groups[name].empty() || switch_groups[name] != switch_groups[target]))
                    throw std::runtime_error("return_policy requires a different policy in the same switch_group");
            }
            for (const auto &[name, entry] : prerequisite_map) {
                if (!switch_groups.count(entry.policy) || !std::isfinite(entry.duration) ||
                    entry.duration <= 0.0 || prerequisite_map.count(entry.policy))
                    throw std::runtime_error("prerequisite requires a selectable, non-chained policy and positive duration");
            }
            // A policy reached without an operator request must be enabled
            // wherever the policy or action leading to it is enabled.
            const auto require_enabled = [this](const std::string &target,
                    const robot_base::EnvironmentSet &source, const std::string &what) {
                if (!policy_environments[target].Covers(source))
                    throw std::runtime_error("enabled_in of policy " + target +
                        " must cover " + what);
            };
            for (const auto &[name, cfg] : input_recovery) {
                if (cfg.balance == name || !selectable_policies.count(cfg.balance) ||
                    switch_groups[name].empty() || switch_groups[name] != switch_groups[cfg.balance] ||
                    input_recovery.count(cfg.balance) || !std::isfinite(cfg.timeout_s) ||
                    !std::isfinite(cfg.slow_after_s) || !std::isfinite(cfg.ramp_s) || cfg.slow_after_s <= 0 ||
                    cfg.ramp_s <= 0 || cfg.slow_after_s + cfg.ramp_s > cfg.timeout_s)
                    throw std::runtime_error("input_recovery needs an independent balance policy and positive timeout");
                require_enabled(cfg.balance, policy_environments[name], "input recovery for " + name);
                if (name == active_policy) {
                    reserve = std::make_unique<PreparedPolicyStates>(PreparePolicyStates(path, cfg.balance, robot_dir,
                        sensor.environment, infer_thread_cfg, zero_transition_config, zero_kp, zero_kd, &rl_freq_hz));
                    fsm.EnableInputFallback();
                }
            }
            for (const auto &[name, target] : return_policies) {
                if (!target.empty())
                    require_enabled(target, policy_environments[name], "return_policy source " + name);
            }
            for (const auto &[name, entry] : prerequisite_map) {
                require_enabled(entry.policy, policy_environments[name], "prerequisite source " + name);
            }
            for (const auto &[owner, actions] : policy_actions) {
                require_enabled(policy_nodes[owner]["policy_actions"]["idle_policy"].as<std::string>(),
                    policy_environments[owner], "policy_actions entry " + owner);
                for (const auto &[name, target] : actions) {
                    require_enabled(target, action_environments[owner][name],
                        "policy_actions action " + owner + "/" + name);
                }
            }
        } else {
            // 无 RL 策略时，ZERO 使用独立安全增益和可选 zero_pos。
            const auto &effective_zero_kp = zero_kp.empty() ? home_kp : zero_kp;
            const auto &effective_zero_kd = zero_kd.empty() ? home_kd : zero_kd;
            if (trajectory_enabled) {
                zero_transition_config.next_state = StateName::TRAJECTORY;
                const auto config = joint_trajectory::LoadConfig(
                    yaml_file, "behavior_manager.trajectory", robot_dir);
                const auto kp = yaml_file.Read<std::vector<double>>(
                    "behavior_manager.trajectory.kp").value_or(effective_zero_kp);
                const auto kd = yaml_file.Read<std::vector<double>>(
                    "behavior_manager.trajectory.kd").value_or(effective_zero_kd);
                ValidateGainVector(kp, num_dof, "behavior_manager.trajectory.kp");
                ValidateGainVector(kd, num_dof, "behavior_manager.trajectory.kd");
                fsm.AddState(StateName::TRAJECTORY,
                    CreateStateTrajectory(config, zero_pos, kp, kd));
                action_environments[""] = runtime_config::LoadTrajectoryActionEnvironments(yaml_file);
            }
            fsm.AddState(StateName::ZERO,
                CreateStateZero(
                    zero_pos, zero_transition_config,
                    effective_zero_kp, effective_zero_kd));
            std::cout << "[BehaviorManager] RL 状态: 未配置" << std::endl;
        }

        fsm.AddState(StateName::SAFETY,
            CreateStateSafety(safety_release_duration, &fault));

        // 设置共享数据指针
        fsm.SetDataPointers(&sensor, &command, &output);
        if (yaml_file.Read<bool>("simulation.mujoco.start_seated").value_or(false)) {
            if (!seat || !seat_environments.simulation)
                throw std::runtime_error("missing simulation seat profile");
            SelectStartup(true);
        }
    }
};

BehaviorManagerClass::BehaviorManagerClass(const std::string &config_path)
    : impl_(std::make_unique<Impl>()) {
    impl_->LoadConfig(config_path);
}

BehaviorManagerClass::~BehaviorManagerClass() = default;

void BehaviorManagerClass::Init() {
    impl_->fsm.Init();
    impl_->initialized = true;
    std::cout << "[BehaviorManager] 初始化完成" << std::endl;
}

void BehaviorManagerClass::Step(float control_dt, float rl_dt) {
    if (!impl_->initialized)
        return;

    impl_->BeginFaultObservationCycle();
    impl_->ObserveFault(impl_->EvaluateReportedSensorFault());
    impl_->ObserveFault(impl_->EvaluateSafetyMonitorFault(impl_->fsm.CurrentState()));
    const auto state_fault_before_step = impl_->fsm.CurrentFault();
    if (state_fault_before_step.active || state_fault_before_step.latched) {
        impl_->ObserveFault(state_fault_before_step);
    }
    impl_->ResolveObservedFaults();
    impl_->HandleInputRecovery(control_dt);
    const bool running_switch = impl_->hot_switch_requested &&
        impl_->fsm.CurrentState() == StateName::RL;
    const bool switch_timed_out = running_switch &&
        MonotonicTimeSeconds() - impl_->switch_started_s > impl_->switch_timeout_s;
    // HMI keeps a numbered request in every heartbeat up to its acknowledgement.
    // While the prerequisite runs, it is both active and pending, but the
    // numbered request for the final policy is still subject to withdrawal.
    const bool withdrawn = impl_->policy_switch_status.sequence != 0 &&
        impl_->policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING &&
        impl_->command.switch_policy.empty() &&
        (impl_->waiting_prerequisite || impl_->pending_policy != impl_->active_policy);
    if (running_switch && (impl_->fault.latched || impl_->command.key == -1 ||
        impl_->command.key == 1 || switch_timed_out || withdrawn)) {
        if (impl_->pending_policy == impl_->action_target ||
            impl_->pending_policy == impl_->action_owner) impl_->FinishPolicyAction(false);
        impl_->pending_policy = impl_->active_policy;
        impl_->hot_switch_requested = false;
        impl_->waiting_prerequisite = false;
        impl_->final_target_policy.clear();
        if (impl_->policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING) {
            impl_->policy_switch_status.phase = robot_base::PolicySwitchStatus::Phase::REJECTED;
            const auto waiting_reason = impl_->policy_switch_status.detail;
            impl_->policy_switch_status.detail = switch_timed_out
                ? "policy handoff timed out; current policy retained"
                : "policy handoff cancelled; current policy retained";
            if (switch_timed_out && !waiting_reason.empty())
                impl_->policy_switch_status.detail += ": " + waiting_reason;
        }
    }
    impl_->fsm.RequestPolicySwitch(impl_->hot_switch_requested && impl_->prepared_policy &&
        impl_->pending_policy != impl_->active_policy, impl_->action_returning);
    if (impl_->hot_switch_requested) {
        impl_->command.vx = impl_->command.vy = impl_->command.wz = 0.0;
    }
    impl_->PollPolicyPreparation();

    StateName current = impl_->fsm.CurrentState();
    if (impl_->fault.latched && current != StateName::POWER_OFF &&
        current != StateName::SAFETY) {
        impl_->fsm.ForceSwitch(StateName::SAFETY,
            std::string("latched fault: ") +
                robot_base::FaultSourceName(impl_->fault.source) + "/" +
                robot_base::FaultCodeName(impl_->fault.code));
        current = impl_->fsm.CurrentState();
    }
    // Consume a numbered request once, even when refused. A late copy after
    // release must not be mistaken for a new press, including after a mode change.
    auto &key = impl_->command.key;
    const bool seat_start_request = (current == StateName::POWER_OFF && key == 1) ||
        (current == StateName::DAMP && key == 4) || (current == StateName::HOME && key == 2);
    const auto sequence = impl_->command.seat_request_sequence;
    if (sequence && (key == 1 || key == 4 || key == 2) &&
        (!impl_->ConsumeSeatRequest(sequence) || !impl_->seated_startup || !seat_start_request)) key = 0;
    if (key && impl_->seated_startup && seat_start_request && !SeatReady()) {
        impl_->seat_release_required = true;
        key = 0;
    }
    if (impl_->fault.latched && current == StateName::POWER_OFF &&
        impl_->command.key != 0 && impl_->command.key != -1) {
        impl_->command.key = 0;
        if (!impl_->fault_block_reported) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "FSM power-on request blocked by a latched fault", false);
            impl_->fault_block_reported = true;
        }
    }

    const bool policy_preparation_state =
        current == StateName::POWER_OFF || current == StateName::DAMP ||
        (impl_->seated_startup && current == StateName::HOME) ||
        (current == StateName::RL && impl_->pending_policy != impl_->active_policy);
    if (impl_->has_rl && policy_preparation_state &&
        !impl_->RequestedPolicyReady() && !impl_->policy_prepare_active &&
        !impl_->policy_prepare_failed) {
        try {
            impl_->StartPolicyPreparation(impl_->pending_policy);
        } catch (const std::exception &error) {
            impl_->policy_prepare_failed = true;
            if (impl_->policy_switch_status.phase ==
                    robot_base::PolicySwitchStatus::Phase::PREPARING) {
                impl_->policy_switch_status.phase = robot_base::PolicySwitchStatus::Phase::FAILED;
                impl_->policy_switch_status.detail = error.what();
            }
            if (impl_->pending_policy != impl_->active_policy) {
                if (impl_->pending_policy == impl_->action_target ||
                    impl_->pending_policy == impl_->action_owner) impl_->FinishPolicyAction(false);
                impl_->pending_policy = impl_->active_policy;
                impl_->hot_switch_requested = false;
                impl_->final_target_policy.clear();
                impl_->waiting_prerequisite = false;
                impl_->policy_prepare_failed = false;
            }
            std::cerr << "[BehaviorManager] 无法启动 RL 策略准备: "
                << error.what() << std::endl;
            runtime_logging::Log(runtime_logging::Level::kError,
                std::string("failed to start RL policy preparation: ") +
                    error.what(),
                false);
        }
    }
    if (impl_->RequestedPolicyReady() &&
        (!impl_->waiting_prerequisite || current != StateName::RL) &&
        impl_->policy_switch_status.phase == robot_base::PolicySwitchStatus::Phase::PREPARING) {
        impl_->policy_switch_status.phase = robot_base::PolicySwitchStatus::Phase::READY;
    }
    if (impl_->has_rl && current == StateName::DAMP &&
        impl_->command.key == 4 && !impl_->RequestedPolicyReady()) {
        impl_->command.key = 0;
        if (!impl_->policy_prepare_block_reported) {
            const std::string detail = impl_->policy_prepare_failed
                ? "RL policy runtime is unavailable"
                : "RL policy runtime is still being prepared";
            std::cout << "[BehaviorManager] RL 策略尚未准备完成，暂不进入 HOME"
                << std::endl;
            runtime_logging::Log(
                runtime_logging::Level::kWarning, detail, false);
            impl_->policy_prepare_block_reported = true;
        }
    }

    if (key == robot_base::kCommandSuspendedStartup || key == robot_base::kCommandSeatedStartup) {
        // The simulator must also change its physical scene, handled by the SDK launcher.
        if (current == StateName::POWER_OFF && !impl_->fault.latched && impl_->SeatEnabled() &&
            impl_->sensor.environment == robot_base::RuntimeEnvironment::REAL)
            impl_->SelectStartup(key == robot_base::kCommandSeatedStartup);
        key = 0;
    }
    if (impl_->seated_startup && !impl_->SeatEnabled() && key > 0 &&
        (current == StateName::POWER_OFF || key != 1)) key = 0;
    if (impl_->SeatEnabled()) {
        const bool still = current == StateName::RL && impl_->active_policy == "stand" &&
            impl_->RequestedPolicyReady() && !impl_->hot_switch_requested && !impl_->fault.latched &&
            !impl_->driver_task.Running() &&
            impl_->command.vx == 0 && impl_->command.vy == 0 && impl_->command.wz == 0 &&
            impl_->MergedInteractionStatus().phase == robot_base::InteractionStatus::Phase::IDLE &&
            impl_->seat->Standing(impl_->sensor) && SeatPosture::Still(impl_->sensor);
        impl_->seat_still_s = still ? impl_->seat_still_s + control_dt : 0;
        if (key == robot_base::kCommandSitDown && current == StateName::RL) {
            const bool ready = SeatReady();
            key = 0;
            if (ready) {
                const bool was_seated = impl_->seated_startup;
                impl_->SelectStartup(true);
                impl_->fsm.ForceSwitch(StateName::HOME, "operator requested seat return");
                current = impl_->fsm.CurrentState();
                if (current == StateName::HOME) impl_->return_from_suspended = !was_seated;
                else impl_->SelectStartup(was_seated);
            }
        }
    } else {
        impl_->seat_still_s = 0;
    }
    const int requested_key = impl_->command.key;
    if (impl_->startup_prepare_pending) {
        if (impl_->fault.latched || requested_key != 0) {
            impl_->startup_prepare_pending = false;
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "automatic preparation cancelled by fault or operator request", false);
        } else if (impl_->sensor_received) {
            if (current == StateName::POWER_OFF) {
                impl_->fsm.ForceSwitch(StateName::HOME, "configured fixed-base startup preparation");
            } else if (current == StateName::HOME) {
                impl_->command.key = 2;
            } else if (current == StateName::ZERO) {
                impl_->command.key = 3;
            } else if (current == StateName::TRAJECTORY) {
                impl_->startup_prepare_pending = false;
                runtime_logging::Log(runtime_logging::Level::kInfo,
                    "fixed-base preparation complete; waiting for an action request", false);
            }
        }
    }
    if (current != StateName::ZERO) {
        impl_->environment_block_reported = false;
    } else if (impl_->has_rl && impl_->command.key == 3) {
        // The default policy, or a driver backend started after the selection,
        // can leave a policy selected that this environment does not enable.
        for (const auto *policy : {&impl_->active_policy, &impl_->pending_policy, &impl_->action_owner}) {
            if (policy->empty() || impl_->PolicyEnabled(*policy)) continue;
            impl_->command.key = 0;
            if (!impl_->environment_block_reported) {
                runtime_logging::Log(runtime_logging::Level::kWarning,
                    "RL entry blocked: " + impl_->EnvironmentDetail("policy " + *policy), false);
                impl_->environment_block_reported = true;
            }
            break;
        }
    }
    impl_->fsm.Step(control_dt, rl_dt);
    if (requested_key == 0) impl_->command.key = 0;

    const auto state_fault_after_step = impl_->fsm.CurrentFault();
    if (state_fault_after_step.active || state_fault_after_step.latched) {
        impl_->ObserveFault(state_fault_after_step);
        impl_->ResolveObservedFaults();
        const StateName state = impl_->fsm.CurrentState();
        if (state != StateName::POWER_OFF && state != StateName::SAFETY) {
            impl_->fsm.ForceSwitch(StateName::SAFETY,
                std::string("state fault: ") +
                    robot_base::FaultSourceName(impl_->fault.source) + "/" +
                    robot_base::FaultCodeName(impl_->fault.code));
        }
    }

    // 前置策略链调度：仅在 RL 状态累计时长，到期后设置 pending_policy = final_target
    StateName cur = impl_->fsm.CurrentState();
    // Borrow seated HOME/ZERO until the return reaches a stable hold. Only
    // swap back after HOME has exited, never while it owns the control output.
    if (impl_->return_from_suspended) {
        if (cur == StateName::POWER_OFF || cur == StateName::DAMP || cur == StateName::SAFETY) {
            impl_->SelectStartup(false);
            impl_->return_from_suspended = false;
        } else if (cur == StateName::HOME && impl_->fsm.CurrentInteractionStatus().progress >= 1) {
            impl_->return_from_suspended = false;
        }
    }
    if (cur == StateName::RL && !impl_->action_owner.empty() &&
        impl_->active_policy == impl_->action_target && !impl_->action_returning) {
        impl_->policy_action_status.progress = impl_->fsm.CurrentInteractionStatus().progress;
    }
    if (impl_->prev_fsm_state != cur) {
        impl_->adjusting_seat = cur == StateName::DAMP && current == StateName::POWER_OFF &&
            impl_->seated_startup && impl_->SeatEnabled();
        impl_->blocked_action_sequence = 0;
        impl_->blocked_action.clear();
        impl_->blocked_planner_sequence = 0;
    }
    if (impl_->prev_fsm_state == StateName::RL && cur != StateName::RL) {
        impl_->policy_runtime_ready = false;
        impl_->policy_prepare_failed = false;
        impl_->policy_prepare_block_reported = false;
        if (!impl_->action_owner.empty()) {
            impl_->pending_policy = impl_->action_owner;
            impl_->hot_switch_requested = false;
            impl_->FinishPolicyAction(true);
        }
    }
    if (impl_->waiting_prerequisite && cur == StateName::RL &&
        impl_->RequestedPolicyReady()) {
        auto it = impl_->prerequisite_map.find(impl_->final_target_policy);
        if (it != impl_->prerequisite_map.end() && impl_->active_policy == it->second.policy)
            impl_->prerequisite_timer += control_dt;
        if (it != impl_->prerequisite_map.end() &&
            impl_->prerequisite_timer >= it->second.duration) {
            std::cout << "[BehaviorManager] 前置策略 " << impl_->active_policy << " 运行 "
                    << impl_->prerequisite_timer << "s 完成，自动切换至目标策略 "
                    << impl_->final_target_policy << std::endl;
            runtime_logging::Log(runtime_logging::Level::kInfo,
                "prerequisite policy completed: " + impl_->active_policy +
                    " -> " + impl_->final_target_policy,
                false);
            impl_->pending_policy = impl_->final_target_policy;
            impl_->final_target_policy.clear();
            impl_->waiting_prerequisite = false;
            impl_->hot_switch_requested = true;
            impl_->switch_started_s = MonotonicTimeSeconds();
        }
    }
    if (cur == StateName::RL && !impl_->waiting_prerequisite &&
        impl_->RequestedPolicyReady() && !impl_->hot_switch_requested &&
        !impl_->return_attempted && impl_->fsm.PolicyFinished()) {
        const auto target = impl_->return_policies.find(impl_->active_policy);
        if (!impl_->action_owner.empty() && impl_->active_policy != impl_->action_owner) {
            impl_->return_attempted = true;
            impl_->action_returning = true;
            impl_->policy_action_status.phase = robot_base::InteractionStatus::Phase::BLEND_OUT;
            impl_->StartActionHandoff(impl_->action_owner);
        } else if (target != impl_->return_policies.end() && !target->second.empty()) {
            impl_->return_attempted = true;
            impl_->pending_policy = target->second;
            impl_->hot_switch_requested = true;
            impl_->switch_started_s = MonotonicTimeSeconds();
        }
    }
    // RL → POWER_OFF 边沿：用户中途按 ESC 退回 POWER_OFF，取消前置链调度
    if (impl_->waiting_prerequisite &&
        impl_->prev_fsm_state == StateName::RL && cur == StateName::POWER_OFF) {
        std::cout << "[BehaviorManager] RL → POWER_OFF，取消前置链调度" << std::endl;
        runtime_logging::Log(runtime_logging::Level::kWarning,
            "prerequisite policy chain cancelled by RL -> POWER_OFF", false);
        impl_->final_target_policy.clear();
        impl_->waiting_prerequisite = false;
        impl_->prerequisite_timer = 0.0;
    }
    impl_->UpdateDriverTask(control_dt);
    impl_->prev_fsm_state = cur;
}

void BehaviorManagerClass::SetSensorData(const robot_base::RobotData &data) {
    impl_->sensor = data;
    impl_->sensor_received = true;
    if (impl_->seat) impl_->seat_feedback.Observe(data.time, runtime_timing::Clock::now());
}

void BehaviorManagerClass::SetSensorFault(const robot_base::FaultStatus &fault) {
    impl_->sensor_fault = fault;
    if (fault.active) impl_->seat_feedback.Reset();
}

void BehaviorManagerClass::SetCommand(const robot_base::Command &cmd) {
    SetCommand(cmd, true);
}

void BehaviorManagerClass::ObserveSeatRelease(uint32_t sequence) {
    if (!sequence || sequence == impl_->last_seat_request || impl_->ConsumeSeatRequest(sequence))
        impl_->seat_release_required = false;
}

void BehaviorManagerClass::SetCommand(const robot_base::Command &cmd, bool hmi_connected) {
    // Neither another key nor a locally synthesized timeout is a release.
    if (hmi_connected && cmd.key == 0) ObserveSeatRelease(cmd.seat_request_sequence);
    impl_->command = cmd;
    if (impl_->motion_rearm_sequence != 0 && cmd.motion_rearm_sequence == impl_->motion_rearm_sequence &&
        cmd.key == 0 && cmd.switch_policy.empty() && cmd.vx == 0 && cmd.vy == 0 && cmd.wz == 0 &&
        impl_->fsm.CurrentState() == StateName::RL && !impl_->fault.latched)
        impl_->motion_rearm_sequence = 0;
    impl_->HandleDriverTaskRequest();
    impl_->BlockUnavailableAction();
    impl_->BlockUnhandledPlannerRequest();
    impl_->HandlePolicyAction(impl_->command.interaction);
    // switch_policy 边沿检测：control_runtime 每帧把缓存 cmd 重复喂入，必须只在变化时响应
    const bool edge = cmd.switch_policy != impl_->prev_switch_policy ||
        cmd.policy_request_sequence != impl_->prev_policy_request_sequence;
    impl_->prev_switch_policy = cmd.switch_policy;
    impl_->prev_policy_request_sequence = cmd.policy_request_sequence;
    if (!edge || cmd.switch_policy.empty()) {
        return;
    }
    // ZERO/HOME keep their selected policy; RL handoff requires an explicit compatible group.
    using Phase = robot_base::PolicySwitchStatus::Phase;
    impl_->policy_switch_status = {
        cmd.policy_request_sequence, Phase::PREPARING, cmd.switch_policy, {}};
    StateName cur = impl_->fsm.CurrentState();
    const bool hot = cur == StateName::RL && impl_->SameSwitchGroup(cmd.switch_policy);
    if (!impl_->selectable_policies.count(cmd.switch_policy) ||
        cmd.key != 0 || !impl_->has_rl || impl_->fault.latched ||
        (cur != StateName::POWER_OFF && cur != StateName::DAMP && !hot)) {
        impl_->policy_switch_status.phase = Phase::REJECTED;
        impl_->policy_switch_status.detail =
            "policy not selectable here; running switches require a common switch_group";
        return;
    }
    if (impl_->driver_task.Running()) {
        impl_->policy_switch_status.phase = Phase::REJECTED;
        impl_->policy_switch_status.detail = "action " + impl_->driver_task.Action() + " is running; cancel it first";
        return;
    }
    if (!impl_->PolicyEnabled(cmd.switch_policy)) {
        impl_->policy_switch_status.phase = Phase::REJECTED;
        impl_->policy_switch_status.detail = impl_->EnvironmentDetail("policy " + cmd.switch_policy);
        return;
    }
    impl_->hot_switch_requested = hot;
    impl_->switch_started_s = MonotonicTimeSeconds();
    if (cmd.switch_policy == impl_->active_policy && impl_->policy_runtime_ready) {
        impl_->hot_switch_requested = false;
        impl_->pending_policy = impl_->active_policy;
        impl_->final_target_policy.clear();
        impl_->waiting_prerequisite = false;
        impl_->policy_switch_status.phase = Phase::READY;
        if (impl_->active_policy == impl_->action_owner) impl_->FinishPolicyAction(true);
        return;
    }
    const std::string &target = cmd.switch_policy;
    auto it = impl_->prerequisite_map.find(target);
    if (it != impl_->prerequisite_map.end()) {
        if (hot && !impl_->SameSwitchGroup(it->second.policy)) {
            impl_->hot_switch_requested = false;
            impl_->policy_switch_status.phase = Phase::REJECTED;
            impl_->policy_switch_status.detail = "prerequisite is outside the running switch_group";
            return;
        }
        // 命中前置链：先切前置策略，记录最终目标，等 RL 跑满 duration 后自动切换
        impl_->final_target_policy = target;
        impl_->pending_policy = it->second.policy;
        impl_->prerequisite_timer = 0.0;
        impl_->waiting_prerequisite = true;
        std::cout << "[BehaviorManager] 策略链调度: " << it->second.policy << " ("
                << it->second.duration << "s) → " << target << std::endl;
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "policy chain scheduled: " + it->second.policy + " -> " + target,
            false);
    } else {
        // 无前置链：直接切目标策略，并清除可能残留的前置链状态
        impl_->pending_policy = target;
        impl_->final_target_policy.clear();
        impl_->waiting_prerequisite = false;
        impl_->prerequisite_timer = 0.0;
    }
    impl_->policy_prepare_failed = false;
    impl_->policy_prepare_block_reported = false;
}

void BehaviorManagerClass::AcknowledgeFault(uint64_t sequence) {
    if (sequence == 0) {
        impl_->previous_fault_ack_sequence = 0;
        return;
    }
    const bool can_acknowledge = impl_->fault.latched &&
        impl_->fsm.CurrentState() == StateName::POWER_OFF &&
        !impl_->fault.active && !impl_->sensor_fault.active;
    if (!can_acknowledge || sequence == impl_->previous_fault_ack_sequence) return;

    impl_->previous_fault_ack_sequence = sequence;
    impl_->AcknowledgeFault(sequence);
}

const ControlOutput &BehaviorManagerClass::GetOutput() const {
    return impl_->output;
}

StateName BehaviorManagerClass::CurrentState() const {
    return impl_->fsm.CurrentState();
}

bool BehaviorManagerClass::IsZeroReady() const {
    return impl_->fsm.ReadyForRl();
}

std::string BehaviorManagerClass::CurrentPolicyName() const {
    return impl_->active_policy;
}

std::string BehaviorManagerClass::CurrentPolicySelectionName() const {
    return impl_->action_owner.empty() ? impl_->active_policy : impl_->action_owner;
}

robot_base::PolicySwitchStatus BehaviorManagerClass::CurrentPolicySwitchStatus() const {
    auto status = impl_->policy_switch_status;
    if (impl_->input_warning || impl_->motion_rearm_sequence != 0) {
        // Preserve the result of any concurrent explicit policy request.
        using Phase = robot_base::PolicySwitchStatus::Phase;
        if (status.phase == Phase::IDLE) {
            status.phase = Phase::READY;
            status.policy = impl_->active_policy;
        }
        if (impl_->motion_rearm_sequence != 0)
            status.detail.insert(0, robot_base::kMotionRearmPrefix + std::to_string(impl_->motion_rearm_sequence) + "] ");
        if (impl_->input_warning) status.detail.insert(0, robot_base::kWaitingForPolicyInput);
    }
    return status;
}

std::array<float, 3> BehaviorManagerClass::CurrentVelocity() const {
    if (impl_->fsm.CurrentState() != StateName::RL) return {};
    return {impl_->command.vx, impl_->command.vy, impl_->command.wz};
}

double BehaviorManagerClass::GetRlFreq() const {
    return impl_->rl_freq_hz.load(std::memory_order_relaxed);
}

robot_base::FaultStatus BehaviorManagerClass::CurrentFault() const {
    return impl_->fault;
}

robot_base::InteractionStatus
BehaviorManagerClass::CurrentInteractionStatus() const {
    return impl_->MergedInteractionStatus();
}

bool BehaviorManagerClass::SeatedStartup() const {
    return impl_->seated_startup;
}

bool BehaviorManagerClass::SeatReady() const {
    if (!impl_->SeatEnabled() || impl_->fault.latched || impl_->sensor_fault.active ||
        (impl_->sensor_fault.latched && !impl_->IsAcknowledgedSensorFault(impl_->sensor_fault)) ||
        !impl_->seat_feedback.HasValue() ||
        impl_->seat_feedback.Expired(runtime_timing::Clock::now(), impl_->seat_feedback_timeout_s) ||
        impl_->sensor.joint_pos.size() != impl_->zero_transition_config.joint_names.size()) return false;
    const auto mode = impl_->fsm.CurrentState();
    if (mode == StateName::RL) {
        // Only the seat simulation has a stool. On hardware the operator supplies it.
        return (impl_->seated_startup || impl_->sensor.environment == robot_base::RuntimeEnvironment::REAL) &&
            impl_->seat_still_s >= 0.4;
    }
    if (!impl_->seated_startup) return false;
    if (impl_->seat_release_required) return false;
    if (mode == StateName::POWER_OFF) {
        // Opted-in profiles defer the recovery posture check until HOME.
        return impl_->sensor_received &&
            (impl_->seat->damp_max_rear_pitch > 0 || SeatPosture::UprightForSeat(impl_->sensor)) &&
            !impl_->EvaluateSafetyMonitorFault(StateName::DAMP);
    }
    if (mode == StateName::ZERO) return impl_->fsm.ReadyForRl();
    if (impl_->active_policy != "stand" || !impl_->RequestedPolicyReady()) return false;
    if (mode == StateName::HOME) return impl_->fsm.CurrentInteractionStatus().progress >= 1 &&
        impl_->seat->Seated(impl_->sensor) && SeatPosture::Still(impl_->sensor);
    return mode == StateName::DAMP && impl_->seat->CanRecover(impl_->sensor) && SeatPosture::Still(impl_->sensor);
}

robot_base::PlannerStatus BehaviorManagerClass::CurrentPlannerStatus() const {
    return impl_->MergedPlannerStatus();
}

bool BehaviorManagerClass::IsRunning() const {
    return impl_->initialized;
}

}  // namespace behavior_manager
