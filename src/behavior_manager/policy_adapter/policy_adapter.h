/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file policy_adapter.h
 * @brief RL 策略输入协议适配器内部接口
 */

#ifndef POLICY_ADAPTER_H
#define POLICY_ADAPTER_H

#include <any>
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "motion_planner/planner_host.h"
#include "policy_adapter/sonic_applied_reference.h"
#include "rl_service.h"
#include "robot_base.h"

namespace behavior_manager {
namespace policy_adapter {

/**
 * @brief MJLab 参考动作输出合成配置
 */
struct ReferenceActionConfig {
    std::vector<int> joint_indices;
    double residual_scale = 0.0;
    double residual_clip = 1.0;

    bool Enabled() const { return !joint_indices.empty(); }
};

/**
 * @brief 一条外部关节轨迹及其控制权范围
 */
struct JointTrajectoryActionConfig {
    std::string name;
    std::string file;
    std::vector<int> joint_indices;
    double motion_fps = 50.0;
    double playback_speed = 1.0;
    bool hold_last_frame = false;
    double max_hold_duration = 0.0;  // Zero preserves indefinite hold until CANCEL.
    std::vector<double> kp;
    std::vector<double> kd;
};

/**
 * @brief RL 内部关节轨迹接管配置
 */
struct JointTrajectoryConfig {
    std::string applied_action_term;
    double blend_in_duration = 0.25;
    double blend_out_duration = 0.25;
    // Positive: enter from measured positions at this rad/s with full trajectory gains.
    double measured_entry_max_velocity = 0.0;
    bool linear_blend = false;
    std::vector<JointTrajectoryActionConfig> actions;

    bool Enabled() const { return !actions.empty(); }
};

/**
 * @brief 一条由策略完整跟踪的参考动作
 */
struct ReferenceMotionConfig {
    std::string name;
    std::string file;
    double motion_fps = 50.0;
    double playback_speed = 1.0;
    bool loop = false;
    double loop_pause = 0.0;
    // SuperMimic: return-to-standby duration; absent uses the catalog transition duration.
    std::optional<double> cancel_transition_duration;
    // BFM single-frame goals only. Zero holds the goal until cancellation.
    double hold_duration_s = 0.0;
};

/**
 * @brief 同一策略可选择的参考动作目录
 */
struct ReferenceMotionCatalogConfig {
    std::string default_action;
    double transition_duration = 0.25;
    std::vector<ReferenceMotionConfig> actions;

    bool Enabled() const { return !actions.empty(); }
};

/** @brief 单个策略的适配器配置，由机型 YAML 提供参数。 */
struct Config {
    std::any extension;  ///< 私有配置，由同一注册项读取和消费。
    std::string type;
    std::string reference_file;
    double motion_fps = 50.0;
    double playback_speed = 1.0;
    bool loop = false;
    double loop_pause = 0.0;
    bool manual_start = false;

    int anchor_body_index = -1;
    std::vector<int> anchor_waist_joint_indices;
    bool anchor_yaw_align = true;
    bool anchor_xy_align = false;

    int future_frames = 0;
    int future_step = 1;
    std::vector<int> future_steps;

    ReferenceActionConfig reference_action;
    JointTrajectoryConfig joint_trajectory;
    ReferenceMotionCatalogConfig reference_motion_catalog;
    // policy_adapter.planners：跟踪策略可选用的参考动作规划器，待命参考由 catalog 提供。
    motion_planner::HostConfig planners;
    // robot_base.auxiliary_joints：规划器的发布带附属关节目标时，由适配器逐步给出。
    robot_base::AuxiliaryJoints auxiliary_joints;

    struct EncoderConfig {
        std::string model_path;
        std::string observation_term = "sonic_latent";
        int latent_dim = 64;
        /// 参考编码输入的排布，对应上游发布的两种 encoder：release（根部朝向相对机身）
        /// 或 v1_1（根部朝向相对机器人航向，不含根部高度）。只用于 SONIC。
        std::string layout = "release";
        /// 隐变量空间的标识，只用于 SONIC。配置后策略才接受规划器发布的隐变量段，且只接受同一标识。
        std::string latent_space;
        rl_policy::InferenceRuntimeConfig runtime;

        bool Enabled() const { return !model_path.empty(); }
    } encoder;

    // 执行端接管上肢时使用，只用于 SONIC，且只接受仿真后端。
    SonicAppliedReferenceConfig applied_reference;

    struct BfmZeroConfig {
        struct StraightTracking {
            std::array<int, 2> hip_pitch, knee, hip_yaw;  // Left, right in robot order.
        };
        std::optional<StraightTracking> straight_tracking;
        std::optional<size_t> velocity_smoothing_joint;
        std::optional<std::array<double, 2>> sim_only_action_limits;
        std::set<std::string> sim_only_actions;
        double recovery_timeout_s = 0;
        std::string latent_term, previous_action_term;
        std::string skeleton;
        int frames = 0, window = 0;
        double action_multiplier = 0;
        double handoff_max_tilt = 0, handoff_max_gyro = 0, handoff_settle_s = 0;
    } bfm_zero;

    // Used for a stationary goal when reference_file is not configured.
    struct SupermimicConfig {
        double reference_height = 0.0;
    } supermimic;

    struct HistoryActorConfig {
        struct Motion {
            std::string name;
            std::string model_path;
            std::string file;
            bool root_pose = false;  // CSV: latent + xyz + quaternion(wxyz).
            std::string standby_file;
            double start_time = 0.0;
            double end_time = -1.0;  // Exclusive; -1 reads through the final CSV frame.
            bool mask_root_position = false;
        };
        std::string command_type;
        std::string observation_term;
        std::string command_input;
        int history_frames = 0;
        double dt = 0.02;
        double gyro_scale = 0.2;
        double velocity_scale = 0.05;
        double observation_clip = 100.0;
        double gait_frequency = 2.0;
        double frequency_center = 2.0;
        double stance_ratio = 0.5;
        double command_scale = 0.2;
        double command_filter_alpha = 1.0;
        double stand_threshold = 0.1;
        double transition_duration = 0.5;
        double root_position_error_clip = 1.0;
        std::vector<Motion> motions;  // First entry is the stationary default.
    } history_actor;

    // A paired locomotion controller shares one observation/action history.
    struct StanceMotionConfig {
        std::string motion_model_path;
        std::string run_model_path;
        bool gravity_observation = false;
        bool scaled_action_history = true;
        std::string observation_term;
        std::string command_input;
        std::string history_input;
        int history_frames = 10;
        std::array<double, 3> command_up = {};
        std::array<double, 3> command_down = {};
        std::array<double, 3> stand_threshold = {};
        std::array<double, 3> stance_command = {};
        std::array<double, 2> forward_threshold = {};
        double turn_scale = 1.0;
        std::string orientation_frame = "world";
        bool transpose_rotation = false;
        std::vector<int> interaction_joint_indices;
        std::vector<double> interaction_neutral_positions;
        int interaction_release_frames = 0;
    } stance_motion;

    struct InstinctConfig {
        std::vector<float> signs;
        std::vector<int> waist, knees;
        std::vector<double> waist_offset;
        double tilt = 0, knee = 0, height = 0, gyro = 0, settle = 0, timeout = 0;
    } instinct;

    struct PerceptiveConfig {
        std::string config_path, adapter_base, robot_dir, stream, endpoint, clock;
        double timeout_s = 0, dt = 0;
    } perceptive;
    bool HasPerception() const { return !perceptive.stream.empty(); }
    bool Enabled() const { return !type.empty() || HasPerception(); }
};

/** @brief Resolve a menu reference inside the robot directory, including existing symlinks. */
std::string ResolveActionReference(const std::string &robot_dir, const std::string &file);

/**
 * @brief 从机型 YAML 加载指定策略的 policy_adapter 配置
 */
Config LoadConfig(const std::string &yaml_path,
    const std::string &policy_name,
    const std::string &robot_dir);

/**
 * @brief StateRL 使用的策略适配器内部接口
 */
class PolicyAdapter {
public:
    virtual ~PolicyAdapter() = default;

    /** @brief 每次进入 RL 状态时重置参考时间轴和模型侧状态 */
    virtual void Reset(const robot_base::RobotData &robot) = 0;
    /** @brief Initialize from SDK-order applied joint targets during an RL handoff. */
    virtual void ResetForHandoff(const robot_base::RobotData &robot,
                                const std::vector<double> &targets) {
        (void)targets;
        Reset(robot);
    }
    virtual std::string EntryError(const robot_base::RobotData &) const { return {}; }
    virtual std::string PrepareEntry(const robot_base::RobotData &sensor) { return EntryError(sensor); }
    virtual void EnableHeldInput() {}
    virtual robot_base::PolicyInputStatus InputStatus() const { return {}; }
    // Inference thread only. Published together with the action, never read from a pending request.
    virtual std::optional<std::array<double, 2>> SimulationActionLimits() const { return std::nullopt; }

    /** @brief Select a preloaded executor without leaving RL or resetting history. */
    virtual rl_policy::PolicyExecutor &SelectExecutor(
        const std::array<double, 3> &command, rl_policy::PolicyExecutor &primary) {
        (void)command;
        return primary;
    }

    /** @brief Interrupt inference owned by this adapter before joining its thread. */
    virtual void RequestInferenceTermination() {}

    /** @brief Label of the selected internal model for inference diagnostics. */
    virtual std::string ActiveModelName() const { return {}; }

    /** @brief Ready for a running handoff once stationary and without an active action. */
    virtual bool ReadyForPolicySwitch() const { return false; }

    /** @brief Finish the current reference cycle instead of starting another one. */
    virtual void PreparePolicySwitch(bool requested, double elapsed_s) {
        (void)requested;
        (void)elapsed_s;
    }

    /** @brief Whether cancellation may hand control back to the standby policy now. */
    virtual bool CanCancelPlayback() const { return true; }
    /** @brief A finite reference has reached its end; continuous policies return false. */
    virtual bool PlaybackFinished() const { return false; }

    /** @brief 推理前根据机器人状态和参考数据注入自定义模型输入 */
    virtual void PrepareInputs(const robot_base::RobotData &robot,
        double elapsed_s,
        rl_policy::PolicyExecutor &policy) = 0;

    /** @brief Filter the inference copy once before current and history terms are assembled. */
    virtual void FilterObservationVelocity(double, double, std::vector<double> &) {}

    /** @brief Hide the motion of joints that the policy does not drive from its observation. */
    virtual void MaskObservation(std::vector<double> & /*position*/, std::vector<double> & /*velocity*/) const {}

    /**
     * @brief 推理后按策略协议处理 action 副本
     *
     * 适配器可以保存模型输出供下一帧使用，也可以改写送往通用关节目标映射的
     * action。PolicyExecutor 内部状态不受改写影响。
     */
    virtual void OnAction(std::vector<double> &) {}

    /** @brief Current external takeover weight, evaluated before building observations. */
    virtual double InteractionWeight() const { return 0.0; }

    /** @brief Overlay gains for this action sample; called on the inference thread. */
    virtual void ApplyJointGains(std::vector<double> &kp, std::vector<double> &kd) const {
        (void)kp;
        (void)kd;
    }

    /**
     * @brief 本步的附属关节目标位置 (rad)，顺序同 robot_base.auxiliary_joints.names
     *
     * 在推理线程、PrepareInputs 之后调用。返回空指针表示适配器当前不给附属关节下发
     * 目标，driver 保持已有目标。返回的数组在下一次 PrepareInputs 之前有效。
     */
    virtual const std::vector<double> *AuxiliaryTargets() const { return nullptr; }

    /** @brief 开始手动参考时间轴；重复请求不会重新计时。 */
    virtual bool StartPlayback(double) { return false; }

    /** @brief 接收一次带序号的交互动作请求 */
    virtual void HandleInteractionRequest(
        const robot_base::InteractionRequest &request,
        double elapsed_s) {
        (void)request;
        (void)elapsed_s;
    }

    /** @brief 返回最近一次交互动作执行状态 */
    virtual robot_base::InteractionStatus GetInteractionStatus() const {
        return {};
    }

    /** @brief 接收最近一次规划器启停请求；在随后的 PrepareInputs 中处理 */
    virtual void HandlePlannerRequest(const robot_base::PlannerRequest &request) {
        (void)request;
    }

    /** @brief 规划器状态；适配器未配置规划器时为空指针。只在推理线程读取 */
    virtual const robot_base::PlannerStatus *PlannerStatus() const { return nullptr; }

    /** @brief 推理线程已停止；在控制线程或后台回收线程调用，不得阻塞 */
    virtual void OnInferenceStopped() {}

    /** @brief 适配器类型，用于日志 */
    virtual const char *Type() const = 0;
};

struct AdapterType {
    using Factory = std::function<std::unique_ptr<PolicyAdapter>(
        const Config &, const rl_policy::PolicyExecutorConfig &)>;
    using Loader = std::function<void(const robot_base::YamlFile &, const std::string &base,
        const std::string &robot_dir, Config &config)>;
    enum class Settings { Common, Legacy };
    Factory create;
    Loader load = {};  // Optional private settings, independent of planner support.
    bool supports_planners = true;
    Settings settings = Settings::Common;
};

void RegisterAdapter(const std::string &name, AdapterType type);
const AdapterType *FindAdapter(const std::string &name);

/**
 * @brief 根据 YAML type 创建适配器
 */
std::unique_ptr<PolicyAdapter> Create(
    const Config &config,
    const rl_policy::PolicyExecutorConfig &policy_config);

}  // namespace policy_adapter
}  // namespace behavior_manager

#endif  // POLICY_ADAPTER_H
