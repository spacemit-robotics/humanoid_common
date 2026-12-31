/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file robot_base.h
 * @brief 机器人基础状态定义（所有模块共用）
 *
 * 提供统一的机器人状态数据结构和工具函数。
 * simulation、hardware、behavior_manager、application 等模块都使用此结构。
 */
#ifndef ROBOT_BASE_H
#define ROBOT_BASE_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace robot_base {

/** @brief Runtime fault origin shared by driver, control and HMI. */
enum class FaultSource : uint8_t {
    NONE = 0,
    TRANSPORT = 1,
    DRIVER = 2,
    WHOLE_BODY = 3,
    MOTOR = 4,
    IMU = 5,
    CONTROL = 6,
    POLICY = 7,
    SAFETY_MONITOR = 8,
};

/** @brief Machine-independent fault category. native_code keeps component detail. */
enum class FaultCode : int16_t {
    NONE = 0,
    STATE_TIMEOUT = 1,
    FEEDBACK_TIMEOUT = 2,
    DEVICE_ERROR = 3,
    COMMAND_REJECTED = 4,
    COMMAND_TIMEOUT = 5,
    INFERENCE_TIMEOUT = 6,
    INVALID_DATA = 7,
    LIMIT_EXCEEDED = 8,
    INTERNAL_ERROR = 9,
};

/**
 * @brief Structured runtime fault propagated across process boundaries.
 *
 * active describes the current condition. latched remains set until the operator
 * acknowledges the fault from POWER_OFF after the active condition has cleared.
 */
struct FaultStatus {
    bool active = false;
    bool latched = false;
    FaultSource source = FaultSource::NONE;
    FaultCode code = FaultCode::NONE;
    int32_t native_code = 0;
    uint64_t sequence = 0;
    double timestamp_s = 0.0;
    std::string detail;
};

constexpr bool IsValidFaultSource(FaultSource source) {
    return source >= FaultSource::NONE && source <= FaultSource::SAFETY_MONITOR;
}

constexpr bool IsValidFaultCode(FaultCode code) {
    return code >= FaultCode::NONE && code <= FaultCode::INTERNAL_ERROR;
}

const char *FaultSourceName(FaultSource source);
const char *FaultCodeName(FaultCode code);

/**
 * @brief 驱动后端所处的运行环境
 *
 * 由 driver 按实际启用的后端填入 RobotData，control 和 HMI 据此判断
 * 策略、动作和规划器在当前环境是否可用。
 */
enum class RuntimeEnvironment : uint8_t {
    UNKNOWN = 0,     ///< 尚未收到 driver 状态
    SIMULATION = 1,  ///< 仿真后端
    REAL = 2,        ///< 实机硬件后端
};

constexpr bool IsValidRuntimeEnvironment(RuntimeEnvironment environment) {
    return environment >= RuntimeEnvironment::UNKNOWN &&
        environment <= RuntimeEnvironment::REAL;
}

/** @brief YAML 和界面使用的环境名：unknown / sim / real。 */
const char *RuntimeEnvironmentName(RuntimeEnvironment environment);

/**
 * @brief YAML 配置读取入口
 *
 * 封装 yaml 文件加载与按路径读取能力，供各模块统一读取配置。
 * 路径使用 "." 分隔层级，序列下标使用 "[i]"，例如：
 * - "rl_policy.onnx_infer.default_policy"
 * - "rl_policy.onnx_infer.policies.motion.observation.segments[0].terms"
 */
class YamlFile {
public:
    /**
     * @brief 加载 YAML 文件
     * @param yaml_path YAML 文件路径（相对路径会转绝对路径）
     * @return 已加载的 YamlFile
     * @throws std::runtime_error 文件不存在或解析失败时抛出异常
     */
    static YamlFile Load(const std::string &yaml_path);
    bool Contains(const std::string &path) const;

    /**
     * @brief 读取指定类型的配置
     * @tparam T 配置数据类型，支持以下类型：
     *           int, double, bool, std::string,
     *           std::vector<int>, std::vector<double>, std::vector<std::string>
     * @param path 配置路径，使用 "." 分隔层级，"[i]" 访问序列元素
     *             例如："robot_base.num_dof"、"policies.motion.obs[0].terms"
     * @return 路径存在且类型匹配时返回 std::optional<T>，否则返回 std::nullopt
     */
    template <typename T>
    std::optional<T> Read(const std::string &path) const;

    /**
     * @brief 基于 YAML 文件所在目录获取绝对路径
     * @param path 相对路径或绝对路径
     */
    std::string ToAbsPath(const std::string &path) const;

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
    std::string yaml_path_;
    std::string yaml_dir_;
};

/**
 * @brief 一个配置项可用的运行环境集合
 *
 * 对应 YAML 的 enabled_in 列表，取值 sim / real；缺省表示所有环境可用。
 */
struct EnvironmentSet {
    bool simulation = true;
    bool real = true;

    /** @brief 读取 path 处的 enabled_in 列表；空列表或未知取值抛出异常。 */
    static EnvironmentSet FromYaml(const YamlFile &yaml_file, const std::string &path);

    /** @brief 环境未知时只放行不受限的配置项。 */
    constexpr bool Allows(RuntimeEnvironment environment) const {
        return environment == RuntimeEnvironment::SIMULATION ? simulation
            : environment == RuntimeEnvironment::REAL ? real
            : simulation && real;
    }

    /** @brief other 可用的环境中本项也都可用。 */
    constexpr bool Covers(const EnvironmentSet &other) const {
        return (simulation || !other.simulation) && (real || !other.real);
    }
};

/** @brief 状态和命令可携带的附属关节数量上限。 */
constexpr std::size_t kMaxAuxiliaryJoints = 32;

/**
 * @brief 附属关节：身体 num_dof 个关节之外、不由全身策略输出的关节（灵巧手、夹爪等）
 *
 * 对应 YAML 的 robot_base.auxiliary_joints。names 的顺序即 RobotData::aux_joint_pos 和
 * ControlCmd::aux_target_pos 的顺序。未配置时各数组为空。
 */
struct AuxiliaryJoints {
    std::vector<std::string> names;
    std::vector<double> default_pos;  ///< 默认位置 (rad)；未配置时为零
    std::vector<double> kp;           ///< 位置增益
    std::vector<double> kd;           ///< 阻尼增益
    std::vector<double> lower;        ///< 目标下限 (rad)；与 upper 同时配置或同时省略
    std::vector<double> upper;        ///< 目标上限 (rad)

    bool Empty() const { return names.empty(); }
    std::size_t Count() const { return names.size(); }

    /** @brief 读取 robot_base.auxiliary_joints；数组大小不一致或取值非法时抛出异常。 */
    static AuxiliaryJoints FromYaml(const YamlFile &yaml_file);
};

/**
 * @brief RL 或 TRAJECTORY 状态的交互动作请求
 */
struct InteractionRequest {
    enum class Operation : uint8_t {
        NONE = 0,
        START = 1,
        CANCEL = 2,
    };

    uint64_t sequence = 0;  ///< 请求序号；Control 对相同序号只处理一次
    Operation operation = Operation::NONE;
    std::string action;     ///< START 对应的 YAML 动作名
};

/**
 * @brief RL 或 TRAJECTORY 状态的交互动作执行状态
 */
struct InteractionStatus {
    enum class Phase : uint8_t {
        IDLE = 0,
        BLEND_IN = 1,
        PLAYING = 2,
        HOLDING = 3,
        BLEND_OUT = 4,
        FINISHED = 5,
        REJECTED = 6,
    };

    uint64_t sequence = 0;  ///< 最近一次已处理请求的序号
    bool request_accepted = false;  ///< 最近一次请求是否被执行器接受
    Phase phase = Phase::IDLE;
    float progress = 0.0f;  ///< 播放进度 [0, 1]
    std::string action;
};

/**
 * @brief 机器人基础状态
 *
 * 统一的数据结构，用于在各模块间传递机器人状态。
 * 包含机器人物理状态和控制算法所需的所有输入数据。
 */
struct RobotData {
    // ==================== 基础信息 ====================
    std::string name;  // 机器人名称（如 "g1", "qinglong"）
    int num_dof = 0;   // 控制自由度数量
    // Optional measurement groups supplied by the active driver, never inferred from zero values.
    bool has_base_imu = false, has_acceleration = false, has_joint_effort = false;
    bool has_joint_feedback = false;

    // ==================== 基座状态 ====================
    std::array<double, 3> base_pos = {0, 0, 0};      // 世界坐标系位置 (m)
    std::array<double, 4> base_quat = {1, 0, 0, 0};  // 姿态四元数 (w, x, y, z)
    std::array<double, 6> base_vel = {0};            // 线速度+角速度 (m/s, rad/s)

    // ==================== IMU 数据（控制算法输入）====================
    std::array<double, 3> rpy = {0, 0, 0};           // 欧拉角 (roll, pitch, yaw) (rad)
    std::array<double, 3> gyro = {0, 0, 0};          // 角速度 (rad/s)
    std::array<double, 3> acceleration = {0, 0, 0};  // 线加速度 (m/s^2)

    // ==================== 关节状态 ====================
    std::vector<double> joint_pos;          // 关节位置 (rad)，大小 = num_dof
    std::vector<double> joint_vel;          // 关节速度 (rad/s)，大小 = num_dof
    std::vector<double> joint_torque;       // 关节力矩 (Nm)，大小 = num_dof
    std::vector<double> joint_temperature;  // 电机温度 (C)，大小 = num_dof
    std::vector<uint32_t> joint_error;      // 电机错误标志，大小 = num_dof

    // ==================== 附属关节状态 ====================
    // 顺序同 robot_base.auxiliary_joints.names；当前后端不提供附属关节时为空。
    std::vector<double> aux_joint_pos;      // 附属关节位置 (rad)
    std::vector<double> aux_joint_vel;      // 附属关节速度 (rad/s)

    // ==================== 外部关节接管 ====================
    // 执行端临时接管部分关节时按位置位，策略据此得知目标不再由自己下发。0 表示没有接管或已开始交还。
    // 交还时先清零，再把目标平滑过渡到策略的目标：过渡中的目标含有策略自己的输出，不能再作为它的参考。
    uint64_t external_joint_mask = 0;
    // 执行端下发的关节目标 (rad)，不是关节测量值；掩码非零时大小 = num_dof，否则为空。
    // 后端用位置偏移实现前馈力矩时，这里不含该偏移。偏移只抵消重力和负载，关节仍停在这里给出的目标处。
    std::vector<double> applied_target_pos;

    // ==================== 执行端任务 ====================
    // 对 ControlCmd::task 的应答，序号与请求一致；没有任务或后端不支持任务时为默认值。
    InteractionStatus task;
    std::string task_detail;  // 任务中止或拒绝的原因，仅用于日志

    // ==================== 时间戳 ====================
    double time = 0.0;  // 时间戳 (s)

    // ==================== 数据来源 ====================
    RuntimeEnvironment environment = RuntimeEnvironment::UNKNOWN;  // 提供该状态的后端环境
    uint32_t sim_goals = 0;  ///< 当前满足的场景条件，仅发给仿真操作台，不进入运控状态包

    // ==================== 工厂方法 ====================

    /**
     * @brief 从 YAML 文件创建状态结构
     * @param yaml_path YAML 配置文件路径
     * @return RobotBase 实例，num_dof 已设置，关节向量已初始化
     *
     * 只读取 YAML 中的 robot_base.num_dof 字段，用于初始化向量大小。
     *
     * @throws std::runtime_error 如果文件不存在或缺少必填字段
     */
    static RobotData FromYaml(const std::string &yaml_path);

    /**
     * @brief 从 num_dof 创建状态结构
     * @param num_dof 控制自由度数量
     * @return RobotData 实例，关节向量已初始化
     */
    static RobotData Create(int num_dof);

    /**
     * @brief 初始化关节向量大小（根据 num_dof）
     *
     * 内部方法，通常不需要手动调用。
     */
    void InitJointVectors();

    // ==================== 数据处理方法 ====================

    /**
     * @brief 从 base_quat 和 base_vel 更新 rpy 和 gyro
     *
     * 自动计算：
     *   - rpy: 从 base_quat（四元数）计算欧拉角
     *   - gyro: 从 base_vel[3:6] 提取角速度
     *
     * 通常在填充完 base_quat 和 base_vel 后调用。
     */
    void UpdateImuData();

    /**
     * @brief 重置状态到初始值（保持 num_dof 和 environment 不变）
     */
    void Reset();

    /**
     * @brief 验证状态数据有效性
     * @return true 如果状态数据有效（向量大小匹配 num_dof，附属关节位置与速度大小一致）
     */
    bool IsValid() const;
};

// ==================== 工具函数 ====================

/**
 * @brief 四元数转欧拉角 (roll, pitch, yaw)
 * @param quat 四元数 [w, x, y, z]
 * @param rpy 输出欧拉角 [roll, pitch, yaw] (rad)
 */
void QuatToRpy(const std::array<double, 4> &quat, std::array<double, 3> &rpy);

/**
 * @brief 欧拉角转四元数
 * @param rpy 欧拉角 [roll, pitch, yaw] (rad)
 * @param quat 输出四元数 [w, x, y, z]
 */
void RpyToQuat(const std::array<double, 3> &rpy, std::array<double, 4> &quat);

/**
 * @brief 四元数归一化
 * @param quat 四元数 [w, x, y, z]（会被修改）
 */
void NormalizeQuat(std::array<double, 4> &quat);

/** @brief PlannerRequest::argument 的最大字节数（不含结尾符） */
constexpr std::size_t kPlannerArgumentMaxLength = 255;

/**
 * @brief 参考动作规划器的启停请求
 *
 * 规划器为跟踪类策略提供参考动作，由机型 YAML 登记；请求只在 RL 状态内处理。
 */
struct PlannerRequest {
    enum class Operation : uint8_t {
        NONE = 0,
        START = 1,
        STOP = 2,
    };

    uint64_t sequence = 0;  ///< 请求序号；Control 对相同序号只处理一次
    Operation operation = Operation::NONE;
    std::string planner;    ///< START 对应的 YAML 规划器名
    std::string argument;   ///< START 附带的任务描述（如离线生成使用的文本），可为空

    void ClearOperation() {
        operation = Operation::NONE;
        planner.clear();
        argument.clear();
    }
    void StopAfter(uint64_t observed) {
        ClearOperation();
        sequence = (sequence > observed ? sequence : observed) + 1;
        if (!sequence) ++sequence;
        operation = Operation::STOP;
    }
};

/**
 * @brief 行为控制命令
 *
 * 统一的行为控制指令，用于 HMI → control → behavior_manager 全链路传递。
 */
constexpr int kCommandStartReference = 5;
constexpr int kCommandSuspendedStartup = 6;
constexpr int kCommandSeatedStartup = 7;
constexpr int kCommandSitDown = 8;

struct Command {
    int key = 0;  ///< 按键指令（1-4/-1 切换状态，5 开始手动参考动作，6/7 选择启动方式，8 坐下）
    float vx = 0.0f;            ///< 前进速度 (m/s)
    float vy = 0.0f;            ///< 横向速度 (m/s)
    float wz = 0.0f;            ///< 旋转角速度 (rad/s)
    std::string switch_policy;  ///< 策略切换请求，空字符串表示无切换
    uint64_t policy_request_sequence = 0;       ///< 策略请求序号；零保留旧调用方式
    InteractionRequest interaction;
    PlannerRequest planner;
    uint64_t motion_rearm_sequence = 0;  ///< Confirms neutral input for the reported velocity interlock.
    uint32_t seat_request_sequence = 0;  ///< 发起坐姿请求时的控制状态包序号；零键带回已结束请求的序号
};

/**
 * @brief 参考动作规划器的运行状态
 *
 * 规划器未接管参考时，跟踪策略使用自身的待命参考。
 */
struct PlannerStatus {
    enum class Phase : uint8_t {
        IDLE = 0,        ///< 未加载规划器
        LOADING = 1,     ///< 后台加载规划器
        WARMING = 2,     ///< 已加载，正在预热
        READY = 3,       ///< 已加载，未接管参考
        GENERATING = 4,  ///< 离线规划器正在生成参考动作
        RUNNING = 5,     ///< 跟踪策略使用规划器输出的参考
        STOPPING = 6,    ///< 正在交还参考并停止规划器
        FAILED = 7,      ///< 加载或规划失败，跟踪策略已回到待命参考
    };

    uint64_t sequence = 0;          ///< 最近一次已处理请求的序号
    bool request_accepted = false;  ///< 最近一次请求是否被接受
    Phase phase = Phase::IDLE;
    std::string planner;            ///< 当前或最近一次请求的规划器
    /// LOADING / WARMING / GENERATING：准备进度 [0, 1]，0 表示无法估计；
    /// RUNNING：有限长度参考的播放进度 [0, 1]
    float progress = 0.0f;
    uint32_t plan_count = 0;        ///< 本次启动后完成的规划次数
    float plan_rate_hz = 0.0f;      ///< 最近的规划频率 (Hz)
    float last_plan_ms = 0.0f;      ///< 最近一次规划耗时 (ms)
    float reference_remaining_s = 0.0f;  ///< 已发布参考的剩余时长 (s)
    std::string detail;             ///< 请求被拒绝或运行失败的原因；传输时可能截断
};

/**
 * @brief 控制模式（通用语义，独立于 behavior_manager FSM）
 *
 * 由 control 端在每帧 ControlCmd 中告知 driver 当前的整体控制语义，便于 driver
 * 据此调整自身行为（mujoco 悬挂、实机故障阈值/恢复策略、日志/遥测打点等）。
 */
enum class ControlMode : int8_t {
    POWER_OFF = 0,  ///< 完全失力
    DAMP = 1,       ///< 阻尼保持
    ZERO = 2,       ///< PD 锁位（回零或保持训练初始位）
    RL = 3,         ///< RL 策略动态控制
    SAFETY = 4,     ///< 安全保护
    HOME = 5,       ///< 机型默认姿态复位
    TRAJECTORY = 6  ///< 独立关节轨迹动作控制
};

// Advisory prefixes in the existing v8 policy status detail field.
constexpr char kWaitingForPolicyInput[] = "[input delayed] ";
constexpr char kMotionRearmPrefix[] = "[motion rearm=";

struct PolicyInputStatus {
    float frame_age_s = 0;
    float history_delay_s = 0;  ///< Zero while all temporal samples are usable.
};

/** @brief 策略切换请求的结果；失败不作为整机故障锁存。 */
struct PolicySwitchStatus {
    enum class Phase : uint8_t {
        IDLE = 0,
        PREPARING = 1,
        READY = 2,
        FAILED = 3,
        REJECTED = 4,
    };

    uint64_t sequence = 0;  ///< 对应 Command::policy_request_sequence
    Phase phase = Phase::IDLE;
    std::string policy;    ///< 请求的策略；有前置链时可不同于 active_policy
    std::string detail;    ///< 失败原因；传输时可能截断，完整信息写入 Control 日志
};

/** @brief Bounded read-only driver feedback on a separate telemetry channel. */
struct RobotFeedback {
    static constexpr std::size_t kMaxJoints = 64;
    bool has_base_imu = false, has_acceleration = false, has_joint_effort = false;
    bool available = false;
    bool fresh = false;
    uint64_t stream_id = 0;
    uint32_t packet_sequence = 0;
    uint64_t sequence = 0;
    int num_dof = 0;
    uint32_t sim_goals = 0;
    double source_time_s = 0.0;  ///< Original driver clock, not Unix time.
    double received_at_unix_s = 0.0;  ///< Driver receipt time on the system clock.
    double age_s = 0.0;
    std::array<double, kMaxJoints> joint_pos{};
    std::array<double, kMaxJoints> joint_vel{};
    std::array<double, kMaxJoints> joint_torque{};
    std::array<double, 4> orientation{1, 0, 0, 0};  ///< Base orientation, wxyz.
    std::array<double, 3> angular_velocity{};
    std::array<double, 3> acceleration{};
};

/**
 * @brief Control 运行状态回传
 *
 * 由 control_runtime 发布给 HMI。HMI 只把键盘操作作为请求发送，界面显示以
 * 该结构中的真实 FSM、实际生效策略和经过 control 限幅后的速度为准。
 */
struct ControlStatus {
    bool seated_startup = false;  ///< HOME/ZERO 当前执行坐姿流程
    bool seat_ready = false;      ///< 当前阶段允许坐姿上电、复位、起身或返座，不表示检测到凳子
    ControlMode mode = ControlMode::POWER_OFF;  ///< 当前真实 FSM 状态
    bool zero_ready = false;                    ///< ZERO 已完成，可请求进入 RL 或 TRAJECTORY
    bool hmi_connected = false;                 ///< Control 在超时内收到过 HMI 心跳
    float vx = 0.0f;                            ///< Control 实际采用的前进速度 (m/s)
    float vy = 0.0f;                            ///< Control 实际采用的横向速度 (m/s)
    float wz = 0.0f;                            ///< Control 实际采用的转向角速度 (rad/s)
    float rl_frequency_hz = 0.0f;               ///< RL 当前推理频率 (Hz)
    std::string active_policy;                  ///< 当前策略入口；目录内动作由 interaction 标识
    InteractionStatus interaction;              ///< RL 或 TRAJECTORY 交互动作状态
    PolicySwitchStatus policy_switch;           ///< 最近一次策略切换的处理结果
    RuntimeEnvironment environment = RuntimeEnvironment::UNKNOWN;  ///< driver 上报的运行环境
    PlannerStatus planner;                      ///< RL 状态内参考动作规划器的状态
    uint32_t packet_sequence = 0;                ///< 接收端读取的控制状态包序号，零保留给未编号的来源
};

/**
 * @brief 关节命令的执行器控制语义，独立于上层 FSM 状态
 *
 * ControlMode 描述 POWER_OFF、DAMP、HOME、ZERO、RL、SAFETY 或 TRAJECTORY 状态；
 * ActuationMode 描述 position/velocity/target_torque/kp/kd 应如何被执行器解释。
 */
enum class ActuationMode : int8_t {
    HYBRID = 0,    ///< 阻抗控制：PD 反馈项与 target_torque 前馈项叠加
    POSITION = 1,  ///< 位置闭环：主要使用 target_pos/target_vel
    VELOCITY = 2,  ///< 速度闭环：主要使用 target_vel
    TORQUE = 3     ///< 力矩控制：target_torque 是直接目标力矩
};

constexpr bool IsValidActuationMode(ActuationMode mode) {
    return mode >= ActuationMode::HYBRID && mode <= ActuationMode::TORQUE;
}

/**
 * @brief 控制命令
 *
 * 用于控制器输出目标关节状态、前馈力矩和阻抗增益。
 */
struct ControlCmd {
    bool enable = false;             ///< 使能标志
    ControlMode mode = ControlMode::POWER_OFF;  ///< FSM 行为与安全状态
    ActuationMode actuation_mode = ActuationMode::HYBRID;  ///< 整条关节命令的执行语义
    std::vector<double> target_pos;  ///< 目标关节位置 (rad)
    std::vector<double> target_vel;  ///< 目标关节速度 (rad/s)
    std::vector<double> target_torque;  ///< HYBRID: 前馈力矩；TORQUE: 直接目标力矩 (Nm)
    std::vector<double> kp;          ///< 比例增益
    std::vector<double> kd;          ///< 微分增益
    /// 附属关节目标位置 (rad)，顺序同 robot_base.auxiliary_joints.names；为空表示本条命令不带
    /// 附属关节目标，执行端保持上一次目标。
    std::vector<double> aux_target_pos;
    /// 由执行端完成的动作（如抓放）的请求，每条命令重复携带，执行端按序号只处理一次。
    /// 任务执行中收到不带请求的命令时，执行端按取消处理。
    InteractionRequest task;
};

// ==================== 线程管理 ====================

/**
 * @brief 线程循环管理，支持 CPU 亲和性与实时调度配置
 *
 * 配置字段为 public，Start() 前直接赋值。
 * Apply() 可单独调用以配置当前线程（如 main 线程）。
 */
class ThreadLoop {
public:
    std::string name = "thread";  ///< 线程名（最长 15 字符）
    int cpu_id = -1;              ///< CPU 亲和性，-1 不绑定
    std::vector<int> cpu_affinity;  ///< 可迁移的 CPU 集合；非空时代替 cpu_id
    std::string sched = "other";  ///< 调度策略："other" | "fifo" | "rr"
    int priority = 0;             ///< 优先级（fifo/rr: 1~99；other 忽略）
    bool lock_memory = false;     ///< 进程内存驻留与线程栈预触页，默认关闭

    ThreadLoop() = default;
    ~ThreadLoop();

    /// 拷贝构造/赋值：仅复制配置字段，不复制线程状态
    ThreadLoop(const ThreadLoop &other)
        : name(other.name), cpu_id(other.cpu_id), cpu_affinity(other.cpu_affinity),
            sched(other.sched), priority(other.priority), lock_memory(other.lock_memory) {}
    ThreadLoop &operator=(const ThreadLoop &other) {
        name = other.name;
        cpu_id = other.cpu_id;
        cpu_affinity = other.cpu_affinity;
        sched = other.sched;
        priority = other.priority;
        lock_memory = other.lock_memory;
        return *this;
    }

    /**
     * @brief 从 YAML 加载指定线程的配置
     * @param yaml_file 已加载的 YamlFile
     * @param thread_name 线程名，对应 robot_base.threads.{thread_name} 下的配置项
     * @return 配置好的 ThreadLoop（未启动），缺失字段使用默认值
     */
    static ThreadLoop FromYaml(const YamlFile &yaml_file, const std::string &thread_name);

    /// 普通后台线程配置，恢复进程启动时的 CPU 集合，不继承创建者的实时调度。
    static ThreadLoop Background(const std::string &thread_name);

    /// 对当前线程应用配置并报告实际值；fifo/rr 需要 RLIMIT_RTPRIO 或相应权限。
    void Apply() const;

    /// 启动线程，循环执行 func，返回 false 时退出
    void Start(std::function<bool()> func);

    /// 停止线程（阻塞等待）
    void Stop();

    /// 线程是否正在运行
    bool IsRunning() const;

private:
    std::thread thread_;
    std::atomic<bool> running_{false};
};

}  // namespace robot_base

#endif  // ROBOT_BASE_H
