/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file control_runtime.cpp
 * @brief 主要控制演示程序
 *
 * 该程序是应用层的核心控制循环，集成 behavior_manager 模块实现机器人行为状态机管理。
 * 它接收来自 HMI 的键盘命令和来自 driver 的机器人状态，通过 behavior_manager FSM
 * 执行状态转换和控制逻辑，最后将控制命令发送给 driver。
 *
 * 调用的模块：
 * - behavior_manager: 行为状态机管理（POWER_OFF → DAMP → HOME → ZERO → RL/TRAJECTORY）
 * - transport_executor: 统一传输接口
 * - robot_base: 机器人状态数据结构
 */

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "transport_executor.h"
#include "behavior_manager.h"
#include "planner_catalog.h"
#include "policy_command_limits.h"
#include "robot_base.h"
#include "runtime_logger.h"
#include "runtime_timing.h"
#include "status_reporting.h"
#include "latest_sample_worker.h"
#include "snapshot_worker.h"
using behavior_manager::BehaviorManagerClass;
using behavior_manager::StateNameStr;

namespace {
volatile std::sig_atomic_t g_running = 1;
void OnSignal(int) {
    g_running = 0;
}

int StartupReadyFd() {
    const char *value = std::getenv("HUMANOID_STARTUP_READY_FD");
    if (!value) return -1;
    std::size_t consumed = 0;
    const int fd = std::stoi(value, &consumed);
    struct stat status {};
    if (fd < 3 || value[consumed] != '\0' || fstat(fd, &status) != 0 ||
        !S_ISFIFO(status.st_mode)) {
        throw std::runtime_error("HUMANOID_STARTUP_READY_FD must be an inherited writable pipe");
    }
    const int flags = fcntl(fd, F_GETFL);
    if (flags < 0 || (flags & O_ACCMODE) == O_RDONLY ||
        fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        throw std::runtime_error("failed to configure nonblocking startup readiness pipe");
    }
    return fd;
}

struct MonitorSnapshot {
    behavior_manager::StateName mode{};
    std::array<char, 64> policy{};
    bool hmi_connected = false;
    double vx = 0.0, vy = 0.0, wz = 0.0;
    bool fault_latched = false, fault_active = false;
    robot_base::FaultSource fault_source{};
    robot_base::FaultCode fault_code{};
    double control_dt = 0.0, rl_dt = 0.0;
    double control_hz = 0.0, rl_hz = 0.0;
    runtime_timing::Summary timing;
};

struct ControlTelemetrySnapshot {
    static constexpr size_t kJoints = 128;
    size_t count = 0;
    std::array<std::array<double, 8>, kJoints> joints{};
    size_t aux_count = 0;        // 状态携带的附属关节数；0 表示不记录
    bool aux_commanded = false;  // 本条命令带附属关节目标
    std::array<std::array<double, 3>, robot_base::kMaxAuxiliaryJoints> aux{};  // 位置、速度、目标
    std::array<char, 128> policy{};
    double wall_time = 0.0, device_time = 0.0;
    double control_hz = 0.0, rl_hz = 0.0, age = 0.0, progress_age = 0.0;
    float vx = 0.0f, vy = 0.0f, wz = 0.0f;
    behavior_manager::StateName mode{};
    bool hmi_connected = false, enable = false, active = false, latched = false;
    robot_base::FaultSource source{};
    robot_base::FaultCode code{};
    int32_t native_code = 0;
    uint64_t sequence = 0;
    bool timing_record = false;
    runtime_timing::Summary timing;
};

void RenderMonitor(const MonitorSnapshot &sample) {
    std::ostringstream line0, line1, line2;
    line0 << "[control] state=" << StateNameStr(sample.mode)
        << " policy=" << sample.policy.data()
        << " hmi=" << (sample.hmi_connected ? "online" : "timeout")
        << std::fixed << std::setprecision(2)
        << " cmd=(" << sample.vx << "," << sample.vy << "," << sample.wz << ")";
    if (sample.fault_latched) {
        line0 << " fault=" << robot_base::FaultSourceName(sample.fault_source)
            << "/" << robot_base::FaultCodeName(sample.fault_code)
            << (sample.fault_active ? ":active" : ":latched");
    }
    line1 << std::fixed << std::setprecision(4) << "control_dt=" << sample.control_dt
        << "s target=" << std::setprecision(1) << 1.0 / sample.control_dt
        << "Hz actual=" << std::setprecision(2) << sample.control_hz << "Hz"
        << " p99=" << sample.timing.period_p99_ms << "ms"
        << " skip=" << sample.timing.skipped_cycles;
    line2 << std::fixed << std::setprecision(4) << "rl_dt=" << sample.rl_dt
        << "s target=" << std::setprecision(1) << 1.0 / sample.rl_dt
        << "Hz actual=" << std::setprecision(2) << sample.rl_hz << "Hz";
    std::cout << "\033[3A"
        << "\r\033[2K" << line0.str() << "\n"
        << "\r\033[2K" << line1.str() << "\n"
        << "\r\033[2K" << line2.str() << "\n" << std::flush;
}

double WallTimeSeconds() {
    return std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string ColumnPrefix(const std::string &name) {
    std::string prefix = name;
    for (char &character : prefix) {
        if (!std::isalnum(static_cast<unsigned char>(character)) && character != '_')
            character = '_';
    }
    return prefix;
}

void RecordControlTelemetry(const robot_base::RobotData &state,
    const robot_base::ControlCmd &control, behavior_manager::StateName mode,
    const std::string &policy, bool hmi_connected, const robot_base::Command &command,
    double control_hz, double rl_hz, double state_age_s,
    double state_progress_age_s,
    const robot_base::FaultStatus &fault,
    const std::vector<std::string> &joint_names, double wall_time) {
    std::ostringstream summary;
    summary << std::fixed << std::setprecision(9)
            << wall_time << "," << state.time << "," << StateNameStr(mode) << ","
            << policy << "," << hmi_connected << "," << command.vx << ","
            << command.vy << "," << command.wz << "," << control_hz << ","
            << rl_hz << "," << state_age_s << "," << state_progress_age_s << ","
            << control.enable << ","
            << fault.active << "," << fault.latched << ","
            << robot_base::FaultSourceName(fault.source) << ","
            << robot_base::FaultCodeName(fault.code) << ","
            << fault.native_code << "," << fault.sequence;
    runtime_logging::RecordCsv("control_trace",
        "wall_time_s,device_time_s,state,policy,hmi_connected,vx,vy,wz,"
        "control_hz,rl_hz,state_age_s,state_progress_age_s,enabled,"
        "fault_active,fault_latched,"
        "fault_source,fault_code,fault_native_code,fault_sequence",
        summary.str());

    const size_t count = std::min({
        joint_names.size(), state.joint_pos.size(), state.joint_vel.size(),
        state.joint_torque.size(), control.target_pos.size(),
        control.target_vel.size(), control.target_torque.size(),
        control.kp.size(), control.kd.size()});
    static std::string joint_header;
    if (joint_header.empty()) {
        std::ostringstream header;
        header << "wall_time_s,device_time_s";
        for (size_t i = 0; i < count; ++i) {
            const std::string prefix = ColumnPrefix(joint_names[i]);
            for (const char *field : {"position", "velocity", "torque",
                    "target_position", "target_velocity", "target_torque", "kp", "kd"}) {
                header << "," << prefix << "." << field;
            }
        }
        joint_header = header.str();
    }
    std::ostringstream joints;
    joints << std::fixed << std::setprecision(9) << wall_time << "," << state.time;
    for (size_t i = 0; i < count; ++i) {
        joints << "," << state.joint_pos[i] << "," << state.joint_vel[i] << ","
            << state.joint_torque[i] << "," << control.target_pos[i] << ","
            << control.target_vel[i] << "," << control.target_torque[i] << ","
            << control.kp[i] << "," << control.kd[i];
    }
    runtime_logging::RecordCsv("control_joint", joint_header, joints.str());
}

void RecordTiming(const char *stream, const runtime_timing::Summary &timing, double wall_time);

// 附属关节的位置、速度和目标；本条命令不带目标时目标列留空。
void RecordAuxiliaryJoints(const ControlTelemetrySnapshot &sample,
        const std::vector<std::string> &aux_joint_names) {
    if (sample.aux_count == 0) return;
    static std::string header;
    if (header.empty()) {
        std::ostringstream text;
        text << "wall_time_s,device_time_s";
        for (size_t i = 0; i < sample.aux_count; ++i) {
            const std::string prefix = ColumnPrefix(aux_joint_names[i]);
            for (const char *field : {"position", "velocity", "target_position"}) {
                text << "," << prefix << "." << field;
            }
        }
        header = text.str();
    }
    std::ostringstream row;
    row << std::fixed << std::setprecision(9) << sample.wall_time << "," << sample.device_time;
    for (size_t i = 0; i < sample.aux_count; ++i) {
        row << "," << sample.aux[i][0] << "," << sample.aux[i][1] << ",";
        if (sample.aux_commanded) row << sample.aux[i][2];
    }
    runtime_logging::RecordCsv("control_aux_joint", header, row.str());
}

void FormatControlTelemetry(const ControlTelemetrySnapshot &sample,
        const std::vector<std::string> &joint_names,
        const std::vector<std::string> &aux_joint_names) {
    if (sample.timing_record) {
        RecordTiming("control_timing", sample.timing, sample.wall_time);
        return;
    }
    robot_base::RobotData state;
    robot_base::ControlCmd control;
    state.time = sample.device_time;
    control.enable = sample.enable;
    for (size_t i = 0; i < sample.count; ++i) {
        const auto &q = sample.joints[i];
        state.joint_pos.push_back(q[0]); state.joint_vel.push_back(q[1]);
        state.joint_torque.push_back(q[2]); control.target_pos.push_back(q[3]);
        control.target_vel.push_back(q[4]); control.target_torque.push_back(q[5]);
        control.kp.push_back(q[6]); control.kd.push_back(q[7]);
    }
    robot_base::Command command;
    command.vx = sample.vx; command.vy = sample.vy; command.wz = sample.wz;
    robot_base::FaultStatus fault;
    fault.active = sample.active; fault.latched = sample.latched;
    fault.source = sample.source; fault.code = sample.code;
    fault.native_code = sample.native_code; fault.sequence = sample.sequence;
    RecordControlTelemetry(state, control, sample.mode, sample.policy.data(),
        sample.hmi_connected, command, sample.control_hz, sample.rl_hz,
        sample.age, sample.progress_age, fault, joint_names, sample.wall_time);
    RecordAuxiliaryJoints(sample, aux_joint_names);
}

void RecordTiming(const char *stream, const runtime_timing::Summary &timing, double wall_time) {
    std::ostringstream row;
    row << std::fixed << std::setprecision(6) << wall_time << ","
        << timing.samples << "," << timing.period_p95_ms << ","
        << timing.period_p99_ms << "," << timing.period_max_ms << ","
        << timing.lateness_p95_ms << "," << timing.lateness_p99_ms << ","
        << timing.lateness_max_ms << "," << timing.skipped_cycles;
    runtime_logging::RecordCsv(stream,
        "wall_time_s,samples,period_p95_ms,period_p99_ms,period_max_ms,"
        "lateness_p95_ms,lateness_p99_ms,lateness_max_ms,skipped_cycles",
        row.str());
}

enum class StateTimeoutKind : int32_t {
    kNone = 0,
    kPacket = 1,
    kDeviceTime = 2,
    kStartup = 3,
};

robot_base::FaultStatus StateTimeoutFault(StateTimeoutKind kind, double age_s) {
    robot_base::FaultStatus fault;
    fault.active = true;
    fault.latched = true;
    fault.source = robot_base::FaultSource::TRANSPORT;
    fault.code = robot_base::FaultCode::STATE_TIMEOUT;
    fault.native_code = static_cast<int32_t>(kind);
    fault.timestamp_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::ostringstream detail;
    if (kind == StateTimeoutKind::kStartup) {
        detail << "driver state stream did not become ready after ";
    } else {
        detail << (kind == StateTimeoutKind::kDeviceTime
            ? "driver device timestamp has not advanced for "
            : "driver state packet has not arrived for ");
    }
    detail << std::fixed << std::setprecision(3) << age_s << " s";
    fault.detail = detail.str();
    return fault;
}

robot_base::ControlMode ToControlMode(behavior_manager::StateName state) {
    switch (state) {
    case behavior_manager::StateName::POWER_OFF:
        return robot_base::ControlMode::POWER_OFF;
    case behavior_manager::StateName::DAMP:
        return robot_base::ControlMode::DAMP;
    case behavior_manager::StateName::HOME:
        return robot_base::ControlMode::HOME;
    case behavior_manager::StateName::ZERO:
        return robot_base::ControlMode::ZERO;
    case behavior_manager::StateName::RL:
        return robot_base::ControlMode::RL;
    case behavior_manager::StateName::TRAJECTORY:
        return robot_base::ControlMode::TRAJECTORY;
    case behavior_manager::StateName::SAFETY:
        return robot_base::ControlMode::SAFETY;
    }
    return robot_base::ControlMode::SAFETY;
}
}  // namespace

int main(int argc, char *argv[]) {
    std::signal(SIGINT, OnSignal);

    if (argc < 2 || std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
        auto &out = (argc < 2) ? std::cerr : std::cout;
        out << "用法: " << argv[0] << " <config.yaml>\n"
            << "选项:\n"
            << "  <config.yaml>  机器人配置文件路径\n"
            << "  -h, --help     显示此帮助信息\n";
        return (argc < 2) ? 1 : 0;
    }
    std::string yaml_path = argv[1];

    // 从配置读取控制频率参数
    robot_base::YamlFile yaml_file;
    bool trajectory_enabled = false;
    runtime_config::PolicyCommandLimitMap policy_command_limits;
    runtime_config::PolicyCommandLimitMap planner_command_limits;
    std::unique_ptr<runtime_logging::Session> logging_session;
    std::vector<std::string> aux_joint_names;
    int startup_ready_fd = -1;
    try {
        startup_ready_fd = StartupReadyFd();
        yaml_file = robot_base::YamlFile::Load(yaml_path);
        aux_joint_names = robot_base::AuxiliaryJoints::FromYaml(yaml_file).names;
        trajectory_enabled = yaml_file.Read<bool>("behavior_manager.trajectory.enabled").value_or(false);
        if (!trajectory_enabled) {
            policy_command_limits = runtime_config::LoadPolicyCommandLimits(yaml_file);
            planner_command_limits = runtime_config::LoadPlannerCommandLimits(yaml_file);
        }
        logging_session = std::make_unique<runtime_logging::Session>(
            yaml_file, yaml_path, "control", false);
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n"
            << "用法: " << argv[0] << " <config.yaml>\n";
        return 1;
    }

    // behavior_manager.control_dt: 控制循环周期（未来异步推理时可独立配置为高频）
    float control_dt =
        static_cast<float>(yaml_file.Read<double>("behavior_manager.control_dt").value_or(0.02));

    // rl_policy.rl_dt: RL 推理周期（对应训练时的推理频率）
    float rl_dt = trajectory_enabled ? control_dt
        : static_cast<float>(yaml_file.Read<double>("rl_policy.rl_dt").value_or(0.02));
    if (!std::isfinite(control_dt) || control_dt <= 0.0f ||
        !std::isfinite(rl_dt) || rl_dt <= 0.0f) {
        std::cerr << "[control_runtime] invalid control_dt or rl_dt\n";
        return 1;
    }

    const double configured_driver_state_timeout_s = yaml_file.Read<double>(
        "behavior_manager.safety.driver_state_timeout_s").value_or(0.05);
    const double configured_driver_startup_timeout_s = yaml_file.Read<double>(
        "behavior_manager.safety.driver_startup_timeout_s").value_or(1.5);
    const double configured_hmi_command_timeout =
        yaml_file.Read<double>("hmi.command_timeout").value_or(0.5);
    const double configured_status_hz =
        yaml_file.Read<double>("hmi.status_hz").value_or(20.0);
    if (!std::isfinite(configured_driver_state_timeout_s) ||
        configured_driver_state_timeout_s <= 0.0 ||
        !std::isfinite(configured_driver_startup_timeout_s) ||
        configured_driver_startup_timeout_s <= 0.0 ||
        !std::isfinite(configured_hmi_command_timeout) ||
        configured_hmi_command_timeout <= 0.0 ||
        !std::isfinite(configured_status_hz) || configured_status_hz <= 0.0) {
        std::cerr << "[control_runtime] invalid runtime timeout or status rate\n";
        return 1;
    }
    const double driver_state_timeout_s = std::max(
        static_cast<double>(control_dt) * 2.0,
        configured_driver_state_timeout_s);
    const double driver_startup_timeout_s = std::max(
        driver_state_timeout_s, configured_driver_startup_timeout_s);

    // HMI 心跳边界；速度范围由应用层每个策略的 command.limits 提供。
    const double hmi_command_timeout = std::max(0.1, configured_hmi_command_timeout);
    const double status_hz = std::max(1.0, configured_status_hz);

    // 初始化行为管理器
    BehaviorManagerClass bm(yaml_path);
    bm.Init();

    // 初始化传输（Control 角色）
    auto transport = transport::CreateV2(yaml_path);
    if (!transport->Init(yaml_path, transport::Role::CONTROL)) {
        runtime_logging::Log(
            runtime_logging::Level::kError, "control transport initialization failed", false);
        std::cerr << "[control_demo] 传输初始化失败\n";
        return 1;
    }

    robot_base::Command cmd;
    uint64_t fault_ack_sequence = 0;
    robot_base::RobotData latest_state;
    robot_base::FaultStatus latest_state_fault;
    robot_base::FaultStatus startup_fault;
    robot_base::ControlCmd latest_control;
    robot_base::ControlCmd ctrl;
    bool has_state = false;
    bool has_control = false;
    bool has_hmi = false;
    bool reported_state = false;
    bool previous_hmi_connected = false;
    bool status_send_failed = false;
    bool interaction_report_invalid = false;
    control_runtime::InteractionReportCache interaction_report;
    bool planner_report_invalid = false;
    // 运行中的规划器的速度范围；随状态回传更新，规划器未运行时为空
    const runtime_config::PolicyCommandLimits *planner_limits = nullptr;
    const auto joint_names =
        yaml_file.Read<std::vector<std::string>>("robot_base.joint_names").value_or(
            std::vector<std::string>{});
    const auto logging_config = runtime_logging::GetConfig();
    runtime_logging::SnapshotWorker<ControlTelemetrySnapshot> telemetry_worker(
        [&joint_names, &aux_joint_names](const ControlTelemetrySnapshot &sample) {
            FormatControlTelemetry(sample, joint_names, aux_joint_names);
        });
    const auto telemetry_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(
                1.0 / logging_config.control_telemetry_rate_hz));

    const auto control_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(control_dt));
    auto next_control_time = std::chrono::steady_clock::now();
    auto last_control_time = next_control_time;
    auto last_hmi_time = last_control_time;
    auto last_state_receive_time = last_control_time;
    auto last_telemetry_time = last_control_time - telemetry_period;
    auto last_status_time = last_control_time -
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / status_hz));
    int step_count = 0;
    auto last_print_time = std::chrono::steady_clock::now();
    std::unique_ptr<runtime_logging::LatestSampleWorker<MonitorSnapshot>> monitor;
    if (isatty(STDOUT_FILENO)) {
        monitor = std::make_unique<runtime_logging::LatestSampleWorker<MonitorSnapshot>>(
            RenderMonitor);
    }
    double latest_control_hz = 0.0;
    double latest_state_age_s = 0.0;
    double latest_state_progress_age_s = 0.0;
    StateTimeoutKind previous_state_timeout = StateTimeoutKind::kNone;
    runtime_timing::ProgressWatchdog state_progress_watchdog;
    runtime_timing::StateStartupGate state_startup_gate;
    bool state_ready = false;
    runtime_timing::Window timing_window(next_control_time);
    runtime_timing::Summary latest_timing;

    // Initialize models and their workers before pinning the real-time loop.
    // A worker inheriting this thread's single-core SCHED_FIFO configuration
    // cannot run while model initialization busy-waits on the same core.
    robot_base::ThreadLoop::FromYaml(yaml_file, "control_main").Apply();

    runtime_logging::Log(
        runtime_logging::Level::kInfo, "control runtime started", false);
    std::cout << "[control_demo] 启动（使用 transport_executor）\n";
    std::cout << "\n\n\n";

    while (g_running) {
        // 1) drain 命令（读空 buffer，取最新）
        {
            robot_base::Command hmi;
            uint64_t hmi_fault_ack_sequence = 0;
            while (transport->RecvCommandV2(hmi, hmi_fault_ack_sequence)) {
                // A later datagram in this batch can replace the neutral packet.
                if (hmi.key == 0 && hmi.seat_request_sequence)
                    bm.ObserveSeatRelease(hmi.seat_request_sequence);
                cmd = hmi;
                fault_ack_sequence = hmi_fault_ack_sequence;
                has_hmi = true;
                last_hmi_time = std::chrono::steady_clock::now();
            }
            if (!state_ready) {
                cmd = {};
                fault_ack_sequence = 0;
            }
        }

        // 2) drain Driver 状态（读空 buffer，取最新）
        {
            robot_base::RobotData state;
            robot_base::FaultStatus state_fault;
            bool received_state = false;
            bool became_ready = false;
            bool reset_state_progress =
                previous_state_timeout == StateTimeoutKind::kPacket;
            auto received_at = std::chrono::steady_clock::now();
            while (transport->RecvStateV2(state, state_fault)) {
                received_at = std::chrono::steady_clock::now();
                const bool source_fault_recovered = has_state &&
                    latest_state_fault.active && !state_fault.active;
                if (!state_ready) {
                    if (state_fault.latched) {
                        startup_fault = state_fault;
                    } else if (startup_fault.latched && !state_fault.active) {
                        startup_fault.active = false;
                    }
                    if (state_fault.active) {
                        state_startup_gate.Reset();
                    } else if (state_startup_gate.Observe(
                            state.time, received_at, driver_state_timeout_s)) {
                        state_ready = true;
                        became_ready = true;
                        state_progress_watchdog.Reset();
                        runtime_logging::Log(runtime_logging::Level::kInfo,
                            "driver state stream ready", false);
                        if (startup_ready_fd >= 0) {
                            if (write(startup_ready_fd, "ready\n", 6) != 6) {
                                runtime_logging::Log(runtime_logging::Level::kWarning,
                                    "failed to notify launcher of driver readiness");
                            }
                            close(startup_ready_fd);
                            startup_ready_fd = -1;
                        }
                    }
                }
                if (state_ready) {
                    if (reset_state_progress || source_fault_recovered) {
                        state_progress_watchdog.Reset();
                        reset_state_progress = false;
                    }
                    state_progress_watchdog.Observe(state.time, received_at);
                }
                latest_state = state;
                latest_state_fault = state_fault;
                received_state = true;
                if (!reported_state) {
                    runtime_logging::Log(runtime_logging::Level::kInfo,
                        "driver state channel connected", false);
                    reported_state = true;
                }
            }
            if (received_state) {
                if (became_ready) {
                    next_control_time = received_at;
                    last_control_time = received_at - control_period;
                }
                has_state = true;
                last_state_receive_time = received_at;
            }
        }

        // 3) 基于时间触发控制周期
        auto now = std::chrono::steady_clock::now();
        const bool hmi_connected = has_hmi &&
            std::chrono::duration<double>(now - last_hmi_time).count()
                <= hmi_command_timeout;
        const bool hmi_just_disconnected =
            previous_hmi_connected && !hmi_connected;
        if (hmi_connected != previous_hmi_connected) {
            runtime_logging::Log(
                hmi_connected ? runtime_logging::Level::kInfo
                    : runtime_logging::Level::kWarning,
                hmi_connected ? "HMI command channel connected"
                    : "HMI command channel timed out",
                false);
            previous_hmi_connected = hmi_connected;
        }
        if (!hmi_connected) {
            // HMI 退出或链路中断后不保留旧速度和一次性请求。
            cmd.key = 0;
            cmd.seat_request_sequence = 0;
            cmd.vx = 0.0f;
            cmd.vy = 0.0f;
            cmd.wz = 0.0f;
            cmd.switch_policy.clear();
            cmd.policy_request_sequence = 0;
            cmd.motion_rearm_sequence = 0;
            if (hmi_just_disconnected) {
                const auto planner = bm.CurrentPlannerStatus();
                using Phase = robot_base::PlannerStatus::Phase;
                if (cmd.planner.operation == robot_base::PlannerRequest::Operation::START ||
                    (planner.phase != Phase::IDLE && planner.phase != Phase::READY &&
                        planner.phase != Phase::FAILED && planner.phase != Phase::STOPPING)) {
                    cmd.planner.StopAfter(planner.sequence);
                }
                ++cmd.interaction.sequence;
                if (cmd.interaction.sequence == 0) {
                    ++cmd.interaction.sequence;
                }
                cmd.interaction.operation =
                    robot_base::InteractionRequest::Operation::CANCEL;
                cmd.interaction.action.clear();
            }
            fault_ack_sequence = 0;
        }
        if (bm.CurrentState() == behavior_manager::StateName::RL) {
            // 规划器运行期间速度指令交给规划器，范围取规划器的 command.limits。
            const auto *limits = planner_limits ? planner_limits
                : runtime_config::FindPolicyCommandLimits(
                    policy_command_limits, bm.CurrentPolicyName());
            runtime_config::ApplyPolicyCommandLimits(limits, &cmd);
        } else {
            // 禁止在非 RL 状态预置速度，避免进入 RL 时突然起步。
            cmd.vx = 0.0f;
            cmd.vy = 0.0f;
            cmd.wz = 0.0f;
        }
        latest_state_age_s = has_state
            ? std::max(0.0, std::chrono::duration<double>(
                now - last_state_receive_time).count())
            : 0.0;
        latest_state_progress_age_s = state_progress_watchdog.AgeSeconds(now);
        StateTimeoutKind state_timeout = StateTimeoutKind::kNone;
        double state_timeout_age_s = 0.0;
        if (!state_ready && !latest_state_fault.active &&
            state_startup_gate.Expired(now, driver_startup_timeout_s)) {
            state_timeout = StateTimeoutKind::kStartup;
            state_timeout_age_s = state_startup_gate.AgeSeconds(now);
        } else if (state_ready && has_state &&
            latest_state_age_s > driver_state_timeout_s) {
            state_timeout = StateTimeoutKind::kPacket;
            state_timeout_age_s = latest_state_age_s;
        } else if (state_ready && !latest_state_fault.active &&
            state_progress_watchdog.Expired(now, driver_state_timeout_s)) {
            state_timeout = StateTimeoutKind::kDeviceTime;
            state_timeout_age_s = latest_state_progress_age_s;
        }
        if (state_timeout != previous_state_timeout) {
            runtime_logging::Log(
                state_timeout != StateTimeoutKind::kNone
                    ? runtime_logging::Level::kError
                    : runtime_logging::Level::kInfo,
                state_timeout != StateTimeoutKind::kNone
                    ? StateTimeoutFault(state_timeout, state_timeout_age_s).detail
                    : "driver state freshness recovered",
                false);
            previous_state_timeout = state_timeout;
        }

        if (now >= next_control_time && has_state &&
            (state_ready || has_control || startup_fault.latched ||
                state_timeout != StateTimeoutKind::kNone)) {
            if (!has_control) {
                next_control_time = now;
                last_control_time = now - control_period;
            }
            timing_window.Observe(now, next_control_time);
            const double elapsed = std::chrono::duration<double>(
                now - last_control_time).count();
            const float actual_control_dt = static_cast<float>(
                elapsed > 0.0 ? elapsed : static_cast<double>(control_dt));
            latest_control_hz = elapsed > 1.0e-9 ? 1.0 / elapsed : 0.0;
            last_control_time = now;

            // Preserve a concrete driver/device root cause if the driver stops
            // publishing after reporting it. The packet timeout remains in the
            // runtime log, but must not replace the actionable fault identity.
            const robot_base::FaultStatus control_fault = latest_state_fault.active
                ? latest_state_fault
                : (startup_fault.latched ? startup_fault
                    : (state_timeout != StateTimeoutKind::kNone
                        ? StateTimeoutFault(state_timeout, state_timeout_age_s)
                        : latest_state_fault));
            bm.SetSensorData(latest_state);
            bm.SetSensorFault(control_fault);
            bm.SetCommand(cmd, hmi_connected);
            bm.AcknowledgeFault(fault_ack_sequence);
            bm.Step(actual_control_dt, rl_dt);
            startup_fault = {};
            const auto &out = bm.GetOutput();
            ctrl.enable = out.enable;
            ctrl.actuation_mode = out.actuation_mode;
            ctrl.target_pos = out.target_pos;
            ctrl.target_vel = out.target_vel;
            ctrl.target_torque = out.target_torque;
            ctrl.kp = out.kp;
            ctrl.kd = out.kd;
            ctrl.aux_target_pos = out.aux_target_pos;
            // 透传 FSM 状态作为通用控制模式，由 driver backend 自主解释。
            ctrl.mode = ToControlMode(bm.CurrentState());
            ctrl.task = out.task;
            if (!transport->SendControlV2(ctrl)) {
                runtime_logging::Log(runtime_logging::Level::kError,
                    "control command validation or transport send failed", false);
                return 1;
            }
            latest_control = ctrl;
            has_control = true;

            if (bm.CurrentState() != behavior_manager::StateName::RL) {
                cmd.vx = 0.0f;
                cmd.vy = 0.0f;
                cmd.wz = 0.0f;
            }

            step_count++;

            next_control_time += control_period;
            const auto finished_at = std::chrono::steady_clock::now();
            if (next_control_time <= finished_at) {
                const auto behind = finished_at - next_control_time;
                const uint64_t skipped = 1 + static_cast<uint64_t>(
                    behind / control_period);
                next_control_time += control_period * skipped;
                timing_window.AddSkippedCycles(skipped);
            }
        }

        const auto reported_fault = has_control ? bm.CurrentFault() : startup_fault;
        const bool idle_telemetry = bm.CurrentState() == behavior_manager::StateName::POWER_OFF &&
            logging_config.idle_rate_hz > 0.0 && !runtime_logging::HighRateRequested();
        const double sample_period = idle_telemetry ? 1.0 / logging_config.idle_rate_hz :
            std::chrono::duration<double>(telemetry_period).count();
        if (logging_config.telemetry_enabled && has_state && has_control &&
            std::chrono::duration<double>(now - last_telemetry_time).count() >= sample_period) {
            ControlTelemetrySnapshot sample;
            sample.count = std::min({joint_names.size(), latest_state.joint_pos.size(),
                latest_state.joint_vel.size(), latest_state.joint_torque.size(),
                latest_control.target_pos.size(), latest_control.target_vel.size(),
                latest_control.target_torque.size(), latest_control.kp.size(),
                latest_control.kd.size(), ControlTelemetrySnapshot::kJoints});
            for (size_t i = 0; i < sample.count; ++i) {
                sample.joints[i] = {latest_state.joint_pos[i], latest_state.joint_vel[i],
                    latest_state.joint_torque[i], latest_control.target_pos[i],
                    latest_control.target_vel[i], latest_control.target_torque[i],
                    latest_control.kp[i], latest_control.kd[i]};
            }
            // 附属关节只在状态带齐已声明的关节时记录（场景不带这些执行器时状态为空）。
            if (!aux_joint_names.empty() && latest_state.aux_joint_pos.size() == aux_joint_names.size() &&
                latest_state.aux_joint_vel.size() == aux_joint_names.size()) {
                sample.aux_count = aux_joint_names.size();
                sample.aux_commanded = latest_control.aux_target_pos.size() == sample.aux_count;
                for (size_t i = 0; i < sample.aux_count; ++i) {
                    sample.aux[i] = {latest_state.aux_joint_pos[i], latest_state.aux_joint_vel[i],
                        sample.aux_commanded ? latest_control.aux_target_pos[i] : 0.0};
                }
            }
            const auto policy = bm.CurrentPolicyName();
            std::copy_n(policy.data(), std::min(policy.size(), sample.policy.size() - 1), sample.policy.data());
            sample.wall_time = WallTimeSeconds(); sample.device_time = latest_state.time;
            sample.mode = bm.CurrentState(); sample.hmi_connected = hmi_connected;
            const auto velocity = bm.CurrentVelocity();
            sample.vx = velocity[0]; sample.vy = velocity[1]; sample.wz = velocity[2];
            sample.control_hz = latest_control_hz; sample.rl_hz = bm.GetRlFreq();
            sample.age = latest_state_age_s; sample.progress_age = latest_state_progress_age_s;
            sample.enable = latest_control.enable; sample.active = reported_fault.active;
            sample.latched = reported_fault.latched; sample.source = reported_fault.source;
            sample.code = reported_fault.code; sample.native_code = reported_fault.native_code;
            sample.sequence = reported_fault.sequence;
            telemetry_worker.Publish(sample);
            last_telemetry_time = now;
        }

        if (timing_window.IsDue(now, logging_config.timing_window_s)) {
            latest_timing = timing_window.Consume(now);
            if (logging_config.telemetry_enabled) {
                ControlTelemetrySnapshot sample;
                sample.timing_record = true;
                sample.timing = latest_timing;
                sample.wall_time = WallTimeSeconds();
                telemetry_worker.Publish(sample);
            }
        }

        // 真实 FSM、策略和 control 采用速度定频回传给 HMI。
        if (std::chrono::duration<double>(now - last_status_time).count()
            >= 1.0 / status_hz) {
            robot_base::ControlStatus status;
            status.mode = ToControlMode(bm.CurrentState());
            status.zero_ready = bm.IsZeroReady();
            status.seated_startup = bm.SeatedStartup();
            status.seat_ready = bm.SeatReady();
            status.hmi_connected = hmi_connected;
            const auto velocity = bm.CurrentVelocity();
            status.vx = velocity[0]; status.vy = velocity[1]; status.wz = velocity[2];
            status.rl_frequency_hz = static_cast<float>(bm.GetRlFreq());
            status.active_policy = bm.CurrentPolicySelectionName();
            status.policy_switch = bm.CurrentPolicySwitchStatus();
            status.interaction = bm.CurrentInteractionStatus();
            status.environment = latest_state.environment;
            status.planner = bm.CurrentPlannerStatus();
            const bool planner_valid = transport::IsValidPlannerStatus(status.planner);
            if (!planner_valid) {
                if (!planner_report_invalid) {
                    runtime_logging::Log(runtime_logging::Level::kWarning,
                        "invalid planner status; reporting an idle planner, "
                        "core control status continues", false);
                }
                status.planner = {};
            }
            planner_report_invalid = !planner_valid;
            planner_limits =
                status.planner.phase == robot_base::PlannerStatus::Phase::RUNNING
                ? runtime_config::FindPolicyCommandLimits(
                    planner_command_limits, status.planner.planner)
                : nullptr;
            const bool interaction_valid = interaction_report.Update(&status);
            if (!interaction_valid && !interaction_report_invalid) {
                runtime_logging::Log(runtime_logging::Level::kWarning,
                    "invalid interaction metadata; retaining last valid interaction report, "
                    "core control status continues", false);
            } else if (interaction_valid && interaction_report_invalid) {
                runtime_logging::Log(runtime_logging::Level::kInfo,
                    "interaction status reporting recovered", false);
            }
            interaction_report_invalid = !interaction_valid;
            const bool sent = transport->SendStatusV2(status, reported_fault);
            if (!sent && !status_send_failed) {
                runtime_logging::Log(runtime_logging::Level::kWarning,
                    "control status validation or transport send failed", false);
            } else if (sent && status_send_failed) {
                runtime_logging::Log(runtime_logging::Level::kInfo,
                    "control status transport recovered", false);
            }
            status_send_failed = !sent;
            last_status_time = now;
        }

        // Terminal formatting and writes run outside the control thread.
        double elapsed_print = std::chrono::duration<double>(now - last_print_time).count();
        if (elapsed_print >= 0.1) {
            if (monitor) {
                MonitorSnapshot sample;
                sample.mode = bm.CurrentState();
                const auto policy = bm.CurrentPolicyName();
                std::copy_n(policy.c_str(), std::min(policy.size(), sample.policy.size() - 1),
                    sample.policy.begin());
                sample.hmi_connected = hmi_connected;
                const auto velocity = bm.CurrentVelocity();
                sample.vx = velocity[0]; sample.vy = velocity[1]; sample.wz = velocity[2];
                sample.fault_latched = reported_fault.latched;
                sample.fault_active = reported_fault.active;
                sample.fault_source = reported_fault.source;
                sample.fault_code = reported_fault.code;
                sample.control_dt = control_dt;
                sample.rl_dt = rl_dt;
                sample.control_hz = step_count / elapsed_print;
                sample.rl_hz = bm.GetRlFreq();
                sample.timing = latest_timing;
                monitor->Publish(sample);
            }
            step_count = 0;
            last_print_time = now;
        }

        // 4) 小睡，避免空转
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    runtime_logging::Log(
        runtime_logging::Level::kInfo, "control runtime stopped", false);
    std::cout << "\n[control_demo] 退出\n";
    return 0;
}
