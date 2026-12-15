/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_link.h
 * @brief control 进程与大脑进程之间的两种消息：机器人状态和动作段
 *
 * control 在跟踪策略运行期间发布机器人状态和当前任务指令；大脑进程把状态与相机帧
 * 按时间配对后推理，发布一段动作。两个方向各用一条单向通道，任何一端可以单独重启。
 */

#ifndef BRAIN_LINK_H
#define BRAIN_LINK_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace brain_link {

constexpr int kMaxJoints = 64;           ///< 状态消息的身体关节数上限
constexpr int kMaxAuxiliaryJoints = 32;  ///< 附属关节数上限
constexpr int kMaxLatentDim = 1024;      ///< 隐变量维度上限
constexpr int kMaxRows = 1024;           ///< 一段动作的行数上限
constexpr std::size_t kMaxInstructionBytes = 255;  ///< 任务指令的字节上限

/** @brief control 发给大脑进程的机器人状态，每个跟踪步一条 */
struct RobotStateSample {
    std::string clock;    ///< time 所在的时钟域："sim" 或 "robot"，与相机帧一致时才能配对
    std::string session;  ///< 时间轴标识；发布端每次启动后变化
    uint64_t sequence = 0;
    double time = 0.0;    ///< 状态时间 (s)
    bool active = false;  ///< 发布端正在等待动作段；为 false 时大脑进程不推理
    uint64_t instruction_sequence = 0;  ///< instruction 每更新一次加一
    std::string instruction;            ///< 任务指令
    std::vector<double> joint_pos;      ///< 身体关节位置 (rad)，顺序同 RobotData::joint_pos
    std::vector<double> joint_vel;      ///< 身体关节速度 (rad/s)
    std::vector<double> aux_joint_pos;  ///< 附属关节位置 (rad)，顺序同 robot_base.auxiliary_joints.names
    std::array<double, 4> base_quat{1.0, 0.0, 0.0, 0.0};  ///< 基座姿态 (w, x, y, z)
    std::array<double, 3> gyro{};       ///< 基座角速度 (rad/s)
};

/** @brief 大脑进程发给 control 的一段动作 */
struct ActionChunk {
    std::string clock;     ///< observation_time 所在的时钟域
    std::string session;   ///< 推理所用状态样本的 session
    uint64_t sequence = 0;
    uint64_t instruction_sequence = 0;  ///< 推理所用状态样本的指令序号
    double observation_time = 0.0;      ///< 观测采集时刻 (s)；第 0 行对应该时刻
    double inference_ms = 0.0;          ///< 本次推理耗时 (ms)
    double fps = 50.0;                  ///< 行频 (Hz)
    std::string latent_space;           ///< 隐变量空间标识
    int latent_dim = 0;
    int aux_dim = 0;                    ///< 每行附属关节目标数；0 表示不带附属关节目标
    std::vector<float> latent;          ///< 行数 × latent_dim
    std::vector<float> aux_target_pos;  ///< 行数 × aux_dim (rad)

    int Rows() const {
        return latent_dim > 0 ? static_cast<int>(latent.size() / static_cast<std::size_t>(latent_dim)) : 0;
    }
};

/** @brief 状态消息的字节上限，供订阅端设置接收限制。 */
std::size_t RobotStateMaxBytes();

/** @brief 动作段消息的字节上限。 */
std::size_t ActionChunkMaxBytes();

/** @brief 编码；字段不合法时抛出 std::runtime_error。 */
void Encode(const RobotStateSample &sample, std::vector<unsigned char> &packet);
void Encode(const ActionChunk &chunk, std::vector<unsigned char> &packet);

/** @brief 解码；格式或字段不合法时抛出 std::runtime_error。 */
RobotStateSample DecodeRobotState(const void *data, std::size_t size);
ActionChunk DecodeActionChunk(const void *data, std::size_t size);

}  // namespace brain_link

#endif  // BRAIN_LINK_H
