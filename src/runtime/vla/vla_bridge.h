/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file vla_bridge.h
 * @brief 大脑进程的主循环：相机帧与机器人状态配对、调用动作模型、发布动作段
 *
 * 模型的输入输出按名字分组，哪一组取机器人的哪些关节、哪个输出是隐变量、哪些输出是
 * 附属关节目标，都由机型 YAML 的 vla_runtime 节点给出。
 */

#ifndef VLA_BRIDGE_H
#define VLA_BRIDGE_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "brain_link.h"
#include "rgb/camera_stream.h"
#include "robot_base.h"

namespace vla_runtime {

/** @brief 模型的一组状态输入取自机器人状态的哪一部分 */
struct StateGroup {
    enum class Source : uint8_t {
        JOINT_POS = 0,          ///< 身体关节位置，按 indices 取
        AUX_JOINT_POS = 1,      ///< 附属关节位置，按 indices 取
        PROJECTED_GRAVITY = 2,  ///< 基座坐标系下的重力方向，3 维
    };
    std::string name;  ///< 模型的状态分组名
    Source source = Source::JOINT_POS;
    std::vector<int> indices;
};

/** @brief 模型的一个输出字段对应哪些附属关节 */
struct AuxiliaryField {
    std::string field;        ///< 模型输出字段名
    std::vector<int> joints;  ///< 字段第 i 个通道对应的附属关节序号
};

struct BridgeConfig {
    std::string camera_endpoint;  ///< 相机流地址（连接）
    std::string model_camera;     ///< 相机帧在模型输入中的名字
    std::string state_endpoint;   ///< 机器人状态地址（连接）
    std::string action_endpoint;  ///< 动作段地址（绑定）
    double request_gap_s = 0.2;     ///< 上一次推理结束到下一次开始的间隔 (s)
    double pair_tolerance_s = 0.05;  ///< 相机帧与配对状态的最大时间差 (s)
    double state_timeout_s = 1.0;   ///< 超过该时长没有新状态则停止推理 (s)
    std::vector<StateGroup> state;
    std::string latent_field;  ///< 作为隐变量的输出字段
    std::string latent_space;  ///< 写入动作段的隐变量空间标识
    double fps = 50.0;         ///< 动作段的行频 (Hz)
    std::vector<AuxiliaryField> auxiliary;
    int aux_dim = 0;  ///< auxiliary 覆盖的附属关节数，须覆盖 0..aux_dim-1 各一次

    /** @brief 读取 YAML 的 vla_runtime 节点；缺少必填项或取值非法时抛出异常。 */
    static BridgeConfig FromYaml(const robot_base::YamlFile &yaml);
};

/** @brief 一次推理的输入；引用成员只在 Predict 调用期间有效 */
struct ModelInput {
    const perception::CameraFrame &frame;
    const std::string &camera;  ///< 相机帧在模型输入中的名字
    const std::map<std::string, std::vector<float>> &state;
    const std::string &instruction;
};

/** @brief 一次推理的输出：每个字段按 [步, 通道] 展平 */
struct ModelOutput {
    std::size_t steps = 0;
    std::map<std::string, std::vector<float>> fields;
};

/** @brief 动作模型；Predict 由主循环的线程调用，可以长时间阻塞 */
class ActionModel {
public:
    virtual ~ActionModel() = default;
    /** @brief 推理一次；失败时抛出异常，主循环记录后继续。 */
    virtual ModelOutput Predict(const ModelInput &input) = 0;
    /** @brief 之后的调用都不会再有结果（如回放数据已用完）。 */
    virtual bool Finished() const { return false; }
};

/** @brief 主循环的计数，供日志和测试读取 */
struct BridgeStats {
    uint64_t chunks = 0;        ///< 已发布的动作段
    uint64_t failures = 0;      ///< 推理或输出转换失败的次数
    uint64_t unpaired = 0;      ///< 因找不到时间相近的状态而放弃的相机帧
    double last_inference_ms = 0.0;
    double last_pair_gap_s = 0.0;  ///< 最近一次配对的状态时间减相机帧时间
};

class Bridge {
public:
    /** @throws std::runtime_error 通道创建失败 */
    Bridge(BridgeConfig config, std::unique_ptr<ActionModel> model);
    ~Bridge();

    Bridge(const Bridge &) = delete;
    Bridge &operator=(const Bridge &) = delete;

    /** @brief 运行到 keep_running 返回 false 或模型报告 Finished；返回进程退出码。 */
    int Run(const std::function<bool()> &keep_running);

    /** @brief 处理一轮收发，最多等待 wait_ms 毫秒；供 Run 和测试调用。 */
    void Spin(int wait_ms);

    const BridgeStats &Stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/** @brief 把一次推理的输出转换成动作段的隐变量和附属关节目标；字段缺失或形状不符时抛出异常。 */
void FillChunk(const BridgeConfig &config, const ModelOutput &output, brain_link::ActionChunk &chunk);

/** @brief 按配置从机器人状态取出模型的各组状态输入；序号越界时抛出异常。 */
void BuildModelState(const BridgeConfig &config,
    const brain_link::RobotStateSample &sample,
    std::map<std::string, std::vector<float>> &state);

}  // namespace vla_runtime

#endif  // VLA_BRIDGE_H
