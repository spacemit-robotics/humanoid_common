/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file vla_bridge.h
 * @brief VLA 数据源：相机帧与机器人状态配对、调用动作模型、发布动作段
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

#include "brain_service/source.h"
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

struct ModelOutput;
using OutputMapper = std::function<motion_reference::Reference(const ModelOutput &)>;
using MapperFactory = std::function<OutputMapper(const robot_base::YamlFile &, const std::string &, int,
    motion_reference::Parameters &)>;
void RegisterOutput(const std::string &type, MapperFactory factory);

struct BridgeConfig : brain_runtime::SessionConfig {
    std::string camera_endpoint;  ///< 相机流地址（连接）
    std::string model_camera;     ///< 相机帧在模型输入中的名字
    double pair_tolerance_s = 0.05;  ///< 相机帧与配对状态的最大时间差 (s)
    std::vector<StateGroup> state;
    OutputMapper convert;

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

brain_runtime::Setup MakeSource(BridgeConfig config, std::unique_ptr<ActionModel> model);

// Shared parsing helpers for VLA configuration and its field mappers.
[[noreturn]] void Invalid(const std::string &path, const std::string &what);
std::string Required(const robot_base::YamlFile &yaml, const std::string &path);
double Positive(const robot_base::YamlFile &yaml, const std::string &path, double fallback);
std::vector<int> Indices(const robot_base::YamlFile &yaml, const std::string &path, int limit);

/** @brief 按配置从机器人状态取出模型的各组状态输入；序号越界时抛出异常。 */
void BuildModelState(const BridgeConfig &config,
    const brain_link::RobotStateSample &sample,
    std::map<std::string, std::vector<float>> &state);

}  // namespace vla_runtime

#endif  // VLA_BRIDGE_H
