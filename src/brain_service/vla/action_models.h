/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file action_models.h
 * @brief VLA 数据源可用的动作模型：VLA 推理库和动作段回放
 */

#ifndef ACTION_MODELS_H
#define ACTION_MODELS_H

#include <memory>
#include <string>

#include "robot_base.h"
#include "vla_bridge.h"

namespace vla_runtime {

/** @brief 当前构建是否链接了 VLA 推理库。 */
bool HasInferenceLibrary();

/**
 * @brief 按 YAML 的 vla_runtime.model 加载 VLA 推理库的模型
 *
 * 相对路径按 robot_base.robot_dir 解析。构建未链接推理库、配置缺失或加载失败时抛出异常。
 */
std::unique_ptr<ActionModel> LoadInferenceModel(const robot_base::YamlFile &yaml);

/** @brief 按 model.warmup 配置做一次离线推理，校验并丢弃结果。未配置时返回 false。 */
bool WarmupInferenceModel(const robot_base::YamlFile &yaml, const BridgeConfig &config, ActionModel &model);

/**
 * @brief 按顺序回放 NPZ 文件中记录的动作段，不看输入
 *
 * 文件中每个数组是一个输出字段，形状为 [段数, 步数, 通道数] 的 float32，各字段的段数和
 * 步数相同。每次 Predict 返回下一段，用完后 Finished() 为 true。
 * @param latency_ms 每次 Predict 的耗时 (ms)，用于模拟推理延迟
 */
std::unique_ptr<ActionModel> LoadReplayModel(const std::string &npz_path, double latency_ms);

}  // namespace vla_runtime

#endif  // ACTION_MODELS_H
