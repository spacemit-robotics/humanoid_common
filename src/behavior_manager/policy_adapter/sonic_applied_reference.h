/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file sonic_applied_reference.h
 * @brief 上肢被外部接管时，用实际下发的目标替换 SONIC 的上肢参考
 */

#ifndef SONIC_APPLIED_REFERENCE_H
#define SONIC_APPLIED_REFERENCE_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "robot_base.h"

namespace behavior_manager {
namespace policy_adapter {

struct SonicAppliedReferenceConfig {
    bool enabled = false;
    std::vector<std::string> joint_names;     ///< 全部关节，SDK 顺序
    std::vector<std::string> allowed_joints;  ///< 可以替换参考的关节，仅限头部和双臂
};

/**
 * @brief 把接管关节的参考换成实际下发的目标
 *
 * 上肢由执行端接管后，动作目录中的参考与手臂的实际位置不再一致，策略会按错误的参考
 * 保持平衡。这里只改写 reference_obs 中的关节位置和速度：各未来帧都取当前目标，速度取零。
 * 接管和交还各用 kBlendS 过渡。传感器状态和策略动作不变。
 */
class SonicAppliedReference {
public:
    /**
     * @param model_to_robot 模型关节到机器人关节的映射；空表示顺序一致
     * @throws std::invalid_argument 关节配置或映射不合法
     */
    SonicAppliedReference(const SonicAppliedReferenceConfig &config,
        std::vector<int> model_to_robot, int joint_count, int frames)
        : joint_count_(joint_count), frames_(frames), model_to_robot_(std::move(model_to_robot)) {
        if (joint_count_ <= 0 || joint_count_ > 64 || frames_ <= 0 ||
            config.joint_names.size() != static_cast<std::size_t>(joint_count_) ||
            config.allowed_joints.empty()) {
            throw std::invalid_argument("SONIC applied_reference has invalid dimensions or no allowed joints");
        }
        if (model_to_robot_.empty()) {
            for (int joint = 0; joint < joint_count_; ++joint) model_to_robot_.push_back(joint);
        }
        CheckMapping();
        for (const auto &name : config.allowed_joints) {
            const auto found = std::find(config.joint_names.begin(), config.joint_names.end(), name);
            if (!IsUpperJoint(name) || found == config.joint_names.end() ||
                std::count(config.joint_names.begin(), config.joint_names.end(), name) != 1) {
                throw std::invalid_argument("SONIC applied_reference accepts unique arm and head joints only: " +
                    name);
            }
            const uint64_t bit = uint64_t{1} << (found - config.joint_names.begin());
            if (allowed_mask_ & bit) {
                throw std::invalid_argument("SONIC applied_reference repeats joint " + name);
            }
            allowed_mask_ |= bit;
        }
        states_.resize(joint_count_);
    }

    void Reset() {
        std::fill(states_.begin(), states_.end(), State{});
        last_time_ = -1.0;
    }

    /**
     * @brief 改写 reference_obs；没有接管且过渡已结束的关节保持原值
     *
     * @param elapsed_s RL 时间，不得倒退
     * @throws std::invalid_argument 时间、长度或目标不合法，此时 reference 不变
     */
    void Apply(const robot_base::RobotData &robot, double elapsed_s, std::vector<float> *reference) {
        const std::size_t block = static_cast<std::size_t>(frames_) * joint_count_;
        if (!std::isfinite(elapsed_s) || elapsed_s < 0.0 || elapsed_s < last_time_ ||
            reference->size() < kModeDim + 2 * block) {
            throw std::invalid_argument("SONIC applied_reference received invalid time or input size");
        }
        const uint64_t mask = robot.external_joint_mask & allowed_mask_;
        CheckTargets(robot, mask);
        for (int joint = 0; joint < joint_count_; ++joint) {
            State &state = states_[joint];
            const bool active = (mask & (uint64_t{1} << joint)) != 0;
            state.weight = Weight(state, elapsed_s);
            if (active != state.active) {
                state.from = state.weight;
                state.begin = elapsed_s;
                state.active = active;
            }
            if (active) state.target = robot.applied_target_pos[joint];
        }
        for (int joint = 0; joint < joint_count_; ++joint) {
            const State &state = states_[model_to_robot_[joint]];
            if (state.weight == 0.0) continue;
            for (int frame = 0; frame < frames_; ++frame) {
                float &position = (*reference)[kModeDim + frame * joint_count_ + joint];
                float &velocity = (*reference)[kModeDim + block + frame * joint_count_ + joint];
                position = static_cast<float>((1.0 - state.weight) * position + state.weight * state.target);
                velocity = static_cast<float>((1.0 - state.weight) * velocity);
            }
        }
        last_time_ = elapsed_s;
    }

private:
    static constexpr std::size_t kModeDim = 4;  // reference_obs starts with the encoder mode.
    static constexpr double kBlendS = 0.25;

    struct State {
        bool active = false;
        double from = 0.0;    // Weight when ownership last changed.
        double begin = 0.0;
        double weight = 0.0;
        double target = 0.0;  // Kept after release to blend back from.
    };

    static double Weight(const State &state, double elapsed_s) {
        const double x = std::clamp((elapsed_s - state.begin) / kBlendS, 0.0, 1.0);
        const double blend = x * x * (3.0 - 2.0 * x);
        return state.from + ((state.active ? 1.0 : 0.0) - state.from) * blend;
    }

    static bool IsUpperJoint(const std::string &name) {
        if (name == "head_yaw_joint" || name == "head_pitch_joint") return true;
        for (const char *side : {"left_", "right_"}) {
            for (const char *joint : {"shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint",
                    "elbow_joint", "wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint"}) {
                if (name == std::string(side) + joint) return true;
            }
        }
        return false;
    }

    void CheckMapping() const {
        std::vector<bool> seen(joint_count_, false);
        bool valid = model_to_robot_.size() == seen.size();
        for (const int joint : model_to_robot_) {
            valid = valid && joint >= 0 && joint < joint_count_ && !seen[joint];
            if (valid) seen[joint] = true;
        }
        if (!valid) {
            throw std::invalid_argument("SONIC applied_reference requires the model to drive every joint once");
        }
    }

    void CheckTargets(const robot_base::RobotData &robot, uint64_t mask) const {
        if (mask == 0) return;
        if (robot.num_dof != joint_count_ ||
            robot.applied_target_pos.size() != static_cast<std::size_t>(joint_count_)) {
            throw std::invalid_argument("SONIC applied_reference is missing the applied joint targets");
        }
        for (int joint = 0; joint < joint_count_; ++joint) {
            const double target = robot.applied_target_pos[joint];
            if ((mask & (uint64_t{1} << joint)) != 0 &&
                !(std::abs(target) <= std::numeric_limits<float>::max())) {
                throw std::invalid_argument("SONIC applied_reference received a non-finite target");
            }
        }
    }

    int joint_count_;
    int frames_;
    std::vector<int> model_to_robot_;
    uint64_t allowed_mask_ = 0;
    std::vector<State> states_;  // Indexed by robot joint.
    double last_time_ = -1.0;
};

}  // namespace policy_adapter
}  // namespace behavior_manager

#endif  // SONIC_APPLIED_REFERENCE_H
