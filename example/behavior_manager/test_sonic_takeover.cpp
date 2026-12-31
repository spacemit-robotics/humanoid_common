/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_sonic_takeover.cpp
 * @brief 上肢被外部接管时的参考替换测试
 */

#include "policy_adapter/sonic_applied_reference.h"

#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using behavior_manager::policy_adapter::SonicAppliedReference;
using behavior_manager::policy_adapter::SonicAppliedReferenceConfig;

void Require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

void RequireRejected(const std::function<void()> &operation, const std::string &message) {
    try {
        operation();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error(message);
}

void TestAppliedReference() {
    constexpr int kJoints = 28;
    constexpr int kFrames = 10;
    constexpr int kPosition = 4;
    constexpr int kVelocity = kPosition + kJoints * kFrames;
    SonicAppliedReferenceConfig config;
    config.enabled = true;
    std::vector<int> mapping;
    for (int joint = 0; joint < kJoints; ++joint) {
        config.joint_names.push_back("joint_" + std::to_string(joint));
        mapping.push_back(kJoints - 1 - joint);
    }
    config.joint_names[14] = "left_shoulder_pitch_joint";
    config.joint_names[13] = "head_pitch_joint";
    config.allowed_joints = {config.joint_names[14], config.joint_names[13]};
    SonicAppliedReference reference(config, mapping, kJoints, kFrames);

    robot_base::RobotData robot;
    robot.num_dof = kJoints;
    robot.external_joint_mask = (uint64_t{1} << 14) | (uint64_t{1} << 13) | 1;  // Joint 0 is not allowed.
    robot.applied_target_pos.assign(kJoints, -0.9);
    robot.applied_target_pos[14] = 0.7;
    robot.applied_target_pos[13] = 0.2;
    const std::vector<float> original(1742, 0.5F);
    std::vector<float> values;
    const auto apply = [&](double elapsed_s) {
        values = original;
        reference.Apply(robot, elapsed_s, &values);
    };

    apply(0.0);
    Require(values == original, "takeover must start from the previous reference");
    apply(0.125);
    // Robot joint 14 is model joint 13.
    Require(std::abs(values[kPosition + 13] - 0.6F) < 1e-6F && values[kVelocity + 13] == 0.25F,
        "takeover must blend position and velocity together");
    apply(0.25);
    auto held = original;
    for (int frame = 0; frame < kFrames; ++frame) {
        held[kPosition + kJoints * frame + 13] = 0.7F;
        held[kPosition + kJoints * frame + 14] = 0.2F;
        held[kVelocity + kJoints * frame + 13] = 0.0F;
        held[kVelocity + kJoints * frame + 14] = 0.0F;
    }
    Require(values == held, "only the allowed joints under takeover may change");

    robot.applied_target_pos[14] = std::numeric_limits<double>::infinity();
    RequireRejected([&] { apply(0.27); }, "an infinite target was accepted");
    Require(values == original, "a rejected target modified the reference");
    robot.applied_target_pos[14] = 0.7;
    RequireRejected([&] { apply(0.1); }, "time moving backwards was accepted");
    values.resize(100);
    RequireRejected([&] { reference.Apply(robot, 0.27, &values); }, "a truncated reference was accepted");

    robot.external_joint_mask = 0;
    robot.applied_target_pos.clear();
    apply(0.3);
    Require(values == held, "release must blend back from the held target");
    apply(0.55);
    Require(values == original, "release did not return to the previous reference");
    robot.external_joint_mask = uint64_t{1} << 14;
    RequireRejected([&] { apply(0.56); }, "takeover without applied targets was accepted");
    robot.external_joint_mask = 0;
    reference.Reset();
    apply(0.0);
    Require(values == original, "a reset reference changed without takeover");

    const auto create = [&](const SonicAppliedReferenceConfig &settings, const std::vector<int> &map) {
        SonicAppliedReference(settings, map, kJoints, kFrames);
    };
    auto invalid = config;
    invalid.joint_names[0] = "left_hip_pitch_joint";
    invalid.allowed_joints = {"left_hip_pitch_joint"};
    RequireRejected([&] { create(invalid, mapping); }, "a leg joint was accepted");
    invalid = config;
    invalid.allowed_joints.push_back(invalid.allowed_joints.front());
    RequireRejected([&] { create(invalid, mapping); }, "a repeated joint was accepted");
    invalid = config;
    invalid.allowed_joints = {"right_wrist_yaw_joint"};
    RequireRejected([&] { create(invalid, mapping); }, "an undeclared joint was accepted");
    auto invalid_mapping = mapping;
    invalid_mapping[0] = invalid_mapping[1];
    RequireRejected([&] { create(config, invalid_mapping); }, "a repeated mapping was accepted");
}

}  // namespace

int main() {
    try {
        TestAppliedReference();
    } catch (const std::exception &error) {
        std::cerr << "sonic takeover test failed: " << error.what() << std::endl;
        return 1;
    }
    std::cout << "sonic takeover test passed" << std::endl;
    return 0;
}
