/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file gripper_position_command.h
 * @brief 按固定速度推进夹爪位置命令
 */

#ifndef GRIPPER_POSITION_COMMAND_H
#define GRIPPER_POSITION_COMMAND_H
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace visual_grasp {
// Simulation proxy only. 60 mm half-stroke in 0.7 s is an explicit command
// shaping assumption, not identified physical linkage/firmware dynamics.
class GripperPositionCommand {
public:
    static constexpr double kSpeedMPerS = .06 / .7;
    explicit GripperPositionCommand(double initial = 0.) : value_(initial) {
        if (!std::isfinite(initial) || initial < -.06 || initial > 0.)
            throw std::invalid_argument("invalid proxy gripper initial command");
    }
    bool Advance(double target, double dt) {
        if (!std::isfinite(target) || target < -.06 || target > 0. || !std::isfinite(dt) ||
            dt <= 0. || dt > .05)
            return false;
        value_ += std::clamp(target - value_, -kSpeedMPerS * dt, kSpeedMPerS * dt);
        return true;
    }
    double Value() const { return value_; }

private:
    double value_ = 0.;
};
}  // namespace visual_grasp
#endif
