/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file ompl_arm_planner.h
 * @brief 用 OMPL 规划手臂关节路径
 */

#ifndef OMPL_ARM_PLANNER_H
#define OMPL_ARM_PLANNER_H

#include "mujoco_grasp_kinematics.h"
#include <string>
#include <vector>
#include <functional>

namespace visual_grasp {

struct OmplPathResult {
    bool valid = false;
    std::string failure;
    std::vector<ArmJoints> waypoints;
    double minimum_clearance_m = 0.0;
};

using JointBounds = std::array<std::array<double, 2>, 7>;
using JointValidity = std::function<bool(const ArmJoints &, double *)>;
using CancelPlanning = std::function<bool()>;
// Remove only duplicate/collinear interior vertices, never real corners.
// Callers must still validate the resulting edges before execution.
JointPath CompactCollinearJointPath(const JointPath &);
// The callback is also used to validate every edge at <= 0.008 rad spacing.
OmplPathResult PlanOmplJointPath(const JointBounds &, const ArmJoints &start, const ArmJoints &goal,
    const JointValidity &, double timeout_s, const CancelPlanning &cancel = {});

struct ArmPathOptions {
    bool near_object = false;
    bool cartesian = false;
    bool holding_object = false;
    double corridor_radius_m = .025;
    double rotation_tolerance_rad = .12;
};

// OMPL is used for joint-space path search. MuJoCo remains the authoritative
// geometry/collision model; ArmKinematics supplies the model-specific state
// validity callback and joint bounds.
class OmplArmPlanner {
public:
    OmplArmPlanner(const mjModel *model, ArmKinematics &arm);

    OmplPathResult Plan(const mjData *data, const ArmJoints &start, const ArmJoints &goal,
        double clearance_m, double timeout_s, const CancelPlanning &cancel = {},
        const ArmPathOptions &options = {}) const;

private:
    const mjModel *model_ = nullptr;
    ArmKinematics *arm_ = nullptr;
};

}  // namespace visual_grasp

#endif  // OMPL_ARM_PLANNER_H
