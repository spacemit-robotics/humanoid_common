/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file arm_tracking_qp.h
 * @brief 手臂末端跟踪的二次规划求解
 */

#ifndef ARM_TRACKING_QP_H
#define ARM_TRACKING_QP_H

#include <Eigen/Core>

namespace visual_grasp {
// Short-horizon joint-space tracking of one tool pose, posed as a QP over the
// joint accelerations at a few future instants. Velocity, acceleration, jerk
// and joint-range limits are constraints of the same problem, so the first
// acceleration already accounts for the braking that follows it.
struct TrackingQpInput {
    using Joints = Eigen::Matrix<double, 7, 1>;
    using Task = Eigen::Matrix<double, 6, 1>;
    Eigen::Matrix<double, 6, 7> jacobian;  // position rows [m], attitude rows scaled
    Task error = Task::Zero();  // desired minus current tool pose
    Task target_velocity = Task::Zero();  // target motion seen from the robot base
    double sway_power = 0.;  // mean square speed of the base part [m^2/s^2]
    Joints position, velocity, acceleration;  // last issued command state
    Joints nominal_velocity = Joints::Zero();  // redundant motion follows this
    Joints lower, upper;  // joint range
    double dt = .01, max_velocity = .35, max_acceleration = .8, max_jerk = 5.;
    int max_iterations = 50;  // outer solver iterations
};
struct TrackingQpResult {
    bool valid = false;
    const char *failure = "";
    TrackingQpInput::Joints acceleration = TrackingQpInput::Joints::Zero();
    int iterations = 0;  // zero: the unconstrained optimum was already feasible
    // Set when the solver did not finish. The step is then the unconstrained
    // optimum clamped per joint. It keeps every limit but may bend the path.
    const char *clamped = "";
};
TrackingQpResult SolveTrackingQp(const TrackingQpInput &);
}  // namespace visual_grasp
#endif
