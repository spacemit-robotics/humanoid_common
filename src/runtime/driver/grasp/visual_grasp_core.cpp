/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file visual_grasp_core.cpp
 * @brief 视觉夹取的相机投影、对准、接触和负载判据
 */

#include "visual_grasp_core.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace visual_grasp {
double RigidPointVerticalBound(double delta_z, const std::array<double, 9> &measured,
    const std::array<double, 9> &command, double radius) {
    if (!std::isfinite(delta_z) || !std::isfinite(radius) || radius < 0. ||
        !std::all_of(measured.begin(), measured.end(), [](double v) { return std::isfinite(v); }) ||
        !std::all_of(command.begin(), command.end(), [](double v) { return std::isfinite(v); }))
        return std::numeric_limits<double>::quiet_NaN();
    return delta_z -
        radius *
        std::hypot(std::hypot(command[6] - measured[6], command[7] - measured[7]),
            command[8] - measured[8]);
}
bool LiftStartGate::Observe(bool eligible, double bound, double dt, double tolerance) {
    if (!eligible || !std::isfinite(bound) || !std::isfinite(dt) || dt <= 0. || dt > .05 ||
        !std::isfinite(tolerance) || tolerance < 0. || tolerance > .002) {
        have_previous_ = false;
        ready_time_ = 0.;
        return false;
    }
    if (have_previous_ && bound >= -.0005 && bound >= previous_ - tolerance)
        ready_time_ += dt;
    else
        ready_time_ = 0.;
    // Compare with the peak over the current qualification interval, not the
    // previous tick: many small downward steps cannot bypass the tolerance.
    previous_ = ready_time_ > 0. ? std::max(previous_, bound) : bound;
    have_previous_ = true;
    // Only duration accounting tolerates floating-point round-off.
    return ready_time_ >= .03 - 1e-12;
}

void StationaryTargetEstimate::Observe(
    std::uint64_t sequence, bool valid, const std::array<double, 3> &center) {
    if (frozen_ || sequence <= sequence_) return;
    sequence_ = sequence;
    if (!valid ||
        !std::all_of(center.begin(), center.end(), [](double x) { return std::isfinite(x); })) {
        count_ = 0;
        index_ = 0;
        ready_ = false;
        return;
    }
    window_[index_] = center;
    index_ = (index_ + 1) % 5;
    count_ = std::min(5, count_ + 1);
    center_ = window_[0];
    for (int k = 1; k < count_; ++k)
        for (int i = 0; i < 3; ++i)
            center_[i] += (window_[k][i] - window_[0][i]) / count_;
    ready_ = count_ == 5;
    for (int k = 0; k < count_; ++k)
        if (std::hypot(std::hypot(window_[k][0] - center_[0], window_[k][1] - center_[1]),
                window_[k][2] - center_[2]) > .005)
            ready_ = false;
}
bool PayloadLoadGate::Observe(bool closed, bool bilateral, bool lifting, double tcp_rise_m) {
    if (!closed)
        loaded_ = false;
    else if (bilateral && lifting && std::isfinite(tcp_rise_m) && tcp_rise_m >= .008)
        loaded_ = true;
    return loaded_;
}
bool ContactTransferGate::Observe(bool bilateral, bool bridge_safe, double dt, bool plan_ready) {
    if (!bilateral || !bridge_safe || !std::isfinite(dt) || dt <= 0. || dt > .05) {
        safe_time_ = 0.;
        return false;
    }
    safe_time_ += dt;
    return plan_ready && safe_time_ >= .15 - 1e-9;
}

void WristAlignmentGate::Observe(std::uint64_t sequence, bool eligible, double error_px) {
    if (!eligible || !std::isfinite(error_px) || error_px < 0.) {
        Reset();
        sequence_ = std::max(sequence_, sequence);
        return;
    }
    if (sequence <= sequence_) return;
    sequence_ = sequence;
    if (error_px < 3.) {
        good_ = std::min(good_ + 1, 3);
        bad_ = 0;
    } else {
        bad_ = std::min(bad_ + 1, 2);
        good_ = 0;
    }
}
namespace {

bool Finite(double value) {
    return std::isfinite(value);
}

}  // namespace

bool PassTableClearance(double tcp_z, double gripper_lowest_z, const SafetyConfig &config) {
    if (!Finite(tcp_z) || !Finite(gripper_lowest_z) || !Finite(config.table_top_z) ||
        !Finite(config.minimum_clearance) || config.minimum_clearance < 0.0)
        return false;
    const double minimum_z = std::min(tcp_z, gripper_lowest_z);
    return minimum_z >= config.table_top_z + config.minimum_clearance;
}

std::array<double, 3> OpticalToWorld(
    const CameraCalibration &camera, const std::array<double, 3> &point) {
    const auto &r = camera.rotation;
    return {camera.position[0] + r[0] * point[0] - r[1] * point[1] - r[2] * point[2],
        camera.position[1] + r[3] * point[0] - r[4] * point[1] - r[5] * point[2],
        camera.position[2] + r[6] * point[0] - r[7] * point[1] - r[8] * point[2]};
}

PixelObservation ProjectWorld(const CameraCalibration &camera, const std::array<double, 3> &world) {
    const auto &r = camera.rotation;
    const double x = world[0] - camera.position[0], y = world[1] - camera.position[1],
                z = world[2] - camera.position[2];
    const double depth = -(r[2] * x + r[5] * y + r[8] * z);
    if (!Finite(depth) || depth <= 1e-6 || camera.fx <= 0. || camera.fy <= 0.) return {};
    return {true, camera.cx + camera.fx * (r[0] * x + r[3] * y + r[6] * z) / depth,
        camera.cy - camera.fy * (r[1] * x + r[4] * y + r[7] * z) / depth, 0., 1.};
}

}  // namespace visual_grasp
