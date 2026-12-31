/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file visual_grasp_core.h
 * @brief 视觉夹取的相机投影、对准、接触和负载判据
 */

#ifndef VISUAL_GRASP_CORE_H
#define VISUAL_GRASP_CORE_H

#include <array>
#include <cstdint>

namespace visual_grasp {

struct PixelObservation {
    bool valid = false;
    double u = 0.0;
    double v = 0.0;
    double area_px = 0.0;
    double confidence = 0.0;
    bool bounds_valid = false;
    std::array<double, 4> bounds = {};  // pixel-centre min u,v,max u,v
};

struct SafetyConfig {
    double table_top_z = 0.90;
    double minimum_clearance = 0.03;
};

// Capture-time world pose uses MuJoCo/OpenGL axes; pixels use optical axes.
struct CameraCalibration {
    double fx = 0., fy = 0., cx = 0., cy = 0.;
    std::array<double, 3> position = {};
    std::array<double, 9> rotation = {};
};

struct WristTarget {
    bool valid = false;
    double error_px = 0.;
    std::array<double, 3> world = {};
};

// Noise filtering for endpoint decisions only; never debounce a safety stop.
class WristAlignmentGate {
public:
    void Observe(std::uint64_t sequence, bool eligible, double error_px);
    void Reset() { good_ = bad_ = 0; }
    int GoodFrames() const { return good_; }
    bool NeedsCorrection() const { return bad_ >= 2; }

private:
    std::uint64_t sequence_ = 0;
    int good_ = 0, bad_ = 0;
};

// Contact persistence must coincide with a safe measured/command bridge.
// This only qualifies the transition; online swept checks remain mandatory.
class ContactTransferGate {
public:
    bool Observe(bool bilateral, bool bridge_safe, double dt, bool plan_ready = true);
    double SafeTime() const { return safe_time_; }

private:
    double safe_time_ = 0.;
};

// Additional lift-start eligibility, not a collision check or safety bypass.
// bound is the minimum command-minus-measured vertical displacement of any
// rigid point within a declared TCP-centred radius. No object truth input.
double RigidPointVerticalBound(double delta_z, const std::array<double, 9> &measured,
    const std::array<double, 9> &command, double radius);
class LiftStartGate {
public:
    // drop_tolerance bounds the cumulative drop from the highest value. Zero
    // requires a monotonic rise. The -0.5 mm floor and the 30 ms observation
    // duration apply in both cases.
    bool Observe(bool eligible, double bound_m, double dt, double regression_tolerance_m = 0.);

private:
    bool have_previous_ = false;
    double previous_ = 0., ready_time_ = 0.;
};

// Eligibility for nominal payload feed-forward, never a grasp-success test.
// Measured TCP rise is encoder/FK based; no object ground-truth position.
class PayloadLoadGate {
public:
    bool Observe(bool closed, bool bilateral, bool lifting, double tcp_rise_m);

private:
    bool loaded_ = false;
};

// Static tabletop benchmark: acquire before arm occlusion, then explicitly
// freeze at handoff. Not a moving-object tracker or an occlusion classifier.
class StationaryTargetEstimate {
public:
    void Observe(std::uint64_t sequence, bool valid, const std::array<double, 3> &center);
    bool Ready() const { return ready_; }
    bool Freeze() {
        if (!Ready()) return false;
        frozen_ = true;
        return true;
    }
    const std::array<double, 3> &Center() const { return center_; }

private:
    std::array<double, 3> center_{};
    std::array<std::array<double, 3>, 5> window_{};
    std::uint64_t sequence_ = 0;
    int count_ = 0, index_ = 0;
    bool frozen_ = false, ready_ = false;
};

std::array<double, 3> OpticalToWorld(
    const CameraCalibration &camera, const std::array<double, 3> &point);
PixelObservation ProjectWorld(const CameraCalibration &camera, const std::array<double, 3> &world);
bool PassTableClearance(double tcp_z, double gripper_lowest_z, const SafetyConfig &config);

}  // namespace visual_grasp

#endif  // VISUAL_GRASP_CORE_H
