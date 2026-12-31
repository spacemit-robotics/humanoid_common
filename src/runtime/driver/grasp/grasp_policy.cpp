/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file grasp_policy.cpp
 * @brief 双臂抓放任务的配置、状态，以及各阶段的速度、龄期和放行判据
 */

#include "grasp_policy.h"

#include "visual_grasp_core.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace visual_grasp {
namespace {
void Require(bool valid, const char *field) {
    if (!valid) throw std::invalid_argument(std::string("visual_grasp: invalid ") + field);
}
bool Within(double value, double low, double high) {
    return std::isfinite(value) && value >= low && value <= high;
}
bool Positive(double value) { return std::isfinite(value) && value > 0.; }
bool Fresh(bool valid, double age, double limit) {
    return valid && std::isfinite(age) && age >= 0. && age <= limit;
}
}  // namespace

void ValidateConfig(const Config &c) {
    Require(Positive(c.min_depth_m) && c.min_depth_m < 6., "min_depth_m");
    Require(std::isfinite(c.table_top_z), "table_top_z");
    Require(std::isnan(c.placement_surface_z) ||
                (std::isfinite(c.placement_surface_z) && c.placement_surface_z >= c.table_top_z),
        "placement_surface_z");
    Require(Positive(c.object_height_m), "object_height_m");
    Require(Within(c.payload_mass_kg, 0., 1.5), "payload_mass_kg");
    Require(Positive(c.approach_height_m), "approach_height_m");
    Require(Positive(c.lift_height_m), "lift_height_m");
    Require(Positive(c.lift_success_height_m), "lift_success_height_m");
    Require(Positive(c.minimum_clearance_m), "minimum_clearance_m");
    Require(Positive(c.grasp_clearance_m), "grasp_clearance_m");
    // The fingers reach 35 mm below the TCP.
    Require(std::isfinite(c.grasp_height_m) && c.grasp_height_m >= .035 + c.grasp_clearance_m,
        "grasp_height_m");
    Require(Within(c.close_target, -.06, 0.), "close_target");
    Require(Within(c.open_target, -.06, 0.), "open_target");
    Require(Positive(c.target_age_limit_s), "target_age_limit_s");
    Require(Positive(c.head_target_age_limit_s), "head_target_age_limit_s");
    Require(Positive(c.align_target_age_limit_s), "align_target_age_limit_s");
    Require(Positive(c.image_center_tolerance_px), "image_center_tolerance_px");
    Require(Positive(c.head_align_gain), "head_align_gain");
    Require(c.arm_kp.empty() || c.arm_kp.size() == 7, "arm_kp");
    Require(c.arm_kd.size() == c.arm_kp.size(), "arm_kd");
    for (double gain : c.arm_kp) Require(Positive(gain), "arm_kp");
    for (double gain : c.arm_kd) Require(Positive(gain), "arm_kd");
    Require(Positive(c.joint_speed_rad_s) && c.joint_speed_rad_s <= kMaxJointSpeedRadS,
        "joint_speed_rad_s");
    Require(Within(c.clear_table_speed_rad_s, .08, .2), "clear_table_speed_rad_s");
    Require(Within(c.cruise_accel_rad_s2, 0., .6), "cruise_accel_rad_s2");
    Require(Within(c.approach_step_m, kLastApproachStepM, .08), "approach_step_m");
    Require(Within(c.lower_step_m, kLastLowerStepM, .05), "lower_step_m");
    Require(Within(c.readiness_tolerance_m, 0., .002), "readiness_tolerance_m");
    Require(Positive(c.release_tcp_speed_limit_m_s), "release_tcp_speed_limit_m_s");
    Require(Within(c.release_motion_wait_s, 0., c.phase_timeout_s), "release_motion_wait_s");
    Require(Positive(c.control_period_s) && c.control_period_s <= .02, "control_period_s");
    Require(Positive(c.phase_timeout_s), "phase_timeout_s");
    Require(Positive(c.planner_timeout_s), "planner_timeout_s");
    Require(Positive(c.route_planner_timeout_s), "route_planner_timeout_s");
}

const char *PhaseName(Phase phase) {
    switch (phase) {
        case Phase::IDLE: return "IDLE";
        case Phase::SETTLE: return "SETTLE";
        case Phase::OBSERVE: return "OBSERVE";
        case Phase::HEAD_ALIGN: return "HEAD_ALIGN";
        case Phase::SIDE_EXTEND: return "SIDE_EXTEND";
        case Phase::CLEAR_TABLE: return "CLEAR_TABLE";
        case Phase::PREGRASP: return "PREGRASP";
        case Phase::WRIST_ALIGN: return "WRIST_ALIGN";
        case Phase::APPROACH: return "APPROACH";
        case Phase::CLOSE_PREPARE: return "CLOSE_PREPARE";
        case Phase::CLOSE: return "CLOSE";
        case Phase::LIFT_VERIFY: return "LIFT_VERIFY";
        case Phase::PLACE_TRANSIT: return "PLACE_TRANSIT";
        case Phase::PLACE_LOWER: return "PLACE_LOWER";
        case Phase::RELEASE: return "RELEASE";
        case Phase::RETREAT: return "RETREAT";
        case Phase::PARK_ARM: return "PARK_ARM";
        case Phase::PLACE_VERIFY: return "PLACE_VERIFY";
        case Phase::WITHDRAW: return "WITHDRAW";
        case Phase::HAND_BACK: return "HAND_BACK";
        case Phase::DONE: return "DONE";
        case Phase::ABORT: return "ABORT";
    }
    return "UNKNOWN";
}

bool IsCarrying(Phase phase) {
    return phase == Phase::LIFT_VERIFY || phase == Phase::PLACE_TRANSIT ||
        phase == Phase::PLACE_LOWER;
}
bool IsNearObject(Phase phase) {
    return IsCarrying(phase) || phase == Phase::WRIST_ALIGN || phase == Phase::APPROACH ||
        phase == Phase::RETREAT || phase == Phase::WITHDRAW;
}
bool RequiresFreshCamera(Phase phase) {
    return IsCarrying(phase) || phase == Phase::OBSERVE || phase == Phase::HEAD_ALIGN ||
        phase == Phase::WRIST_ALIGN || phase == Phase::APPROACH ||
        phase == Phase::CLOSE_PREPARE || phase == Phase::PLACE_VERIFY;
}
double CameraAgeLimit(Phase phase, const Config &config) {
    if (phase == Phase::OBSERVE || phase == Phase::HEAD_ALIGN)
        return config.head_target_age_limit_s;
    if (phase == Phase::WRIST_ALIGN || phase == Phase::APPROACH || phase == Phase::CLOSE_PREPARE)
        return config.align_target_age_limit_s;
    return config.target_age_limit_s;
}
double ObservationAge(double now, double capture_time) {
    if (!std::isfinite(now) || !std::isfinite(capture_time) || capture_time < 0.)
        return Status::kNever;
    return std::max(0., now - capture_time);
}

bool UsesPoseServo(Phase phase, bool endpoint_correction) {
    switch (phase) {
        case Phase::SIDE_EXTEND:
        case Phase::CLEAR_TABLE:
        case Phase::WRIST_ALIGN:
        case Phase::APPROACH:
        case Phase::LIFT_VERIFY:
        case Phase::PLACE_TRANSIT:
        case Phase::PLACE_LOWER:
        case Phase::RETREAT:
        case Phase::PARK_ARM:
        case Phase::WITHDRAW:
            return true;
        case Phase::PREGRASP:
            return endpoint_correction;
        default:
            return false;
    }
}
bool UsesSmoothPathClock(Phase phase, bool endpoint_correction) {
    return UsesPoseServo(phase, endpoint_correction) && phase != Phase::WRIST_ALIGN &&
        phase != Phase::APPROACH;
}
bool UsesPathExecutionBudget(Phase phase) {
    return phase == Phase::CLEAR_TABLE || phase == Phase::PARK_ARM;
}
double PlanningExecutionBudget(Phase phase, const Config &config, double elapsed_s) {
    if (phase != Phase::PARK_ARM) return config.phase_timeout_s;
    // Reserve settling and tick rounding inside the cap of ArmExecutionBudget,
    // which is three phase timeouts.
    if (!std::isfinite(elapsed_s) || elapsed_s < 0.) return 0.;
    return std::max(0., 3. * config.phase_timeout_s - elapsed_s - 2.5);
}
double NominalPathSpeed(Phase phase, bool endpoint_correction, const Config &config) {
    const double limit = config.joint_speed_rad_s;
    switch (phase) {
        // This transition carries the peak of the foot slip.
        case Phase::CLEAR_TABLE: return std::min(config.clear_table_speed_rad_s, limit);
        // An empty arm folding next to the body needs less compensation reserve.
        case Phase::PARK_ARM: return std::min(.3, limit);
        // The rest of the joint speed is left for the sway of the floating base.
        case Phase::SIDE_EXTEND:
        case Phase::RETREAT:
        case Phase::WITHDRAW: return std::min(.25, limit);
        case Phase::PREGRASP: return endpoint_correction ? std::min(.25, limit) : limit;
        default: return limit;
    }
}
double PlanningJointMargin(Phase phase, bool holding) {
    return !holding && (phase == Phase::RETREAT || phase == Phase::PREGRASP) ? .08 : 0.;
}
double PlanningTravelClearance(const Config &config) {
    // Reserve 20 mm for base motion and tracking error. Execution still checks
    // the configured clearance on every control tick.
    return config.minimum_clearance_m + .02;
}
double NextDescentHeight(double from_z, double floor_z, double step_m, double last_step_m) {
    if (step_m <= last_step_m) return std::max(floor_z, from_z - step_m);
    // The height above the last segment is split evenly, up to 10% over step_m,
    // and the last segment may be 20% longer, so tracking error adds no tiny steps.
    const double upper = from_z - floor_z - last_step_m;
    if (upper <= .2 * last_step_m) return floor_z;
    return from_z - upper / std::max(1., std::ceil(upper / step_m - .1));
}

double PlacementSurfaceZ(const Config &config) {
    return std::isnan(config.placement_surface_z) ? config.table_top_z : config.placement_surface_z;
}
double PlacementObjectCenterZ(const Config &config) {
    // Release 12 mm above the support. The margin covers tracking error, drift
    // of the held object and its tilt for this cube.
    return PlacementSurfaceZ(config) + .5 * config.object_height_m + .012;
}
std::array<double, 3> PlacementRetreatGoal(const std::array<double, 3> &high, double base_yaw) {
    auto goal = high;
    goal[0] -= .16 * std::cos(base_yaw);
    goal[1] -= .16 * std::sin(base_yaw);
    return goal;
}

const char *AlignmentBlockReason(const Status &s, const Config &config) {
    if (!s.target_valid) return "BLOCK_TARGET_INVALID";
    if (!Fresh(true, s.target_age_s, config.align_target_age_limit_s)) return "BLOCK_TARGET_AGE";
    if (!Within(s.target_error_px, 0., config.image_center_tolerance_px))
        return "BLOCK_TARGET_ALIGNMENT";
    return "";
}
const char *CloseBlockReason(const Status &s, const Config &config) {
    if (!s.target_locked) return "BLOCK_TARGET_NOT_LOCKED";
    const char *alignment = AlignmentBlockReason(s, config);
    if (*alignment) return alignment;
    if (!PassTableClearance(
            s.tcp_z, s.gripper_lowest_z, {config.table_top_z, config.grasp_clearance_m}))
        return "BLOCK_TABLE_CLEARANCE";
    if (std::abs(s.tcp_z - (config.table_top_z + config.grasp_height_m)) >= .008)
        return "BLOCK_GRASP_HEIGHT";
    if (s.contact) return "BLOCK_CONTACT_ALREADY_PRESENT";
    if (!s.path_reached) return "BLOCK_PATH_NOT_REACHED";
    if (s.alignment_frames < 3) return "BLOCK_ALIGNMENT_FRAMES";
    return "";
}
const char *ReleaseBlockReason(const Status &s, const Config &config, double release_z) {
    if (!s.place_locked) return "BLOCK_PLACE_NOT_LOCKED";
    if (!s.bilateral_contact) return "BLOCK_HELD_CONTACT_LOST";
    if (!HasFreshLiftObservation(s, config)) return "BLOCK_PLACE_CAMERA_STALE";
    if (!std::isfinite(s.place_error_m) || s.place_error_m < 0. || s.place_error_m >= .008)
        return "BLOCK_PLACE_ALIGNMENT";
    if (!std::isfinite(release_z) || !std::isfinite(s.tcp_z) ||
        std::abs(s.tcp_z - release_z) >= .008)
        return "BLOCK_RELEASE_HEIGHT";
    if (!PassTableClearance(
            s.tcp_z, s.gripper_lowest_z, {PlacementSurfaceZ(config), config.grasp_clearance_m}))
        return "BLOCK_TABLE_CLEARANCE";
    if (!s.path_reached) return "BLOCK_PATH_NOT_REACHED";
    // Joint speed alone still lets a correcting gripper drag the object along
    // while the pads open.
    if (!s.release_motion_waived && !(s.release_tcp_speed_m_s < config.release_tcp_speed_limit_m_s))
        return "BLOCK_RELEASE_MOTION";
    return "";
}
bool HasFreshOpeningObservation(const Status &s, const Config &config) {
    return !s.target_partial &&
        Fresh(s.target_valid, s.target_age_s, config.head_target_age_limit_s);
}
bool HasFreshLiftObservation(const Status &s, const Config &config) {
    return Fresh(s.target_valid, s.target_age_s, config.target_age_limit_s);
}
bool PlacementVerified(const Status &s, const Config &config) {
    if (s.target_partial || !s.place_locked || s.gripper_close || s.contact ||
        !Fresh(s.target_valid, s.target_age_s, config.target_age_limit_s) ||
        !std::isfinite(s.clearance_m) || s.clearance_m < config.minimum_clearance_m)
        return false;
    const auto &object = s.observed_object;
    const double surface = PlacementSurfaceZ(config);
    return std::hypot(object[0] - s.place_world[0], object[1] - s.place_world[1]) < .02 &&
        object[2] > surface + .015 && object[2] < surface + config.object_height_m + .02;
}

}  // namespace visual_grasp
