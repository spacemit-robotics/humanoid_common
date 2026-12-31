/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file grasp_policy.h
 * @brief 双臂抓放任务的配置、状态，以及各阶段的速度、龄期和放行判据
 */

#ifndef GRASP_POLICY_H
#define GRASP_POLICY_H

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace visual_grasp {

// Logs use PhaseName(), so the numeric values may change.
enum class Phase : std::uint8_t {
    IDLE,
    SETTLE,  // both arms come to rest near the mean pose the policy gave them
    OBSERVE,
    HEAD_ALIGN,
    SIDE_EXTEND,
    CLEAR_TABLE,
    PREGRASP,
    WRIST_ALIGN,
    APPROACH,
    CLOSE_PREPARE,
    CLOSE,
    LIFT_VERIFY,
    PLACE_TRANSIT,
    PLACE_LOWER,
    RELEASE,
    RETREAT,
    PARK_ARM,
    PLACE_VERIFY,
    WITHDRAW,   // raises the empty hand of a cancelled pickup before it is parked
    HAND_BACK,  // fades the neck and arm targets into those of the policy
    DONE,       // completed or cancelled, the policy has every joint again
    ABORT,      // holds the last targets, unless the joints were handed back already
};

// Lengths in metres, times in seconds, joint rates in rad/s unless noted. The
// defaults are the values the simulated pick-and-place task was accepted with.
struct Config {
    double min_depth_m = .37;

    double table_top_z = .9;
    // NaN places on the pickup tabletop.
    double placement_surface_z = std::numeric_limits<double>::quiet_NaN();
    double object_height_m = .05;  // edge of the cube
    double payload_mass_kg = 0.;   // nominal mass at the TCP, 0 disables compensation

    double approach_height_m = .2;  // TCP above the table while travelling
    double grasp_height_m = .043;   // TCP above the table while closing
    double lift_height_m = .16;
    double lift_success_height_m = .08;
    double minimum_clearance_m = .04;  // free-space travel
    double grasp_clearance_m = .004;   // near the object

    // Finger positions of the parallel gripper proxy, [-0.06, 0].
    double close_target = -.043;
    double open_target = 0.;

    double target_age_limit_s = .2;        // carrying and placement verification
    double head_target_age_limit_s = 1.;   // static target acquisition
    double align_target_age_limit_s = .45;  // alignment, descent and closing
    double image_center_tolerance_px = 8.;
    double head_align_gain = 2.;  // 1/s, normalized image error to neck velocity

    // Position gains of each arm, shoulder to wrist, while the task moves it. Empty
    // keeps those of the policy.
    std::vector<double> arm_kp, arm_kd;

    double joint_speed_rad_s = .35;
    double clear_table_speed_rad_s = .2;
    // Used to reach and leave the nominal speed on long segments [rad/s^2].
    double cruise_accel_rad_s2 = .4;
    // Vertical segment length before the next fresh observation and replan.
    double approach_step_m = .05;
    double lower_step_m = .04;
    // Residual oscillation accepted by the closing and lift readiness gates.
    double readiness_tolerance_m = .001;
    // The pads open while the tool moves slower than this. After the wait the
    // other release conditions decide alone.
    double release_tcp_speed_limit_m_s = .015;
    double release_motion_wait_s = 3.;

    double control_period_s = .01;
    double phase_timeout_s = 20.;
    double planner_timeout_s = .75;
    double route_planner_timeout_s = 3.;
};

// The arm servo refuses a faster request [rad/s].
constexpr double kMaxJointSpeedRadS = .35;
/** @throws std::invalid_argument on the first field that is out of range */
void ValidateConfig(const Config &config);

struct Status {
    static constexpr double kNever = std::numeric_limits<double>::infinity();

    Phase phase = Phase::IDLE;
    std::string reason;  // why the task failed
    bool cancelled = false;
    int already_placed = 0;  // objects that were on their tray before the task started
    std::string active_arm, task_object, task_slot;
    int completed = 0;

    // Head camera.
    std::uint64_t frame_sequence = 0;
    bool target_valid = false, target_partial = false, target_locked = false;
    double target_age_s = kNever, target_error_px = kNever, target_fit_error_px = kNever;
    int target_depth_pixels = 0;
    double head_error_u_px = 0., head_error_v_px = 0.;
    double head_yaw_rad = 0., head_pitch_rad = 0.;
    std::array<double, 3> target_world{}, observed_object{};
    bool source_object_ready = false;
    std::array<double, 3> source_object{}, held_object_in_tcp{};
    int alignment_frames = 0;

    // Arm and gripper.
    bool gripper_close = false, contact = false, bilateral_contact = false;
    double tcp_z = 0., gripper_lowest_z = 0., clearance_m = 0.;
    double arm_speed_rad_s = 0., endpoint_settled_s = 0., endpoint_residual_s = 0.;
    double payload_ff_max_nm = 0.;
    bool path_reached = false;
    std::string close_block_reason = "BLOCK_TARGET_NOT_LOCKED";

    // Placement.
    bool place_locked = false, place_visible = false, release_motion_waived = false;
    std::array<double, 3> place_world{};
    double place_error_m = kNever, placement_yaw_rad = 0., release_tcp_z = 0.;
    // World speed of the measured TCP between camera frames while lowering.
    double release_tcp_speed_m_s = kNever;
    std::string release_block_reason = "BLOCK_PLACE_NOT_LOCKED";

    // Planner.
    bool planning = false;
    double planning_ms = 0., ik_residual_m = 0., compute_ms = 0.;
    double route_ik_residual_m = 0., route_angle_residual_rad = 0.;
    int grasp_candidate = -1;
    std::size_t path_waypoints = 0, path_index = 0;
    std::uint64_t plans_submitted = 0, endpoint_replans = 0;
};

const char *PhaseName(Phase phase);

bool IsCarrying(Phase phase);
// Finger pads may touch the object in these phases.
bool IsNearObject(Phase phase);
bool RequiresFreshCamera(Phase phase);
double CameraAgeLimit(Phase phase, const Config &config);
double ObservationAge(double now, double capture_time);

// The path is followed by the tool pose servo. PREGRASP starts as a joint path
// and switches only for the correction at its end.
bool UsesPoseServo(Phase phase, bool endpoint_correction);
// Progress along the path is rate limited, because its derivative feeds the servo.
bool UsesSmoothPathClock(Phase phase, bool endpoint_correction);
// The deadline of these phases follows the length of the accepted path.
bool UsesPathExecutionBudget(Phase phase);
double PlanningExecutionBudget(Phase phase, const Config &config, double elapsed_s);
double NominalPathSpeed(Phase phase, bool endpoint_correction, const Config &config);
double PlanningJointMargin(Phase phase, bool holding);
double PlanningTravelClearance(const Config &config);

// Height of the next descent segment, never below floor_z. A larger step
// applies only above the last segment, which keeps the default length. The
// horizontal goal is locked per segment while the base still drifts, and a long
// last segment lets the closing fingers push the object sideways.
constexpr double kLastApproachStepM = .025;
constexpr double kLastLowerStepM = .02;
double NextDescentHeight(double from_z, double floor_z, double step_m, double last_step_m);

double PlacementSurfaceZ(const Config &config);
double PlacementObjectCenterZ(const Config &config);
// Withdraws from the released object so that the head camera can see it.
std::array<double, 3> PlacementRetreatGoal(const std::array<double, 3> &high, double base_yaw);

// An empty string means that the action is allowed.
const char *AlignmentBlockReason(const Status &status, const Config &config);
const char *CloseBlockReason(const Status &status, const Config &config);
const char *ReleaseBlockReason(const Status &status, const Config &config, double release_z);
bool HasFreshOpeningObservation(const Status &status, const Config &config);
bool HasFreshLiftObservation(const Status &status, const Config &config);
bool PlacementVerified(const Status &status, const Config &config);

}  // namespace visual_grasp

#endif  // GRASP_POLICY_H
