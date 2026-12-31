/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file ompl_grasp_worker.h
 * @brief 在独立线程里规划手臂路径，并按时间推进
 */

#ifndef OMPL_GRASP_WORKER_H
#define OMPL_GRASP_WORKER_H

#include "ompl_arm_planner.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace visual_grasp {
struct OpeningPathResult {
    bool valid = false;
    std::string failure;
    JointPath path;
    double estimated_duration_s = 0.;
};
using JointEdgeCheck = std::function<bool(const ArmJoints &, const ArmJoints &)>;
OpeningPathResult PrepareOpeningPath(const JointPath &, const JointEdgeCheck &,
    double phase_budget_s, double speed_rad_s, const CancelPlanning &cancel = {},
    bool preserve_waypoints = false);
struct ArmPathStep {
    bool valid = false, reached = false, replan = false;
    double measured_speed_rad_s = 0., settled_time_s = 0., residual_time_s = 0.;
    ArmJoints next{};
};
// Rest-to-rest move of one distance: jerk-limited ramp up, constant speed, and
// the mirrored ramp down.
struct CruiseProfile {
    double distance = 0., speed = 0., accel = 0., jerk_time = 0., ramp_time = 0., duration = 0.;
    static CruiseProfile Plan(double distance, double speed, double accel, double jerk);
    double Fraction(double time) const;  // Travelled share of distance, 0..1.
};
// Pure, allocation-free follower. Corners are reached before moving on.
class ArmPathFollower {
public:
    // A positive cruise_accel_rad_s2 lets a segment hold its nominal speed
    // whenever that finishes sooner than the quintic. The path, the corner
    // stops and the peak speed are the same for both.
    explicit ArmPathFollower(double cruise_accel_rad_s2 = 0.)
        : cruise_accel_(cruise_accel_rad_s2) {}
    bool Load(JointPath path);
    // Stopped quintic limits and tick rounding; includes final physical
    // settling reserve. Upper bound for Step when cruising is enabled, so route
    // choice and deadlines do not depend on it. Invalid inputs return infinity.
    static double NominalDuration(const JointPath &, double speed_rad_s, double dt);
    void Pause();
    // Optional encoder-derived frame compensation for nominal waypoints.
    // Speed is always measured from raw physical joints, never from an offset
    // or a synthetic measured state. The caller still checks world TCP error.
    // A changing progress_scale bounds position along the nominal path, NOT
    // its acceleration/jerk. Such callers must use a bounded downstream servo
    // and collision-check its actual outputs before issuing joint commands.
    ArmPathStep Step(const ArmJoints &command, const ArmJoints &measured, double max_step,
        double dt = .01, double goal_error_m = 0., const ArmJoints *reference_offset = nullptr,
        double progress_scale = 1.);
    std::size_t Index() const { return index_; }
    std::size_t Size() const { return path_.size(); }

private:
    double cruise_accel_ = 0.;
    CruiseProfile cruise_;
    JointPath path_;
    std::size_t index_ = 0;
    ArmJoints segment_start_{};
    ArmJoints previous_measured_{};
    double elapsed_ = 0., duration_ = 0.;
    double settled_time_ = 0., residual_time_ = 0., aligned_time_ = 0.;
    bool have_measured_ = false;
    bool segment_ready_ = false;
};

// Phase-relative deadline, admitted once. Replans cannot renew a stuck phase.
class ArmExecutionBudget {
public:
    explicit ArmExecutionBudget(double base_budget_s);
    bool Admit(const JointPath &, double speed_rad_s, double dt, double phase_elapsed_s);
    double Limit() const { return limit_s_; }

private:
    double base_s_, limit_s_;
    bool admitted_ = false;
};

struct GraspPlanRequest {
    std::string object_geom = "grasp_object_geom";
    bool whole_route = false;
    // Complete opening: fixed arcs. Subsequent opening-pose corrections:
    // retain the compact posture corridor, retrying the preflight seed when
    // the current-state IK does not satisfy it.
    bool structured_opening = false;
    bool placement_route = false;
    // Object-center goal and visual object-in-TCP translation, not simulator pose.
    std::array<double, 3> object_goal{}, object_in_tcp{};
    // Continue from the last issued target, not back through tracking lag.
    // The measured-to-command bridge must also pass full collision checking.
    std::optional<ArmJoints> command_start;
    // Empty-hand return to the captured entry posture. Still uses the same
    // immutable snapshot, start bridge, OMPL and full collision checker.
    std::optional<ArmJoints> joint_goal;
    // Arm poses to pass on the way to joint_goal when no fixed arc is free.
    // Every edge is checked again, and poses that can be skipped are.
    JointPath way_back;
    // Tried before travel_clearance on the way to joint_goal. Zero disables it.
    double preferred_clearance = 0.;
    ArmJoints seed{}, side{};
    std::array<double, 3> goal{}, clear{};
    std::array<double, 9> rotation{};
    double grasp_z = .943, lift_z = 1.06;
    double travel_clearance = .04, grasp_clearance = .004;
    double budget_s = 1.5;
    // Phase timeout and nominal speed used to admit an empty-hand opening or
    // return. These do not change execution limits.
    double opening_time_budget_s = 0., opening_speed_rad_s = .25;
    // Minimum distance to every joint limit along the path. Zero disables it.
    double minimum_joint_margin_rad = 0.;
    ArmPathOptions options;
};
struct GraspPlanResult {
    std::uint64_t id = 0;
    bool valid = false;
    std::string failure;
    OmplPathResult path;
    LateralRoute route;
    PlacementRoute placement;
    std::vector<double> snapshot_qpos;
    double planning_ms = 0., ik_residual_m = 0.;
};

// One producer (physics callback), one worker. Submit/Poll use try_lock and
// never wait for IK/search. The immutable model must outlive this object.
class OmplGraspWorker {
public:
    OmplGraspWorker(const mjModel *, std::string tcp, int first);
    ~OmplGraspWorker();
    std::uint64_t Submit(const mjData *, const GraspPlanRequest &);
    bool Poll(std::uint64_t id, GraspPlanResult *);
    void Cancel();
    static bool SnapshotCompatible(const mjModel *, const mjData *,
        const std::vector<double> &snapshot, bool ignore_neck = false);

private:
    void Run();
    const mjModel *model_;
    std::string tcp_;
    int first_;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> queued_data_, work_data_;
    std::atomic<std::uint64_t> generation_{0};
    std::atomic<bool> stopping_{false};
    std::mutex mutex_;
    std::condition_variable wake_;
    bool pending_ = false, ready_ = false;
    std::uint64_t queued_id_ = 0;
    GraspPlanRequest queued_request_;
    GraspPlanResult result_;
    std::thread thread_;
};
}  // namespace visual_grasp
#endif
