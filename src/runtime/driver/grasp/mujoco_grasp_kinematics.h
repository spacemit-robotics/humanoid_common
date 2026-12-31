/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_grasp_kinematics.h
 * @brief 手臂运动学、碰撞检查、抓取与放置路线和末端跟踪
 */

#ifndef MUJOCO_GRASP_KINEMATICS_H
#define MUJOCO_GRASP_KINEMATICS_H

#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <limits>
#include <string>
#include <vector>
#include <functional>

namespace visual_grasp {
using ArmJoints = std::array<double, 7>;
using JointPath = std::vector<ArmJoints>;
using RouteConnector =
    std::function<bool(const ArmJoints &, const ArmJoints &, double, bool, double *, JointPath *)>;
struct ToolTransform {
    std::array<double, 3> position{};
    std::array<double, 9> rotation{};
};
// One-time CLOSE-to-lift reference alignment, faded along the lift
// displacement. Inputs are frozen at transfer and the lift endpoint is kept.
ToolTransform LiftHandoffReference(const ToolTransform &nominal, const ToolTransform &start,
    const ToolTransform &end, const ToolTransform &held);
// Optional read-only trace of the visited samples (runtime: ordered prefix), not a complete sweep
// after early rejection. NaN means that no corresponding distance was evaluated.
struct CollisionTrace {
    int states = 0, held_contacts = 0;
    double table_min = std::numeric_limits<double>::quiet_NaN();
    double held_min = std::numeric_limits<double>::quiet_NaN();
    double failed_fraction = std::numeric_limits<double>::quiet_NaN();
};
struct PoseSolution {
    bool valid = false;
    ArmJoints joints = {};
    double position_error_m = 0., angle_error_rad = 0.;
    const char *failure = "";
};
struct LateralRoute {
    bool valid = false;
    std::string failure;
    ArmJoints clear{}, high{}, grasp{}, lift{};
    JointPath side_path, clear_path, high_path, grasp_path, lift_path, retreat_path;
    std::array<double, 9> rotation{};
    int candidate_index = -1;
    double position_error_m = std::numeric_limits<double>::quiet_NaN();
    double angle_error_rad = std::numeric_limits<double>::quiet_NaN();
    double minimum_distance = .2;
    std::array<double, 3> clear_position{};
};
struct PlacementRoute {
    bool valid = false;
    std::string failure = "NO_PLACE_ROUTE";
    std::array<double, 9> rotation{};
    std::array<double, 3> high{}, release{};
    JointPath path;
    double yaw_rad = 0.;
};

std::array<double, 3> ObjectToTcpTarget(const std::array<double, 3> &object,
    const std::array<double, 3> &object_in_tcp, const std::array<double, 9> &rotation);

// All planning occurs on owned scratch data, never on the physics producer.
// Joint indices and full collision geometry are resolved once at construction.
class ArmKinematics {
public:
    ArmKinematics(const mjModel *, const std::string &tcp, int arm_start);
    // Scope one immutable-model collision workload. Do not step physics or
    // mutate the model while this scope is alive. Encoder/mocap changes are
    // detected exactly; callbacks/flex/plugins/sleep disable reuse entirely.
    // Instances remain thread-confined, as is the scratch mjData.
    class CollisionBatch {
    public:
        explicit CollisionBatch(ArmKinematics &);
        ~CollisionBatch();
        CollisionBatch(const CollisionBatch &) = delete;
        CollisionBatch &operator=(const CollisionBatch &) = delete;
        std::size_t Evaluations() const;
        std::size_t Hits() const;

    private:
        ArmKinematics &owner_;
    };
    // Private planning identity only. Never changes live geometry/state.
    // An invalid target clears the previous binding and fails closed.
    bool SelectObject(const std::string &geom);
    ArmJoints Joints(const mjData *) const;
    std::array<std::array<double, 2>, 7> JointBounds() const;
    bool CheckState(const mjData *, const ArmJoints &, double clearance, double *minimum_distance,
        bool allow_pad_contact = false, bool holding_object = false, std::string *failure = nullptr,
        CollisionTrace *trace = nullptr);
    bool CheckMotion(const mjData *, const ArmJoints &, const ArmJoints &, double clearance,
        double *minimum_distance, bool allow_pad_contact = false, bool holding_object = false,
        std::string *failure = nullptr, CollisionTrace *trace = nullptr,
        bool midpoint_first = false);
    ToolTransform ToolPose(const mjData *, const ArmJoints &);
    // Additional free-preshape eligibility for the explicitly named parallel
    // proxy. Uses the RGB upright-cube estimate, with 5 mm uncertainty and
    // 4 mm pad clearance. Both arm bridges and future finger closure are
    // checked in private data; not a future dynamics/contact prediction.
    bool FreeClosureSafe(const mjData *, const ArmJoints &from, const ArmJoints &to,
        double next_aperture, const std::array<double, 3> &visual_center, double cube_edge);
    ToolTransform ToolPoseAtSnapshot(
        const mjData *, const std::vector<double> &, const ArmJoints &);
    // Shift a world-space empty-hand transition slightly toward the robot's
    // sagittal plane, expressed in its current base-yaw frame.
    static std::array<double, 3> InboardClearPoint(
        const std::array<double, 3> &, double body_yaw, bool left_arm, double margin);
    // Freeze the outboard transition once at opening completion. Object and
    // placement goals are not rebased by this waypoint policy.
    std::array<double, 3> ClearWaypoint(const mjData *, const LateralRoute &, bool body_relative);
    // One bounded-size damped Jacobian solve, not iterative IK/path search.
    PoseSolution DifferentialTarget(const mjData *, const ArmJoints &, const ToolTransform &);
    // Nominal payload at TCP. Uses configured mass, not object truth/contact force.
    ArmJoints PayloadGravityTorque(const mjData *, double mass_kg);
    // Static load of the arm itself at the measured configuration.
    ArmJoints GravityTorque(const mjData *);
    // Pose error and scaled TCP Jacobian (attitude rows x .25) at the given
    // command. Applies the same local envelope as DifferentialTarget.
    PoseSolution LinearizePose(const mjData *, const ArmJoints &, const ToolTransform &,
        std::array<double, 6> *error, std::array<double, 42> *jacobian);
    PoseSolution Solve(const mjData *, const std::array<double, 3> &position,
        const std::array<double, 9> &rotation, const ArmJoints &initial,
        bool constrained_step = false);
    // Select a branch which also reaches the final grasp, then connect the
    // side pose backwards through the outboard waypoint. No partial route
    // is executable when any pose or swept segment fails.
    LateralRoute PlanLateral(const mjData *, const ArmJoints &initial, const ArmJoints &side,
        const std::array<double, 3> &clear, const std::array<double, 3> &high, double grasp_z,
        const std::array<double, 9> &rotation, double travel_clearance, double grasp_clearance,
        const RouteConnector &connector);
    // Bounded candidates for the known axis-aligned tabletop cube. Each
    // candidate must reach grasp, lift and return, not just the high waypoint.
    LateralRoute PlanCompactTabletop(const mjData *, const ArmJoints &initial,
        const std::array<double, 3> &high, double grasp_z, double lift_z, double travel_clearance,
        double grasp_clearance, const RouteConnector &connector,
        const ArmJoints *command_start = nullptr);
    PlacementRoute PlanPlacement(const mjData *, const ArmJoints &start,
        const std::array<double, 3> &object_goal, const std::array<double, 3> &object_in_tcp,
        const std::array<double, 9> &pickup_rotation, double transit_z, double clearance,
        const RouteConnector &connector);
    // Conservative bounds are sufficient above the caller's required gap.
    // Refine ambiguous pairs with native mesh distance before rejecting them.
    double TableDistance(const mjData *, double refine_below = .02) const;
    double LowestGripperZ(const mjData *) const;
    int Site() const { return site_; }

private:
    bool CheckStateUncached(const mjData *, const ArmJoints &, double, double *, bool, bool,
        std::string *, CollisionTrace *);
    bool collision_batch_ = false;
    std::size_t collision_evaluations_ = 0, collision_hits_ = 0;
    struct CachedCollision {
        ArmJoints joints{};
        double clearance = 0., minimum = 0.;
        bool allow_pad = false, holding = false;
        CollisionTrace trace;
    };
    std::array<CachedCollision, 32> collision_cache_{};
    std::size_t collision_cache_size_ = 0;
    bool collision_snapshot_valid_ = false;
    std::vector<mjtNum> collision_snapshot_;
    void CopyGeometryState(const mjData *);
    void Set(const ArmJoints &);
    const mjModel *model_;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch_;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> closure_scratch_;
    int site_ = -1;
    bool left_ = true;
    std::array<int, 7> joints_ = {}, qpos_ = {}, dofs_ = {};
    std::vector<int> arm_geoms_, gripper_geoms_, table_geoms_;
    std::vector<bool> active_geom_;
    int object_geom_ = -1, object_qpos_ = -1, positive_pad_ = -1, negative_pad_ = -1;
    std::vector<double> jp_, jr_;
};
// Stateful differential pose tracker. Propose on a copy and commit only after
// both complete collision sweeps pass; invalid inputs never advance its state.
class ArmPoseServo {
public:
    // Bounded velocity, acceleration and jerk, solved as one short-horizon QP.
    // Target motion caused by the floating base is estimated from successive
    // errors.
    PoseSolution StepQp(ArmKinematics &, const mjData *, const ArmJoints &, const ToolTransform &,
        double dt, double speed, const ArmJoints *reference_velocity = nullptr,
        const ArmJoints *posture_reference = nullptr);
    const ArmJoints &Velocity() const { return velocity_; }
    const ArmJoints &Acceleration() const { return acceleration_; }
    // A newly loaded quintic route starts at rest. Discard only the old
    // nominal derivative history; never reset physical servo motion state.
    void RestartReference() { have_previous_error_ = false; }
    // Call only after a controller tick repeated the last position with
    // zero commanded velocity. This synchronizes command state, not encoders.
    void HoldCommand() {
        velocity_ = {};
        acceleration_ = {};
        resonance_ = {};
        resonance_rate_ = {};
        RestartReference();
    }

private:
    ArmJoints velocity_{}, acceleration_{};
    // Last linearization, used to separate base motion from the
    // servo's own motion.
    bool have_previous_error_ = false;
    ArmJoints previous_command_{}, issued_command_{};
    std::array<double, 6> previous_error_{}, base_velocity_{}, resonance_{}, resonance_rate_{};
    double sway_power_ = 0.;
};
// Rate-limited nominal clock only. The downstream servo still enforces the
// physical joint bounds; the clock never changes real dt or settling time.
class ArmPathProgressLimiter {
public:
    double Step(double desired, double dt);

private:
    double scale_ = 1., rate_ = 0.;
};
class PayloadTorqueLimiter {
public:
    ArmJoints Step(const ArmJoints &target, double dt);
    const ArmJoints &Value() const { return torque_; }

private:
    ArmJoints torque_{};
};
}  // namespace visual_grasp
#endif
