/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_visual_grasp.cpp
 * @brief 头部 RGB-D 双臂抓放任务的状态机，在物理线程上接管上半身和夹爪目标
 */

#include "mujoco_visual_grasp.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "gripper_position_command.h"
#include "head_rgbd.h"
#include "mujoco_grasp_kinematics.h"
#include "ompl_grasp_worker.h"
#include "sorting_task.h"

namespace visual_grasp {
namespace {

constexpr int kJointCount = 28;
constexpr int kHeadYaw = 12, kHeadPitch = 13;
constexpr int kFirstUpperJoint = kHeadYaw;  // the policy keeps the joints before this one
constexpr int kFirstGripperActuator = kJointCount;
constexpr std::array<int, 2> kFirstArmJoint = {14, 21};
constexpr std::array<const char *, 2> kSideName = {"left", "right"};
// The task uses fixed indices, so the scene has to declare its actuators in this order.
constexpr std::array<const char *, kJointCount - kFirstUpperJoint> kUpperJointName = {
    "head_yaw_joint", "head_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint"};

constexpr double kMaxTrackingErrorRad = .18;
constexpr double kPositionToleranceM = .008;  // arrival at a commanded TCP position
constexpr double kGoalShiftM = .004;          // a larger change needs a new plan
constexpr double kMaxTargetJumpM = .10;
constexpr double kMaxHeldOffsetM = .08;
constexpr double kMaxDepthM = 6.;
constexpr double kHeadSearchPitchRad = .5;
constexpr double kRouteLateralM = .54, kRouteForwardM = .10;
constexpr int kStableFrames = 3;
constexpr int kMaxStalePlans = 4;
constexpr int kBothPads = 3;
constexpr double kHandBackMinimumS = 1.;
// A balancing policy swings the arms at 2 to 3 Hz. The task starts from the mean
// pose, once no arm joint has moved further than this within the window.
constexpr double kRestMeanS = .5;
constexpr double kSettleWindowS = .5;
constexpr double kSettleSwingRad = .06;
// Arms are taken over near a turning point of their swing. The limit rises while
// waiting, so a policy that never pauses is still taken over at its calmest.
constexpr double kTakeoverSpeedRadS = 1.;
constexpr double kTakeoverSpeedRiseRadS2 = 1.;
// The inner turning point leaves no room beside the hip, so an arm further inwards
// than this from its mean pose is left to the policy until it swings out again.
constexpr double kTakeoverInwardRad = .03;
// The arm gains and the gravity torque change gradually after the takeover.
constexpr double kGainRampS = .5;
constexpr ArmJoints kGravityLimitNm = {15., 15., 8., 10., 3., 3., 3.};
// An object this close to its slot counts as placed before the task started. The
// object hides a part of the slot, which shifts the observed center.
constexpr double kOccupiedSlotM = .045;
// The body sways by several centimetres during a whole route back.
constexpr double kWayBackExtraClearanceM = .04;
constexpr double kWayOutSpacingRad = .3;  // between the arm poses kept for a cancelled reach
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kHalfPi = 1.57079632679489661923;

using Point = std::array<double, 3>;

double Distance(const Point &a, const Point &b) {
    return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
}
CameraCalibration Calibration(const perception::RgbdFrame &f) {
    return {f.fx, f.fy, f.cx, f.cy, f.position, f.rotation};
}
RgbView ColorView(const perception::RgbdFrame &f) {
    return {f.width, f.height, 3 * f.width, f.rgb.data(), f.rgb.size()};
}
RgbdView DepthView(const perception::RgbdFrame &f, double min_depth) {
    return {ColorView(f), f.depth_m.data(), f.depth_m.size(), f.sequence, f.sequence, f.time,
        f.time, min_depth, kMaxDepthM};
}
// The issued command has come to rest, within one period of the jerk limit.
bool CommandSettled(const ArmPoseServo &servo, double period) {
    const auto within = [](const ArmJoints &values, double limit) {
        return std::all_of(values.begin(), values.end(),
            [limit](double v) { return std::isfinite(v) && std::abs(v) <= limit; });
    };
    return within(servo.Velocity(), 1.25 * period * period) &&
        within(servo.Acceleration(), 1.25 * period);
}
void Require(bool ok, const std::string &what) {
    if (!ok) throw std::invalid_argument("visual_grasp scene: " + what);
}
int RequireId(const mjModel *m, int type, const std::string &name) {
    const int id = mj_name2id(m, type, name.c_str());
    Require(id >= 0, "missing " + name);
    return id;
}

// Fixed for the lifetime of the model.
struct Side {
    std::string name;
    int first = 0;  // first arm joint in the command
    std::array<int, 2> pads{};
    std::unique_ptr<ArmKinematics> arm;
    std::unique_ptr<OmplGraspWorker> planner;
};

// Restarted on every phase change.
struct Stage {
    double start = 0.;
    ArmExecutionBudget budget;
    int stable_frames = 0;
    WristAlignmentGate alignment;
    double segment_z = kNaN;  // end of the current descent segment

    // SETTLE.
    double calm_since = -1.;
    std::array<double, kJointCount> lowest{}, highest{};

    bool pregrasp_correction = false;
    bool approach_correcting = false;

    // CLOSE_PREPARE and CLOSE.
    ArmJoints anchor{};
    LiftStartGate close_tracking, lift_start;
    ContactTransferGate transfer;
    bool contact_seen = false, unloading = false;

    // WITHDRAW and HAND_BACK.
    Point withdraw_goal{};
    std::vector<double> held;
    double hand_back_s = 0., policy_share = 0., held_gain_share = 0.;

    double lifted_since = -1.;
    Point release_tcp{};
    double release_tcp_time = -1., release_wait_since = -1.;
    Point placed_object{};

    Stage(double time, double timeout) : start(time), budget(timeout) {}
};

// Everything learned about one object. The issued commands, the payload ramp and
// the frame sequence outlive it.
struct ObjectCycle {
    PixelObservation pixels;
    RgbdObservation rgbd;
    double image_time = -1., rgbd_time = -1., rgbd_yaw = 0.;
    RgbdPointHistory object_history;
    StationaryTargetEstimate source;
    bool have_target = false;
    Point target{};  // XY of the object, Z of the travel height
    int place_samples = 0;

    LateralRoute route;
    PlacementRoute placement;
    bool opening_preparing = false, route_submitted = false, route_ready = false;
    Point route_target{}, clear_position{}, retreat_goal{};
    bool retreat_raised = false;
    JointPath way_out;  // issued arm poses from the entry pose to above the object

    double grasp_tcp_z = 0., lost_contact_since = -1.;
    std::array<double, 9> pickup_rotation{};
    std::optional<Point> object_in_tcp;
    std::optional<ToolTransform> close_reference;
    bool lift_aligned = false;
    ToolTransform lift_start, lift_end;

    ArmPoseServo servo;
    ArmPathProgressLimiter progress;
    // Joint path being followed, planned in the frame of path_snapshot.
    ArmJoints goal{}, nominal{};
    Point goal_position{};
    std::vector<double> path_snapshot;
};

// Inputs of one control period.
struct Tick {
    double time = 0., dt = 0.;
    const mjData *data = nullptr;
    const robot_base::ControlCmd *seed = nullptr;
    bool fresh = false;  // a new camera frame arrived
    ToolTransform tool;  // measured
    int contacts = 0;
    bool servo_advanced = false, closing_allowed = false;
};

}  // namespace

class MujocoVisualGrasp::Impl {
public:
    Impl(Config config, const mjModel *model, FrameSource frames)
        : config_(std::move(config)), model_(model), frames_(std::move(frames)),
            follower_(config_.cruise_accel_rad_s2), stage_(0., config_.phase_timeout_s) {
        ValidateConfig(config_);
        Require(model_ != nullptr && static_cast<bool>(frames_), "no model or camera");
        CheckScene();
        for (int i = 0; i < 2; ++i) {
            auto &side = sides_[i];
            const std::string site = std::string(kSideName[i]) + "_grasp_tcp";
            side.name = kSideName[i];
            side.first = kFirstArmJoint[i];
            side.pads = {RequireId(model_, mjOBJ_GEOM, side.name + "_gripper_positive_pad"),
                RequireId(model_, mjOBJ_GEOM, side.name + "_gripper_negative_pad")};
            side.arm = std::make_unique<ArmKinematics>(model_, site, side.first);
            side.planner = std::make_unique<OmplGraspWorker>(model_, site, side.first);
        }
        Reset();
    }

    void Reset() {
        // The planners outlive the task, so stop a running search explicitly.
        for (auto &side : sides_) side.planner->Cancel();
        status_ = Status{};
        running_ = false;
        cancel_requested_ = withdrawing_ = camera_failed_ = false;
        failed_phase_ = Phase::IDLE;
        active_ = 0;
        sorting_ = SortingTask{};
        cycle_ = ObjectCycle{};
        stage_ = Stage(0., config_.phase_timeout_s);
        follower_ = ArmPathFollower(config_.cruise_accel_rad_s2);
        payload_ = PayloadTorqueLimiter{};
        payload_load_ = PayloadLoadGate{};
        command_.clear();
        gripper_targets_.clear();
        velocity_ = {};
        plan_id_ = 0;
        stale_plans_ = 0;
        have_path_ = false;
        sequence_ = 0;
        last_tick_ = -1.;
    }

    bool Start(double time) {
        if (running_) return false;
        Reset();
        running_ = true;
        status_.phase = Phase::SETTLE;
        stage_.start = time;
        return true;
    }
    void Cancel() { cancel_requested_ = running_; }
    bool Running() const { return running_; }

    void Update(double time, const robot_base::ControlCmd &seed, const mjData *data,
        robot_base::ControlCmd *output) {
        *output = seed;
        if (seed.mode != robot_base::ControlMode::RL) {
            if (status_.phase != Phase::IDLE) Reset();
            rest_time_ = -1.;
            return;
        }
        now_ = Tick{};
        now_.time = time;
        now_.data = data;
        now_.seed = &seed;
        if (command_.empty()) AverageRestPose();
        if (!running_) return;
        if (command_.empty()) {
            // The policy still has every joint, so there is nothing to withdraw.
            if (std::exchange(cancel_requested_, false)) {
                status_.cancelled = true;
                EndTask(Phase::DONE);
                return;
            }
            if (!TakeOver(seed)) return;
        }
        const int assigned = sorting_.AssignedArm() == std::string(kSideName[0]) ? 0 : 1;
        if (assigned != active_ && status_.phase == Phase::OBSERVE) SwitchArm(assigned);
        status_.active_arm = Active().name;
        Publish(seed, output);
        if (status_.phase == Phase::ABORT && !cancel_requested_) return;
        if (last_tick_ >= 0. && time - last_tick_ < config_.control_period_s - 1e-8) return;

        const auto begin = std::chrono::steady_clock::now();
        now_.dt = last_tick_ < 0. ? config_.control_period_s : std::min(.02, time - last_tick_);
        last_tick_ = time;
        // Only an accepted step sets a velocity, so waits and faults report zero.
        velocity_ = {};
        {
            // The physics state does not change within one tick, so identical
            // collision queries are answered from the cache.
            ArmKinematics::CollisionBatch active(*Active().arm);
            ArmKinematics::CollisionBatch inactive(*Inactive().arm);
            RunTick();
            FinishTick();
        }
        status_.compute_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - begin).count();
        if (running_) Publish(seed, output);
        else *output = seed;
    }

    std::uint64_t TakeoverMask() const {
        if (!running_ || command_.empty() || status_.phase == Phase::HAND_BACK) return 0;
        return (std::uint64_t{1} << kJointCount) - (std::uint64_t{1} << kFirstUpperJoint);
    }
    const Status &GetStatus() const { return status_; }
    const std::vector<double> &GripperTargets() const { return gripper_targets_; }

private:
    Side &Active() { return sides_[active_]; }
    Side &Inactive() { return sides_[1 - active_]; }
    const SortItem &Item() const {
        return SortingItems().at(std::min(sorting_.Completed(), SortingTask::kCount - 1));
    }
    double Elapsed() const { return now_.time - stage_.start; }
    bool ServoActive() const {
        return UsesPoseServo(status_.phase, stage_.pregrasp_correction);
    }
    double PathSpeed() const {
        return NominalPathSpeed(status_.phase, stage_.pregrasp_correction, config_);
    }
    double TravelZ() const { return config_.table_top_z + config_.approach_height_m; }
    double GraspZ() const { return config_.table_top_z + config_.grasp_height_m; }
    double LiftZ() const { return config_.table_top_z + config_.lift_height_m; }
    double ObjectTopZ() const { return config_.table_top_z + config_.object_height_m; }
    double BaseYaw() const {
        const auto *r = now_.data->xmat + 9 * base_body_;
        return std::atan2(r[3], r[0]);
    }
    ArmJoints ArmCommand(const Side &side) const {
        ArmJoints joints{};
        for (int i = 0; i < 7; ++i) joints[i] = command_[side.first + i];
        return joints;
    }
    void SetArmCommand(const ArmJoints &joints) {
        for (int i = 0; i < 7; ++i) command_[Active().first + i] = joints[i];
    }

    // The task addresses joints by index, so check the names once up front.
    void CheckScene() {
        const auto *m = model_;
        Require(m->nu == kJointCount + 2, "expected 28 joint and 2 gripper actuators");
        base_body_ = RequireId(m, mjOBJ_BODY, "base_link");
        for (std::size_t i = 0; i < SortingItems().size(); ++i) {
            const auto &item = SortingItems()[i];
            const int body = RequireId(m, mjOBJ_BODY, item.id);
            object_geoms_[i] = RequireId(m, mjOBJ_GEOM, item.geom);
            Require(m->geom_bodyid[object_geoms_[i]] == body && m->body_geomnum[body] == 1 &&
                m->body_jntnum[body] == 1 &&
                m->jnt_type[m->body_jntadr[body]] == mjJNT_FREE,
                std::string(item.id) + " must be one free geom");
            RequireId(m, mjOBJ_SITE, item.slot);
            RequireId(m, mjOBJ_BODY, item.tray);
        }
        for (int i = 0; i < 2; ++i) {
            const std::string prefix = std::string(kSideName[i]) + "_gripper_";
            const int actuator = kFirstGripperActuator + i;
            Require(RequireId(m, mjOBJ_ACTUATOR, prefix + "actuator") == actuator &&
                m->actuator_trntype[actuator] == mjTRN_JOINT &&
                m->actuator_trnid[2 * actuator] ==
                    RequireId(m, mjOBJ_JOINT, prefix + "positive_joint"),
                prefix + "actuator must drive its positive finger");
        }
        for (int i = kFirstUpperJoint; i < kJointCount; ++i) {
            const int joint = m->actuator_trnid[2 * i];
            const std::string name = kUpperJointName[i - kFirstUpperJoint];
            Require(m->actuator_trntype[i] == mjTRN_JOINT && joint >= 0 &&
                m->jnt_type[joint] == mjJNT_HINGE && m->actuator_biastype[i] == mjBIAS_NONE &&
                mj_name2id(m, mjOBJ_ACTUATOR, name.c_str()) == i &&
                mj_name2id(m, mjOBJ_JOINT, name.c_str()) == joint,
                "actuator " + std::to_string(i) + " must be a motor on the hinge " + name);
        }
    }

    double JointPosition(int index) const {
        return now_.data->qpos[model_->jnt_qposadr[model_->actuator_trnid[2 * index]]];
    }

    // The arms as the policy holds them, without their swing.
    void AverageRestPose() {
        if (!now_.data) return;
        const double share = rest_time_ < 0. ? 1. :
            std::clamp((now_.time - rest_time_) / kRestMeanS, 0., 1.);
        for (int i = kFirstArmJoint[0]; i < kJointCount; ++i)
            rest_[i] += share * (JointPosition(i) - rest_[i]);
        rest_time_ = now_.time;
    }
    // A fast arm would coast past a target set at its present position.
    bool ArmsSlowEnough() const {
        const double limit = kTakeoverSpeedRadS + kTakeoverSpeedRiseRadS2 * Elapsed();
        for (int i = kFirstArmJoint[0]; i < kJointCount; ++i) {
            const int joint = model_->actuator_trnid[2 * i];
            if (std::abs(now_.data->qvel[model_->jnt_dofadr[joint]]) > limit) return false;
        }
        return true;
    }
    bool ArmsClearOfBody() const {
        // Shoulder roll moves the left arm outwards and the right arm inwards.
        const int left = kFirstArmJoint[0] + 1, right = kFirstArmJoint[1] + 1;
        return rest_[left] - JointPosition(left) <= kTakeoverInwardRad &&
            JointPosition(right) - rest_[right] <= kTakeoverInwardRad;
    }
    // Starts from the measured joints and the gripper targets now in force.
    bool TakeOver(const robot_base::ControlCmd &seed) {
        const auto reject = [this](const char *reason) {
            status_.reason = reason;
            EndTask(Phase::ABORT);
            return false;
        };
        if (!now_.data || seed.target_pos.size() != kJointCount ||
            (!config_.arm_kp.empty() &&
                (seed.kp.size() != kJointCount || seed.kd.size() != kJointCount)))
            return reject("INVALID_MODEL_OR_COMMAND");
        try {
            for (int i = 0; i < 2; ++i)
                grippers_[i] = GripperPositionCommand(now_.data->ctrl[kFirstGripperActuator + i]);
        } catch (const std::invalid_argument &) {
            return reject("INVALID_GRIPPER_COMMAND");
        }
        // The policy has every joint while waiting, so there is nothing to hand back.
        if (!ArmsSlowEnough() || !ArmsClearOfBody())
            return Elapsed() > stage_.budget.Limit() ? reject("PHASE_TIMEOUT") : false;
        command_ = seed.target_pos;
        for (int i = kFirstUpperJoint; i < kJointCount; ++i) command_[i] = JointPosition(i);
        rest_time_ = -1.;
        takeover_time_ = now_.time;
        gravity_time_ = -1.;
        entry_ = Active().arm->Joints(now_.data);
        BindObject();
        return true;
    }
    void BindObject() {
        for (auto &side : sides_)
            if (!side.arm->SelectObject(Item().geom)) Abort("OBJECT_BIND_FAILED");
    }
    // The other arm takes the next object. Every issued target stays as it is.
    void SwitchArm(int next) {
        if (status_.phase != Phase::OBSERVE || status_.gripper_close ||
            std::abs(grippers_[active_].Value() - config_.open_target) > 1e-8) {
            Abort("UNSAFE_ARM_HANDOVER");
            return;
        }
        Active().planner->Cancel();
        active_ = next;
        entry_ = Active().arm->Joints(now_.data);
        follower_ = ArmPathFollower(config_.cruise_accel_rad_s2);
        payload_ = PayloadTorqueLimiter{};
        payload_load_ = PayloadLoadGate{};
        velocity_ = {};
    }

    void Enter(Phase next, bool keep_path = false) {
        status_.phase = next;
        stage_ = Stage(now_.time, config_.phase_timeout_s);
        if (!keep_path) {
            DropPath();
            stale_plans_ = 0;
            cycle_.path_snapshot.clear();
            cycle_.lift_aligned = false;
        }
        status_.endpoint_settled_s = status_.endpoint_residual_s = 0.;
        status_.path_reached = false;
        status_.alignment_frames = 0;
        status_.release_motion_waived = false;
        status_.release_tcp_speed_m_s = Status::kNever;
    }
    // The arm keeps its last command and a held object stays held. While both arms
    // rest where the policy left them, the task can end instead.
    void Abort(const std::string &reason) {
        if (status_.phase == Phase::ABORT) return;
        status_.reason = reason;
        failed_phase_ = status_.phase;
        const bool resting = status_.phase == Phase::SETTLE || status_.phase == Phase::OBSERVE ||
            status_.phase == Phase::HEAD_ALIGN || status_.phase == Phase::PLACE_VERIFY;
        Enter(resting ? Phase::HAND_BACK : Phase::ABORT);
        sorting_.Abort(reason);
    }
    // From CLOSE on the object counts as held, so the task goes on until it is placed.
    void ApplyCancel() {
        const bool aborted = status_.phase == Phase::ABORT;
        // One finger touching an object that still rests on the table does not hold it.
        if (aborted && status_.contact &&
            (failed_phase_ != Phase::CLOSE || status_.bilateral_contact))
            return;
        switch (aborted ? failed_phase_ : status_.phase) {
            case Phase::SETTLE:
            case Phase::OBSERVE:
            case Phase::HEAD_ALIGN:
                Enter(Phase::HAND_BACK);
                return;
            case Phase::SIDE_EXTEND:
            case Phase::CLEAR_TABLE:
            case Phase::PREGRASP:
                Withdraw(Phase::PARK_ARM);
                return;
            case Phase::WRIST_ALIGN:
            case Phase::APPROACH:
            case Phase::CLOSE_PREPARE:
                Withdraw(Phase::WITHDRAW);
                return;
            default:
                if (aborted)
                    Withdraw(failed_phase_ == Phase::PARK_ARM ? Phase::PARK_ARM : Phase::WITHDRAW);
        }
    }
    void Withdraw(Phase next) {
        withdrawing_ = true;
        status_.gripper_close = false;
        Enter(next);
        cycle_.servo = {};
        cycle_.progress = {};
        stage_.withdraw_goal = now_.tool.position;
        stage_.withdraw_goal[2] = std::max(stage_.withdraw_goal[2], TravelZ());
    }
    void DropPath() {
        Active().planner->Cancel();
        plan_id_ = 0;
        have_path_ = false;
        status_.planning = false;
        follower_.Pause();
    }

    // 0 with the gains of the policy and no gravity torque, 1 with those of the task.
    double GainShare() const {
        if (status_.phase == Phase::HAND_BACK && !stage_.held.empty())
            return stage_.held_gain_share * (1. - stage_.policy_share);
        return std::clamp((now_.time - takeover_time_) / kGainRampS, 0., 1.);
    }
    void PublishGains(const robot_base::ControlCmd &seed, robot_base::ControlCmd *output) const {
        if (config_.arm_kp.empty() || seed.kp.size() != kJointCount ||
            seed.kd.size() != kJointCount)
            return;
        const double share = GainShare();
        for (int first : kFirstArmJoint)
            for (int i = 0; i < 7; ++i) {
                const int joint = first + i;
                output->kp[joint] = seed.kp[joint] + share * (config_.arm_kp[i] - seed.kp[joint]);
                output->kd[joint] = seed.kd[joint] + share * (config_.arm_kd[i] - seed.kd[joint]);
            }
    }
    void PublishGravity(robot_base::ControlCmd *output) {
        // The physics runs faster than the task.
        if (gravity_time_ < 0. || now_.time - gravity_time_ >= config_.control_period_s) {
            for (int side = 0; side < 2; ++side)
                gravity_[side] = sides_[side].arm->GravityTorque(now_.data);
            gravity_time_ = now_.time;
        }
        const double share = GainShare();
        output->target_torque.resize(kJointCount, 0.);
        for (int side = 0; side < 2; ++side)
            for (int i = 0; i < 7; ++i)
                output->target_torque[kFirstArmJoint[side] + i] += share *
                    std::clamp(gravity_[side][i], -kGravityLimitNm[i], kGravityLimitNm[i]);
    }
    void Publish(const robot_base::ControlCmd &seed, robot_base::ControlCmd *output) {
        PublishGains(seed, output);
        const int first = Active().first;
        const bool with_velocity = output->target_vel.size() == kJointCount;
        // This can run twice per update, so the torque always starts from the seed.
        output->target_torque = seed.target_torque;
        PublishGravity(output);
        for (int i = kFirstUpperJoint; i < kJointCount; ++i) {
            output->target_pos[i] = command_[i];
            if (with_velocity) output->target_vel[i] = 0.;
        }
        if (with_velocity && status_.phase != Phase::ABORT)
            for (int i = 0; i < 7; ++i) output->target_vel[first + i] = velocity_[i];
        if (config_.payload_mass_kg > 0.) {
            for (int i = first; i < first + 7; ++i)
                output->target_torque[i] += payload_.Value()[i - first];
        }
        if (status_.phase == Phase::HAND_BACK && !stage_.held.empty()) {
            const double share = stage_.policy_share;
            if (with_velocity)
                for (int i = kFirstUpperJoint; i < kJointCount; ++i)
                    output->target_vel[i] = share * seed.target_vel[i];
        }
        gripper_targets_ = {grippers_[0].Value(), grippers_[1].Value()};
    }

    void RunTick() {
        if (status_.phase == Phase::HAND_BACK) {
            HandBack();
            return;
        }
        const bool cancel = std::exchange(cancel_requested_, false);
        status_.cancelled = status_.cancelled || cancel;
        if (!CheckMeasuredState()) return;
        if (cancel) ApplyCancel();
        if (status_.phase == Phase::ABORT || status_.phase == Phase::HAND_BACK) return;
        now_.fresh = status_.phase != Phase::SETTLE && NextFrame();
        if (now_.fresh) ProcessFrame();
        if (!CheckSupervision()) return;
        switch (status_.phase) {
            case Phase::SETTLE: Settle(); break;
            case Phase::OBSERVE: Observe(); break;
            case Phase::HEAD_ALIGN: AlignHead(); break;
            case Phase::SIDE_EXTEND: ExtendSide(); break;
            case Phase::CLEAR_TABLE: ClearTable(); break;
            case Phase::PREGRASP: Pregrasp(); break;
            case Phase::WRIST_ALIGN:
            case Phase::APPROACH: Approach(); break;
            case Phase::CLOSE_PREPARE: PrepareClose(); break;
            case Phase::CLOSE: Close(); break;
            case Phase::LIFT_VERIFY: Lift(); break;
            case Phase::PLACE_TRANSIT: Transit(); break;
            case Phase::PLACE_LOWER: Lower(); break;
            case Phase::RELEASE: Release(); break;
            case Phase::RETREAT: Retreat(); break;
            case Phase::PARK_ARM: Park(); break;
            case Phase::PLACE_VERIFY: VerifyPlacement(); break;
            case Phase::WITHDRAW: RaiseEmptyHand(); break;
            case Phase::IDLE:
            case Phase::HAND_BACK:
            case Phase::DONE:
            case Phase::ABORT: break;
        }
    }

    void FinishTick() {
        if (!running_) return;
        // Without an accepted step the arm holds still, and the next path must not
        // continue from a motion that was never issued.
        if (!now_.servo_advanced) cycle_.servo.HoldCommand();
        if (status_.phase != Phase::ABORT) {
            auto &gripper = grippers_[active_];
            double target = status_.gripper_close ? config_.close_target : config_.open_target;
            if (status_.phase == Phase::CLOSE && status_.gripper_close && !now_.closing_allowed)
                target = gripper.Value();
            if (!gripper.Advance(target, now_.dt) ||
                !grippers_[1 - active_].Advance(config_.open_target, now_.dt))
                Abort("INVALID_GRIPPER_COMMAND");
        }
        if (config_.payload_mass_kg > 0. && status_.phase != Phase::ABORT) {
            // The table still carries the object until the lift has measurably
            // risen, so the torque starts there and not at the phase change.
            const bool lifting = status_.phase == Phase::LIFT_VERIFY && have_path_ &&
                                status_.path_index > 0 &&
                                HasFreshLiftObservation(status_, config_);
            const bool loaded = payload_load_.Observe(status_.gripper_close,
                status_.bilateral_contact, lifting, status_.tcp_z - cycle_.grasp_tcp_z);
            const auto torque = payload_.Step(Active().arm->PayloadGravityTorque(
                now_.data, loaded ? config_.payload_mass_kg : 0.), now_.dt);
            status_.payload_ff_max_nm = 0.;
            for (double value : torque)
                status_.payload_ff_max_nm = std::max(status_.payload_ff_max_nm, std::abs(value));
        }
        status_.target_world = cycle_.target;
        status_.target_locked = cycle_.have_target;
        status_.completed = sorting_.Completed();
        if (sorting_.Current() >= 0) {
            const auto &item = SortingItems().at(sorting_.Current());
            status_.task_object = item.id;
            status_.task_slot = item.slot;
        }
        status_.alignment_frames = stage_.stable_frames;
        if (status_.phase == Phase::WRIST_ALIGN || status_.phase == Phase::APPROACH)
            status_.close_block_reason = CloseBlockReason(status_, config_);
    }

    int FingerContacts() const {
        const int object = object_geoms_[std::min(sorting_.Completed(), SortingTask::kCount - 1)];
        const auto &pads = sides_[active_].pads;
        int mask = 0;
        for (int i = 0; i < now_.data->ncon; ++i) {
            const auto &c = now_.data->contact[i];
            if (c.geom1 != object && c.geom2 != object) continue;
            const int other = c.geom1 == object ? c.geom2 : c.geom1;
            if (other == pads[0]) mask |= 1;
            if (other == pads[1]) mask |= 2;
        }
        return mask;
    }

    bool CheckMeasuredState() {
        const auto *d = now_.data;
        auto &arm = *Active().arm;
        auto &other = *Inactive().arm;
        // Recomputed from the joint positions, because the derived transforms in
        // mjData still belong to the previous physics stage.
        now_.tool = arm.ToolPose(d, arm.Joints(d));
        const auto &tcp = now_.tool.position;
        status_.tcp_z = tcp[2];
        status_.gripper_lowest_z = arm.LowestGripperZ(d);
        status_.place_error_m = Status::kNever;
        auto object = cycle_.source.Center();
        if (cycle_.object_in_tcp) {
            object = tcp;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    object[i] += now_.tool.rotation[3 * i + j] * (*cycle_.object_in_tcp)[j];
            status_.place_error_m = std::hypot(
                object[0] - status_.place_world[0], object[1] - status_.place_world[1]);
        }
        if (status_.source_object_ready) cycle_.object_history.Observe(now_.time, object);
        now_.contacts = FingerContacts();
        status_.contact = now_.contacts != 0;
        status_.bilateral_contact = now_.contacts == kBothPads;

        const double active_gap = arm.TableDistance(d);
        const double other_gap = other.TableDistance(d);
        status_.clearance_m = std::min(active_gap, other_gap);
        if (other_gap < config_.minimum_clearance_m) return Fail("INACTIVE_ARM_TABLE_CLEARANCE");
        if (active_gap < .5 * config_.grasp_clearance_m) return Fail("MEASURED_TABLE_CLEARANCE");
        // Until the swing has died out the arms are not where they are commanded.
        if (status_.phase == Phase::SETTLE) return true;
        const auto held = ArmCommand(Inactive());
        const auto measured = other.Joints(d);
        double gap = 0.;
        std::string failure;
        if (!other.CheckMotion(d, measured, held, config_.minimum_clearance_m, &gap, false, false,
                &failure))
            return Fail("INACTIVE_ARM_" + failure);
        if (!Tracks(held, measured)) return Fail("INACTIVE_ARM_TRACKING_ERROR");
        return true;
    }
    bool Fail(const std::string &reason) {
        Abort(reason);
        return false;
    }
    static bool Tracks(const ArmJoints &command, const ArmJoints &measured) {
        for (int i = 0; i < 7; ++i)
            if (std::abs(command[i] - measured[i]) > kMaxTrackingErrorRad) return false;
        return true;
    }

    // The camera throws once its rendering has stopped after an error. Phases that need no
    // image still finish, and the others fail in CheckSupervision.
    bool NextFrame() {
        if (camera_failed_) return false;
        try {
            return frames_(sequence_, &frame_);
        } catch (const std::exception &) {
            camera_failed_ = true;
            return false;
        }
    }
    void ProcessFrame() {
        const auto &item = Item();
        const auto view = DepthView(frame_, config_.min_depth_m);
        const auto camera = Calibration(frame_);
        const double age_limit = CameraAgeLimit(status_.phase, config_);
        const bool acquiring =
            status_.phase == Phase::OBSERVE || status_.phase == Phase::HEAD_ALIGN;
        auto &c = cycle_;
        sequence_ = status_.frame_sequence = frame_.sequence;
        c.image_time = frame_.time;
        c.pixels = detector_.Detect(ColorView(frame_), item.color);
        c.rgbd = ObserveRgbdCube(view, camera, c.pixels, item.color, config_.object_height_m,
            now_.time, age_limit);
        if (acquiring && c.rgbd.valid) c.rgbd_yaw = c.rgbd.yaw_rad;
        if (!acquiring && status_.phase != Phase::PLACE_VERIFY && status_.source_object_ready) {
            // A fingertip can bias a full fit before the fit fails. Prefer the
            // current depth evidence for the known object position, taken at the
            // exposure time of this frame.
            auto expected = c.source.Center();
            const bool predicted = !c.object_in_tcp ||
                (status_.bilateral_contact && c.object_history.At(frame_.time, .05, &expected));
            const auto matched = CorroborateRgbdCube(view, camera, item.color,
                config_.object_height_m, expected, c.rgbd_yaw, now_.time, age_limit);
            if (predicted && matched.valid) {
                c.rgbd = matched;
                c.rgbd_yaw = matched.yaw_rad;
            } else if (!predicted || !c.rgbd.valid || Distance(c.rgbd.center, expected) > .005) {
                c.rgbd = {};
            }
        }
        status_.target_depth_pixels = c.rgbd.valid_depth_pixels;
        status_.target_fit_error_px = c.rgbd.fit_error_px;
        if (c.rgbd.valid) {
            c.rgbd_time = frame_.time;
            status_.observed_object = c.rgbd.top;
            if (!c.rgbd.partial)
                sorting_.TrySelect(now_.time, {{item.color, true, c.rgbd.center,
                    c.pixels.confidence, frame_.time, frame_.sequence}},
                    config_.head_target_age_limit_s);
        }
        if (acquiring) {
            const bool on_table =
                c.rgbd.valid && std::abs(c.rgbd.top[2] - ObjectTopZ()) < .015;
            c.source.Observe(frame_.sequence, on_table, c.rgbd.center);
            status_.source_object_ready = c.source.Ready();
            status_.source_object = c.source.Center();
            // The queue must follow this object, otherwise it never counts as placed.
            if (on_table && sorting_.Current() >= 0 && !c.opening_preparing) {
                c.target = {c.rgbd.center[0], c.rgbd.center[1], TravelZ()};
                c.have_target = true;
            }
        }
        if (!status_.place_locked) LocatePlacement(view, camera);
    }
    void LocatePlacement(const RgbdView &view, const CameraCalibration &camera) {
        const auto marker = detector_.Detect(ColorView(frame_), Item().marker, 80.);
        Point center{};
        auto &place = status_.place_world;
        int &samples = cycle_.place_samples;
        status_.place_visible = ObserveRgbdRegion(view, camera, marker, Item().marker,
            PlacementSurfaceZ(config_) + .001, now_.time, config_.head_target_age_limit_s,
            &center);
        if (!status_.place_visible) {
            samples = 0;
            return;
        }
        if (samples && Distance(center, place) > .01) samples = 0;
        for (int i = 0; i < 3; ++i) place[i] = (place[i] * samples + center[i]) / (samples + 1);
        status_.place_locked = ++samples >= kStableFrames;
    }

    // False ends the tick, after an abort or to wait with the arm held.
    bool CheckSupervision() {
        const auto &c = cycle_;
        const Phase phase = status_.phase;
        status_.target_valid = c.rgbd.valid;
        status_.target_partial = c.rgbd.partial;
        status_.target_age_s = ObservationAge(now_.time, c.rgbd_time);
        // The search holds both arms still, so there a running stream is enough.
        // Every later phase needs the target itself.
        const double age = phase == Phase::OBSERVE ? ObservationAge(now_.time, c.image_time) :
            status_.target_valid ? status_.target_age_s : Status::kNever;
        const bool fresh_camera = age <= CameraAgeLimit(phase, config_);
        if (RequiresFreshCamera(phase) && !fresh_camera && (camera_failed_ || Elapsed() > 1.))
            return Fail(camera_failed_ ? "CAMERA_FAILED" : "CAMERA_STREAM_STALE");
        if (Elapsed() > stage_.budget.Limit())
            return Fail("PHASE_TIMEOUT");
        const bool lost = IsCarrying(phase) && !status_.bilateral_contact;
        if (!lost) cycle_.lost_contact_since = -1.;
        if (!lost && (!IsCarrying(phase) || fresh_camera)) return true;
        follower_.Pause();
        status_.path_reached = false;
        if (lost) {
            if (cycle_.lost_contact_since < 0.) cycle_.lost_contact_since = now_.time;
            if (now_.time - cycle_.lost_contact_since > .15) Abort("HELD_CONTACT_LOST");
        }
        return false;
    }

    // Tool position and object top, compared in the image at the height of the top.
    WristTarget ObserveAlignment() const {
        WristTarget result;
        if (!status_.target_valid || status_.target_age_s > config_.align_target_age_limit_s)
            return result;
        const auto camera = Calibration(frame_);
        const auto &top = cycle_.rgbd.top;
        const auto &tcp = now_.tool.position;
        const auto object = ProjectWorld(camera, top);
        const auto tool = ProjectWorld(camera, {tcp[0], tcp[1], top[2]});
        if (!object.valid || !tool.valid) return result;
        result.valid = true;
        result.world = top;
        result.error_px = std::hypot(tool.u - object.u, tool.v - object.v);
        return result;
    }
    bool RefineTarget(const Point &observed) {
        auto &target = cycle_.target;
        if (Distance(observed, {target[0], target[1], ObjectTopZ()}) > kMaxTargetJumpM)
            return Fail("TARGET_REPROJECTION_OUTLIER");
        for (int i = 0; i < 2; ++i)
            target[i] += .5 * std::clamp(observed[i] - target[i], -.012, .012);
        return true;
    }

    // Planning. The search runs on the worker, and the arm holds until it returns.
    bool Submit(GraspPlanRequest request) {
        request.object_geom = Item().geom;
        request.command_start = ArmCommand(Active());
        plan_id_ = Active().planner->Submit(now_.data, request);
        status_.planning = plan_id_ != 0;
        if (plan_id_) ++status_.plans_submitted;
        return status_.planning;
    }
    bool Poll(GraspPlanResult *result) {
        if (!plan_id_ || !Active().planner->Poll(plan_id_, result)) return false;
        plan_id_ = 0;
        status_.planning = false;
        status_.planning_ms = result->planning_ms;
        return result->valid || Fail("OMPL_" + result->failure);
    }
    bool Receive(GraspPlanResult *result) {
        if (!Poll(result)) return false;
        status_.ik_residual_m = result->ik_residual_m;
        if (!OmplGraspWorker::SnapshotCompatible(model_, now_.data, result->snapshot_qpos)) {
            if (++stale_plans_ >= kMaxStalePlans) Abort("OMPL_SNAPSHOT_MOVED");
            return false;
        }
        stale_plans_ = 0;
        return true;
    }
    bool LoadPath(const JointPath &path, const std::vector<double> &snapshot) {
        if (UsesPathExecutionBudget(status_.phase) &&
            !stage_.budget.Admit(path, PathSpeed(), config_.control_period_s, Elapsed()))
            return Fail(std::string(PhaseName(status_.phase)) + "_EXECUTION_BUDGET");
        if (!follower_.Load(path)) return Fail("OMPL_EMPTY_PATH");
        if (ServoActive()) {
            cycle_.servo.RestartReference();
            cycle_.progress = {};
        }
        cycle_.path_snapshot = snapshot;
        cycle_.nominal = path.front();
        cycle_.goal = path.back();
        have_path_ = true;
        status_.endpoint_settled_s = status_.endpoint_residual_s = 0.;
        status_.path_waypoints = path.size();
        status_.path_index = 0;
        return true;
    }

    ToolTransform PathReference(const ArmJoints &nominal) {
        auto &arm = *Active().arm;
        const auto *d = now_.data;
        const Phase phase = status_.phase;
        // Folding and unfolding happen next to the body and move with it.
        if (phase == Phase::SIDE_EXTEND || phase == Phase::PARK_ARM)
            return arm.ToolPose(d, nominal);
        auto reference = arm.ToolPoseAtSnapshot(d, cycle_.path_snapshot, nominal);
        if (phase == Phase::CLEAR_TABLE) {
            // Horizontally this path keeps its distance from the body. Its height
            // and attitude belong to the table.
            const auto local = arm.ToolPose(d, nominal);
            reference.position[0] = local.position[0];
            reference.position[1] = local.position[1];
        }
        if (phase == Phase::LIFT_VERIFY && cycle_.lift_aligned)
            reference = LiftHandoffReference(
                reference, cycle_.lift_start, cycle_.lift_end, *cycle_.close_reference);
        return reference;
    }

    // One step along the loaded path. True when the end is reached and settled.
    bool Advance(double clearance, double goal_error = 0.) {
        auto &arm = *Active().arm;
        const auto *d = now_.data;
        const auto measured = arm.Joints(d);
        const auto previous = ArmCommand(Active());
        if (!Tracks(previous, measured)) return Fail("ARM_TRACKING_ERROR");
        const bool servo_active = ServoActive();
        auto progress = cycle_.progress;
        ArmJoints offset{};
        double scale = 1.;
        if (servo_active) {
            const auto target =
                arm.DifferentialTarget(d, previous, PathReference(cycle_.nominal));
            if (!target.valid)
                return Fail(std::string("PATH_REFERENCE_INVALID/") + target.failure);
            for (int i = 0; i < 7; ++i) offset[i] = target.joints[i] - cycle_.nominal[i];
            // Wait on the path for a servo that falls behind, well inside its
            // correction range of 25 mm and 0.12 rad.
            scale = std::min(std::clamp((.008 - target.position_error_m) / .004, 0., 1.),
                std::clamp((.04 - target.angle_error_rad) / .02, 0., 1.));
            if (UsesSmoothPathClock(status_.phase, stage_.pregrasp_correction))
                scale = progress.Step(scale, now_.dt);
        }
        auto step = follower_.Step(servo_active ? cycle_.nominal : previous, measured,
            PathSpeed() * now_.dt, now_.dt, goal_error, servo_active ? &offset : nullptr, scale);
        if (!step.valid) return Fail("PATH_FOLLOWER_INVALID");
        const auto nominal = step.next;
        auto servo = cycle_.servo;
        if (servo_active) {
            ArmJoints velocity{};
            for (int i = 0; i < 7; ++i)
                velocity[i] = (nominal[i] - cycle_.nominal[i]) / now_.dt;
            // The planned joints also guide the redundant motion, which would
            // otherwise drift off the checked path.
            const auto corrected = servo.StepQp(arm, d, previous, PathReference(nominal),
                now_.dt, config_.joint_speed_rad_s, &velocity, &nominal);
            if (!corrected.valid)
                return Fail(std::string("PATH_TRACKING_INVALID/") + corrected.failure);
            step.next = corrected.joints;
        }
        const bool near_object = IsNearObject(status_.phase);
        double gap = 0.;
        std::string reason;
        if (!arm.CheckMotion(d, previous, step.next, clearance, &gap, near_object,
                status_.gripper_close, &reason) ||
            !arm.CheckMotion(d, measured, step.next, clearance, &gap, near_object,
                status_.gripper_close, &reason)) {
            status_.clearance_m = gap;
            return Fail("NEXT_STEP_COLLISION/" + reason);
        }
        SetArmCommand(step.next);
        RecordWayOut(step.next);
        if (servo_active) {
            cycle_.nominal = nominal;
            cycle_.servo = servo;
            cycle_.progress = progress;
            now_.servo_advanced = true;
            velocity_ = servo.Velocity();
        }
        status_.path_index = follower_.Index();
        status_.arm_speed_rad_s = step.measured_speed_rad_s;
        status_.endpoint_settled_s = step.settled_time_s;
        status_.endpoint_residual_s = step.residual_time_s;
        if (step.replan) {
            have_path_ = false;
            ++status_.endpoint_replans;
            if (status_.phase == Phase::PREGRASP && !stage_.pregrasp_correction) {
                // The joint path has ended and settled. The rest is a short
                // correction of the tool pose.
                stage_.pregrasp_correction = true;
                cycle_.servo = {};
                cycle_.progress = {};
            }
        }
        return step.reached;
    }

    void RecordWayOut(const ArmJoints &joints) {
        const Phase phase = status_.phase;
        if (phase != Phase::SIDE_EXTEND && phase != Phase::CLEAR_TABLE &&
            phase != Phase::PREGRASP)
            return;
        const auto &last = cycle_.way_out.empty() ? entry_ : cycle_.way_out.back();
        for (int i = 0; i < 7; ++i) {
            if (std::abs(joints[i] - last[i]) < kWayOutSpacingRad) continue;
            cycle_.way_out.push_back(joints);
            return;
        }
    }

    // Plans to a TCP position when needed and follows the path.
    bool MoveTo(const Point &goal, double clearance, const ArmJoints *seed = nullptr) {
        auto &c = cycle_;
        const Phase phase = status_.phase;
        if (have_path_ && Distance(goal, c.goal_position) > kGoalShiftM) have_path_ = false;
        if (!have_path_) {
            status_.path_reached = false;
            if (!plan_id_) {
                GraspPlanRequest request;
                request.seed = seed ? *seed : Active().arm->Joints(now_.data);
                request.goal = goal;
                request.rotation = c.placement.valid ? c.placement.rotation : c.route.rotation;
                request.structured_opening =
                    phase == Phase::CLEAR_TABLE || phase == Phase::PREGRASP;
                request.travel_clearance = clearance;
                request.budget_s = config_.planner_timeout_s;
                request.minimum_joint_margin_rad =
                    PlanningJointMargin(phase, status_.gripper_close);
                request.options.near_object = IsNearObject(phase);
                request.options.cartesian =
                    phase == Phase::PREGRASP || request.options.near_object;
                request.options.holding_object = status_.gripper_close;
                if (Submit(request)) c.goal_position = goal;
                return false;
            }
            GraspPlanResult result;
            if (!Receive(&result)) return false;
            // The target moved during the search.
            if (Distance(goal, c.goal_position) > kGoalShiftM) return false;
            if (!LoadPath(result.path.waypoints, result.snapshot_qpos)) return false;
        }
        auto arrival = goal;
        if (phase == Phase::CLEAR_TABLE) {
            // Shift the goal by the motion of the body since planning.
            const auto planned =
                Active().arm->ToolPoseAtSnapshot(now_.data, c.path_snapshot, c.goal);
            const auto live = PathReference(c.goal);
            for (int i = 0; i < 2; ++i) arrival[i] += live.position[i] - planned.position[i];
        }
        status_.ik_residual_m = Distance(now_.tool.position, arrival);
        const bool reached = Advance(clearance, status_.ik_residual_m);
        status_.path_reached = reached && status_.ik_residual_m < kPositionToleranceM;
        return status_.path_reached;
    }

    void Settle() {
        const double step = config_.joint_speed_rad_s * now_.dt;
        bool calm = stage_.calm_since >= 0.;
        for (int i = kFirstArmJoint[0]; i < kJointCount; ++i) {
            command_[i] += std::clamp(rest_[i] - command_[i], -step, step);
            const double position = JointPosition(i);
            stage_.lowest[i] = std::min(stage_.lowest[i], position);
            stage_.highest[i] = std::max(stage_.highest[i], position);
            calm = calm && stage_.highest[i] - stage_.lowest[i] <= kSettleSwingRad;
        }
        if (!calm) {
            stage_.calm_since = now_.time;
            for (int i = kFirstArmJoint[0]; i < kJointCount; ++i)
                stage_.lowest[i] = stage_.highest[i] = JointPosition(i);
        }
        if (now_.time - stage_.calm_since < kSettleWindowS) return;
        entry_ = Active().arm->Joints(now_.data);
        Enter(Phase::OBSERVE);
    }

    void Observe() {
        if (cycle_.have_target && status_.target_valid) {
            Enter(Phase::HEAD_ALIGN);
            return;
        }
        // Look at the table until the object appears.
        const double step = config_.joint_speed_rad_s * now_.dt;
        command_[kHeadYaw] += std::clamp(-command_[kHeadYaw], -step, step);
        command_[kHeadPitch] +=
            std::clamp(kHeadSearchPitchRad - command_[kHeadPitch], -step, step);
    }

    void AlignHead() {
        auto &c = cycle_;
        if (!c.opening_preparing && status_.target_valid &&
            status_.target_age_s <= config_.head_target_age_limit_s) {
            CenterTarget();
            // The head and the target stay fixed from here on.
            if (stage_.stable_frames >= kStableFrames && status_.place_locked &&
                !ObjectOnSlot() && c.source.Freeze())
                c.opening_preparing = true;
        }
        // A repeated task leaves the objects of the previous one where they are.
        if (!c.opening_preparing && now_.fresh && ObjectPlaced(ObjectOnSlot())) {
            const int already_placed = status_.already_placed + 1;
            NextObject();
            status_.already_placed = already_placed;
            return;
        }
        if (!c.opening_preparing || !HasFreshOpeningObservation(status_, config_)) return;
        if (!c.route_submitted) SubmitRoute();
        if (PollRoute() && have_path_) Enter(Phase::SIDE_EXTEND, true);
    }
    bool ObjectOnSlot() const {
        const auto &object = cycle_.rgbd.center;
        const auto &slot = status_.place_world;
        return status_.place_locked && status_.target_valid && !status_.target_partial &&
            std::hypot(object[0] - slot[0], object[1] - slot[1]) < kOccupiedSlotM;
    }
    void CenterTarget() {
        const double du = cycle_.pixels.u - frame_.cx;
        const double dv = cycle_.pixels.v - frame_.cy;
        status_.head_error_u_px = du;
        status_.head_error_v_px = dv;
        status_.head_yaw_rad = JointPosition(kHeadYaw);
        status_.head_pitch_rad = JointPosition(kHeadPitch);
        const double limit = config_.joint_speed_rad_s;
        const auto turn = [&](int index, double velocity) {
            const auto *range = model_->jnt_range + 2 * model_->actuator_trnid[2 * index];
            command_[index] =
                std::clamp(command_[index] + std::clamp(velocity, -limit, limit) * now_.dt,
                    range[0] + .01, range[1] - .01);
        };
        turn(kHeadYaw, -config_.head_align_gain * du / frame_.fx);
        turn(kHeadPitch, config_.head_align_gain * dv / frame_.fy);
        if (!now_.fresh) return;
        const bool centered = std::hypot(du, dv) < config_.image_center_tolerance_px;
        stage_.stable_frames = centered ? stage_.stable_frames + 1 : 0;
    }
    // One request covers the whole pickup, so the arm starts only when every
    // segment up to the lift has a solution.
    void SubmitRoute() {
        auto &c = cycle_;
        const double yaw = BaseYaw();
        const double lateral = active_ == 0 ? kRouteLateralM : -kRouteLateralM;
        const auto *base = now_.data->xpos + 3 * base_body_;
        c.clear_position = {
            base[0] + kRouteForwardM * std::cos(yaw) - lateral * std::sin(yaw),
            base[1] + kRouteForwardM * std::sin(yaw) + lateral * std::cos(yaw), TravelZ()};
        GraspPlanRequest request;
        request.whole_route = true;
        request.structured_opening = true;
        request.seed = entry_;
        request.side = {0., active_ == 0 ? kHalfPi : -kHalfPi, 0., 1.2, 0., 0., 0.};
        request.clear = c.clear_position;
        request.goal = c.target;
        request.grasp_z = GraspZ();
        request.lift_z = LiftZ();
        request.travel_clearance = PlanningTravelClearance(config_);
        request.grasp_clearance = config_.grasp_clearance_m;
        request.budget_s = config_.route_planner_timeout_s;
        request.opening_time_budget_s = config_.phase_timeout_s;
        request.opening_speed_rad_s = NominalPathSpeed(Phase::SIDE_EXTEND, false, config_);
        if (!Submit(request)) return;
        c.route_submitted = true;
        c.route_target = c.target;
    }
    bool PollRoute() {
        auto &c = cycle_;
        if (!c.route_submitted || c.route_ready) return c.route_ready;
        GraspPlanResult result;
        const bool received = Poll(&result);
        if (plan_id_) return false;
        if (result.route.candidate_index >= 0)
            status_.grasp_candidate = result.route.candidate_index;
        status_.route_ik_residual_m = result.route.position_error_m;
        status_.route_angle_residual_rad = result.route.angle_error_rad;
        if (!received) return false;
        stale_plans_ = 0;
        if (Distance(c.target, c.route_target) > kGoalShiftM ||
            !OmplGraspWorker::SnapshotCompatible(
                model_, now_.data, result.snapshot_qpos, true)) {
            c.route_submitted = false;
            return false;
        }
        c.route = std::move(result.route);
        c.clear_position = c.route.clear_position;
        c.servo = ArmPoseServo{};
        c.progress = ArmPathProgressLimiter{};
        status_.ik_residual_m = c.route.position_error_m;
        c.route_ready = true;
        return LoadPath(c.route.side_path, result.snapshot_qpos);
    }

    void ExtendSide() {
        if (!Advance(config_.minimum_clearance_m)) return;
        cycle_.clear_position = Active().arm->ClearWaypoint(now_.data, cycle_.route, true);
        Enter(Phase::CLEAR_TABLE);
    }
    // The gripper turns to its grasp attitude beside the table, before it moves
    // forward over it.
    void ClearTable() {
        if (!have_path_ && !plan_id_)
            cycle_.clear_position = Active().arm->ClearWaypoint(now_.data, cycle_.route, true);
        if (MoveTo(cycle_.clear_position, config_.minimum_clearance_m, &cycle_.route.clear))
            Enter(Phase::PREGRASP);
    }
    void Pregrasp() {
        if (MoveTo({cycle_.target[0], cycle_.target[1], TravelZ()}, config_.minimum_clearance_m,
                &cycle_.route.high))
            Enter(Phase::WRIST_ALIGN);
    }

    void CancelAlignment() {
        DropPath();
        status_.path_reached = false;
        stage_.stable_frames = 0;
        stage_.alignment.Reset();
    }
    // Aligns above the object, then descends in short segments. Every segment ends
    // with a new alignment, because the floating base keeps moving.
    void Approach() {
        auto &c = cycle_;
        const bool descending = status_.phase == Phase::APPROACH;
        const auto observation = ObserveAlignment();
        status_.target_error_px = observation.valid ? observation.error_px : Status::kNever;
        if (!observation.valid) {
            CancelAlignment();
            const bool missing = !status_.target_valid ||
                                status_.target_age_s > config_.align_target_age_limit_s;
            if (missing && Elapsed() > 1.) Abort("HEAD_TARGET_MISSING");
            return;
        }
        if (now_.fresh && !RefineTarget(observation.world)) return;
        const double tcp_z = now_.tool.position[2];
        double &segment_z = stage_.segment_z;
        const auto next_segment = [&](double from) {
            segment_z = NextDescentHeight(
                from, GraspZ(), config_.approach_step_m, kLastApproachStepM);
        };
        if (descending) {
            if (!std::isfinite(segment_z)) next_segment(tcp_z);
            if (*AlignmentBlockReason(status_, config_) && !stage_.approach_correcting) {
                CancelAlignment();
                segment_z = std::max(GraspZ(), tcp_z);
                stage_.approach_correcting = true;
            }
        }
        Point goal = {c.target[0], c.target[1], descending ? segment_z : TravelZ()};
        if (have_path_ || plan_id_) {
            goal[0] = c.goal_position[0];
            goal[1] = c.goal_position[1];
        }
        const bool reached = MoveTo(goal, config_.grasp_clearance_m,
            descending ? &c.route.grasp : &c.route.high);
        if (status_.phase == Phase::ABORT) return;
        stage_.alignment.Observe(sequence_, reached, status_.target_error_px);
        if (reached && now_.fresh && stage_.alignment.NeedsCorrection()) {
            // Arrived within the position tolerance, but the image disagrees.
            CancelAlignment();
            return;
        }
        UpdateCloseReadiness();
        if (stage_.stable_frames < kStableFrames) return;
        if (!descending) {
            Enter(Phase::APPROACH);
        } else if (segment_z > GraspZ() + 1e-6) {
            CancelAlignment();
            stage_.approach_correcting = false;
            next_segment(std::min(segment_z, tcp_z));
        } else if (status_.close_block_reason.empty()) {
            EnterContact(Phase::CLOSE_PREPARE);
        }
    }
    void UpdateCloseReadiness() {
        stage_.stable_frames = stage_.alignment.GoodFrames();
        status_.alignment_frames = stage_.stable_frames;
        status_.target_locked = cycle_.have_target;
        status_.close_block_reason = CloseBlockReason(status_, config_);
    }

    // The servo keeps its velocity and acceleration through both transitions.
    void EnterContact(Phase next) {
        cycle_.grasp_tcp_z = now_.tool.position[2];
        cycle_.servo.RestartReference();
        status_.gripper_close = next == Phase::CLOSE;
        Enter(next);
        stage_.anchor = ArmCommand(Active());
    }
    // Holds the tool where the arm stopped. False after an abort.
    bool HoldTool() {
        auto &arm = *Active().arm;
        const auto *d = now_.data;
        const auto command = ArmCommand(Active());
        const auto measured = arm.Joints(d);
        const bool held = status_.bilateral_contact;
        auto reference = arm.ToolPose(d, stage_.anchor);
        if (stage_.unloading) reference.position[2] += config_.grasp_clearance_m;
        auto servo = cycle_.servo;
        const auto step =
            servo.StepQp(arm, d, command, reference, now_.dt, config_.joint_speed_rad_s);
        if (!step.valid) return Fail(std::string("HOLD_TRACKING_INVALID/") + step.failure);
        if (!Tracks(command, measured)) return Fail("ARM_TRACKING_ERROR");
        const auto safe = [&](const ArmJoints &from, const ArmJoints &to, bool holding) {
            return arm.CheckMotion(d, from, to, config_.grasp_clearance_m, nullptr, true, holding,
                &hold_reason_);
        };
        if (safe(command, step.joints, held) && safe(measured, step.joints, held)) {
            SetArmCommand(step.joints);
            cycle_.servo = servo;
            cycle_.close_reference = reference;
            now_.servo_advanced = true;
            velocity_ = servo.Velocity();
            return true;
        }
        // The object still rests on the table while the fingers close. Skip the
        // correction, but only when the arm itself is clear where it is.
        if (hold_reason_ != "HELD_OBJECT_CONTACT" || !safe(measured, command, false))
            return Fail("HOLD_COLLISION/" + hold_reason_);
        cycle_.servo = ArmPoseServo{};
        return true;
    }

    // Brakes above the grasp point and aligns once more before the fingers move.
    void PrepareClose() {
        if (status_.gripper_close || status_.contact) {
            Abort("CLOSE_PREPARATION_NOT_EMPTY");
            return;
        }
        if (!HoldTool()) return;
        const bool settled = CommandSettled(cycle_.servo, config_.control_period_s);
        const auto observation = ObserveAlignment();
        status_.target_error_px = observation.valid ? observation.error_px : Status::kNever;
        if (now_.fresh && observation.valid && !RefineTarget(observation.world)) return;
        status_.ik_residual_m =
            Distance(now_.tool.position, {cycle_.target[0], cycle_.target[1], GraspZ()});
        const bool in_place = status_.ik_residual_m < kPositionToleranceM;
        status_.path_reached = now_.servo_advanced && settled && in_place;
        stage_.alignment.Observe(sequence_, status_.path_reached && observation.valid,
            status_.target_error_px);
        UpdateCloseReadiness();
        if (!settled) status_.close_block_reason = "WAIT_CAPTURE_BRAKING";
        if (observation.valid && settled &&
            (!in_place || stage_.alignment.NeedsCorrection())) {
            Enter(Phase::APPROACH);
        } else if (stage_.stable_frames >= kStableFrames && status_.close_block_reason.empty()) {
            EnterContact(Phase::CLOSE);
        }
    }

    bool GripperClosed() const {
        return std::abs(grippers_[active_].Value() - config_.close_target) < 1e-10;
    }
    void Close() {
        auto &arm = *Active().arm;
        const auto *d = now_.data;
        const bool held = status_.bilateral_contact;
        const auto previous = ArmCommand(Active());
        // Take the weight off the table only after the fingers have finished.
        // Two contacts before that can still be a squeeze against the support.
        stage_.unloading = stage_.unloading || (held && GripperClosed());
        if (!HoldTool()) return;
        const auto command = ArmCommand(Active());
        stage_.contact_seen = stage_.contact_seen || status_.contact;
        // Lowest vertical distance between commanded and measured object. Its
        // points lie within this radius around the TCP.
        const double radius =
            kMaxHeldOffsetM + std::sqrt(3.) * .5 * config_.object_height_m;
        const auto desired = arm.ToolPose(d, command);
        const double bound =
            RigidPointVerticalBound(desired.position[2] - now_.tool.position[2],
                now_.tool.rotation, desired.rotation, radius);
        const double tolerance = config_.readiness_tolerance_m;
        now_.closing_allowed = held ||
            stage_.close_tracking.Observe(now_.servo_advanced &&
                CommandSettled(cycle_.servo, config_.control_period_s),
                bound - .0005 + tolerance, now_.dt, tolerance);
        if (!now_.closing_allowed && !stage_.contact_seen && now_.servo_advanced &&
            status_.source_object_ready) {
            auto next = grippers_[active_];
            now_.closing_allowed = next.Advance(config_.close_target, now_.dt) &&
                arm.FreeClosureSafe(d, previous, command, next.Value(), status_.source_object,
                    config_.object_height_m);
        }
        const bool closed = GripperClosed();
        const bool safe = held && closed &&
            arm.CheckMotion(d, arm.Joints(d), command, config_.grasp_clearance_m, nullptr, true,
                true, &hold_reason_);
        // Plan the lift while the contact is being confirmed.
        if (safe) PrepareLift();
        else CancelLift();
        if (status_.phase == Phase::ABORT) return;
        const bool observed = HasFreshLiftObservation(status_, config_);
        const bool start_ready =
            stage_.lift_start.Observe(safe && observed, bound, now_.dt, tolerance);
        status_.close_block_reason = !now_.closing_allowed ? "WAIT_CLOSE_TRACKING_READINESS" :
            !closed ? "WAIT_GRIPPER_COMMAND" :
            !held ? "WAIT_BILATERAL_CONTACT" :
            !safe ? "WAIT_CONTACT_TRANSFER/" + hold_reason_ :
            !have_path_ ? "WAIT_LIFT_PLAN" :
            !start_ready ? "WAIT_LIFT_TRACKING_READINESS" : "WAIT_CONTACT_TRANSFER_SETTLING";
        if (stage_.transfer.Observe(held, safe, now_.dt, have_path_ && observed && start_ready))
            StartLift();
        else if (Elapsed() > 2.)
            Abort(held ? "CONTACT_TRANSFER_UNSAFE" : "BILATERAL_CONTACT_FAILED");
    }
    void CancelLift() {
        if (plan_id_ || have_path_) Active().planner->Cancel();
        plan_id_ = 0;
        have_path_ = false;
        status_.planning = false;
        cycle_.path_snapshot.clear();
    }
    void PrepareLift() {
        auto &c = cycle_;
        if (have_path_ &&
            !OmplGraspWorker::SnapshotCompatible(model_, now_.data, c.path_snapshot)) {
            CancelLift();
            if (++stale_plans_ >= kMaxStalePlans) {
                Abort("OMPL_SNAPSHOT_MOVED");
                return;
            }
        }
        if (!have_path_ && !plan_id_) {
            GraspPlanRequest request;
            request.seed = c.route.lift;
            request.goal = {c.target[0], c.target[1], LiftZ()};
            request.rotation = c.route.rotation;
            request.travel_clearance = config_.grasp_clearance_m;
            request.budget_s = config_.planner_timeout_s;
            request.options.near_object = true;
            request.options.cartesian = true;
            request.options.holding_object = true;
            if (Submit(request)) c.goal_position = request.goal;
        }
        GraspPlanResult result;
        if (plan_id_ && Receive(&result)) LoadPath(result.path.waypoints, result.snapshot_qpos);
    }
    void StartLift() {
        auto &c = cycle_;
        auto &arm = *Active().arm;
        const auto &tcp = now_.tool.position;
        if (!c.close_reference) {
            Abort("CLOSE_REFERENCE_NOT_COMMITTED");
            return;
        }
        if (!c.source.Ready()) {
            Abort("SOURCE_OBJECT_NOT_QUALIFIED");
            return;
        }
        // The hold kept moving after the plan was made, so the lift starts from the
        // held pose and fades into the planned one.
        c.lift_start = arm.ToolPoseAtSnapshot(now_.data, c.path_snapshot, c.nominal);
        c.lift_end = arm.ToolPoseAtSnapshot(now_.data, c.path_snapshot, c.goal);
        c.lift_aligned = true;
        // Object position in the tool, from the last unobstructed view.
        const auto &center = c.source.Center();
        if (Distance(center, tcp) > kMaxHeldOffsetM) {
            Abort("HELD_OFFSET_OUTLIER");
            return;
        }
        c.pickup_rotation = now_.tool.rotation;
        Point offset{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                offset[i] += c.pickup_rotation[3 * j + i] * (center[j] - tcp[j]);
        c.object_in_tcp = status_.held_object_in_tcp = offset;
        status_.close_block_reason.clear();
        Enter(Phase::LIFT_VERIFY, true);
    }

    void Lift() {
        const bool reached = MoveTo({cycle_.target[0], cycle_.target[1], LiftZ()},
            config_.grasp_clearance_m, &cycle_.route.lift);
        if (status_.phase == Phase::ABORT) return;
        double &since = stage_.lifted_since;
        if (!reached || status_.observed_object[2] <=
                config_.table_top_z + config_.lift_success_height_m)
            since = -1.;
        else if (since < 0.)
            since = now_.time;
        if (since >= 0. && now_.time - since > .3) Enter(Phase::PLACE_TRANSIT);
        else if (Elapsed() > 10.) Abort("VISUAL_LIFT_VERIFY_FAILED");
    }

    void Transit() {
        auto &c = cycle_;
        if (!status_.place_locked) {
            Abort("PLACE_TARGET_MISSING");
            return;
        }
        if (!c.placement.valid && !PlanPlacement()) return;
        if (MoveTo(c.placement.high, config_.grasp_clearance_m)) Enter(Phase::PLACE_LOWER);
    }
    // One request checks the transit, the descent and the retreat.
    bool PlanPlacement() {
        auto &c = cycle_;
        if (!plan_id_) {
            GraspPlanRequest request;
            request.placement_route = true;
            request.rotation = c.pickup_rotation;
            request.object_in_tcp = c.object_in_tcp.value();
            request.object_goal = status_.place_world;
            request.object_goal[2] = PlacementObjectCenterZ(config_);
            request.lift_z = LiftZ();
            request.travel_clearance = config_.grasp_clearance_m;
            request.budget_s = config_.route_planner_timeout_s;
            request.options.holding_object = true;
            request.options.near_object = true;
            request.options.cartesian = true;
            Submit(request);
            return false;
        }
        GraspPlanResult result;
        if (!Receive(&result)) return false;
        c.placement = std::move(result.placement);
        if (!c.placement.valid) return Fail("INVALID_PLACE_ROUTE");
        c.retreat_goal = PlacementRetreatGoal(c.placement.high, BaseYaw());
        c.goal_position = c.placement.high;
        status_.placement_yaw_rad = c.placement.yaw_rad;
        status_.release_tcp_z = c.placement.release[2];
        return LoadPath(result.path.waypoints, result.snapshot_qpos);
    }

    void Lower() {
        const auto &tcp = now_.tool.position;
        const double release_z = cycle_.placement.release[2];
        double &segment_z = stage_.segment_z;
        const auto next_segment = [&](double from) {
            segment_z =
                NextDescentHeight(from, release_z, config_.lower_step_m, kLastLowerStepM);
        };
        if (!std::isfinite(segment_z)) next_segment(tcp[2]);
        auto goal = cycle_.placement.release;
        goal[2] = segment_z;
        const bool reached = MoveTo(goal, config_.grasp_clearance_m);
        if (status_.phase == Phase::ABORT) return;
        if (now_.fresh) {
            const double elapsed = now_.time - stage_.release_tcp_time;
            if (stage_.release_tcp_time >= 0. && elapsed > 0.)
                status_.release_tcp_speed_m_s = Distance(tcp, stage_.release_tcp) / elapsed;
            stage_.release_tcp = tcp;
            stage_.release_tcp_time = now_.time;
        }
        status_.release_block_reason = ReleaseBlockReason(status_, config_, release_z);
        if (status_.release_block_reason == "BLOCK_RELEASE_MOTION") {
            if (stage_.release_wait_since < 0.) stage_.release_wait_since = now_.time;
            if (now_.time - stage_.release_wait_since >= config_.release_motion_wait_s) {
                status_.release_motion_waived = true;
                status_.release_block_reason = ReleaseBlockReason(status_, config_, release_z);
            }
        }
        if (!now_.fresh) return;
        if (reached && segment_z > release_z + 1e-6) {
            have_path_ = false;
            next_segment(std::min(segment_z, tcp[2]));
        } else if (!reached || !status_.release_block_reason.empty()) {
            stage_.stable_frames = 0;
        } else if (++stage_.stable_frames >= kStableFrames) {
            status_.gripper_close = false;
            Enter(Phase::RELEASE);
        }
    }
    void Release() {
        if (!status_.contact && Elapsed() > .5) Enter(Phase::RETREAT);
        else if (Elapsed() > 2.) Abort("RELEASE_CONTACT_PERSISTED");
    }
    // Straight up first, then back out of the view of the camera.
    void Retreat() {
        if (cycle_.retreat_raised) {
            if (MoveTo(cycle_.retreat_goal, config_.minimum_clearance_m)) Enter(Phase::PARK_ARM);
        } else if (MoveTo(cycle_.placement.high, config_.grasp_clearance_m)) {
            cycle_.retreat_raised = true;
            have_path_ = false;
            status_.path_reached = false;
        }
    }
    // Back to the joints the arm had when it took over the task.
    void Park() {
        if (status_.gripper_close || status_.contact) {
            Abort("PARK_ARM_NOT_EMPTY");
            return;
        }
        if (!have_path_) {
            if (!plan_id_) {
                GraspPlanRequest request;
                request.joint_goal = entry_;
                request.travel_clearance = PlanningTravelClearance(config_);
                request.budget_s = config_.planner_timeout_s;
                // A hand that never reached the slot goes back the way it came. That
                // is a whole route, so it gets the time of one.
                if (withdrawing_ && !cycle_.placement.valid) {
                    request.way_back.assign(cycle_.way_out.rbegin(), cycle_.way_out.rend());
                    request.budget_s = config_.route_planner_timeout_s;
                    request.preferred_clearance =
                        request.travel_clearance + kWayBackExtraClearanceM;
                }
                request.opening_time_budget_s =
                    PlanningExecutionBudget(Phase::PARK_ARM, config_, Elapsed());
                request.opening_speed_rad_s = PathSpeed();
                Submit(request);
                return;
            }
            GraspPlanResult result;
            if (!Receive(&result)) return;
            cycle_.servo = {};
            if (!LoadPath(result.path.waypoints, result.snapshot_qpos)) return;
        }
        status_.ik_residual_m = Distance(now_.tool.position,
            Active().arm->ToolPose(now_.data, entry_).position);
        if (Advance(config_.minimum_clearance_m, status_.ik_residual_m) &&
            status_.ik_residual_m < kPositionToleranceM)
            Enter(withdrawing_ ? Phase::HAND_BACK : Phase::PLACE_VERIFY);
    }
    // Straight up from the object that the fingers did not take or lost. Over the
    // tray the arm then backs out as it does after a placement.
    void RaiseEmptyHand() {
        const bool open = std::abs(grippers_[active_].Value() - config_.open_target) < 1e-10;
        if (!open || status_.contact) return;
        if (!MoveTo(stage_.withdraw_goal, config_.grasp_clearance_m)) return;
        cycle_.retreat_raised = cycle_.placement.valid;
        Enter(cycle_.placement.valid ? Phase::RETREAT : Phase::PARK_ARM);
    }

    void HandBack() {
        const auto &policy = now_.seed->target_pos;
        if (policy.size() != kJointCount) {
            Abort("INVALID_MODEL_OR_COMMAND");
            return;
        }
        if (stage_.held.empty()) {
            stage_.held_gain_share = GainShare();  // before held marks the hand-back as begun
            stage_.held = command_;
            double distance = 0.;
            for (int i = kFirstUpperJoint; i < kJointCount; ++i)
                distance = std::max(distance, std::abs(policy[i] - command_[i]));
            // The blend is fastest in the middle, at 1.5 times its mean speed.
            stage_.hand_back_s =
                std::max(kHandBackMinimumS, 1.5 * distance / config_.joint_speed_rad_s);
        }
        const double x = std::min(1., Elapsed() / stage_.hand_back_s);
        stage_.policy_share = x * x * (3. - 2. * x);
        for (int i = kFirstUpperJoint; i < kJointCount; ++i)
            command_[i] = stage_.held[i] + stage_.policy_share * (policy[i] - stage_.held[i]);
        if (x < 1.) return;
        EndTask(status_.reason.empty() ? Phase::DONE : Phase::ABORT);
    }
    // From here on every target comes from the policy. Without one for the grippers,
    // the simulator keeps them where they are.
    void EndTask(Phase result) {
        status_.phase = result;
        command_.clear();
        gripper_targets_.clear();
        running_ = false;
    }

    void VerifyPlacement() {
        if (!now_.fresh) return;
        const auto &rgbd = cycle_.rgbd;
        const double top_z = PlacementSurfaceZ(config_) + config_.object_height_m;
        bool settled = false;
        if (rgbd.valid && std::abs(rgbd.top[2] - top_z) < .015) {
            auto verification = status_;
            verification.observed_object = rgbd.center;
            settled = PlacementVerified(verification, config_) &&
                    (stage_.stable_frames == 0 ||
                        Distance(rgbd.center, stage_.placed_object) < .005);
            stage_.placed_object = rgbd.center;
        }
        stage_.stable_frames = settled ? stage_.stable_frames + 1 : 0;
        if (ObjectPlaced(settled)) NextObject();
    }
    bool ObjectPlaced(bool settled) {
        return sorting_.ObservePlacement(sorting_.Current(), settled, sequence_,
            cycle_.rgbd_time, now_.time, config_.target_age_limit_s);
    }
    void NextObject() {
        if (sorting_.Done() || status_.cancelled) {
            Enter(Phase::HAND_BACK);
            return;
        }
        Enter(Phase::OBSERVE);
        cycle_ = ObjectCycle{};
        Status next;
        next.phase = Phase::OBSERVE;
        next.active_arm = status_.active_arm;
        next.already_placed = status_.already_placed;
        next.plans_submitted = status_.plans_submitted;
        next.endpoint_replans = status_.endpoint_replans;
        status_ = next;
        BindObject();
    }

    const Config config_;
    const mjModel *model_;
    FrameSource frames_;
    std::array<Side, 2> sides_;
    std::array<int, SortingTask::kCount> object_geoms_{};
    int base_body_ = -1;

    Status status_;
    bool running_ = false;
    bool cancel_requested_ = false;
    bool withdrawing_ = false;  // the hand is empty and goes straight back to its entry pose
    Phase failed_phase_ = Phase::IDLE;
    double last_tick_ = -1.;
    int active_ = 0;
    SortingTask sorting_;
    ColorDetector detector_;
    perception::RgbdFrame frame_;
    std::uint64_t sequence_ = 0;

    // Issued targets.
    std::vector<double> command_;  // empty until the upper body is taken over
    std::array<double, kJointCount> rest_{};  // mean arm pose under the policy
    double rest_time_ = -1.;
    double takeover_time_ = 0.;
    std::array<ArmJoints, 2> gravity_{};  // measured at gravity_time_
    double gravity_time_ = -1.;
    ArmJoints velocity_{};
    std::array<GripperPositionCommand, 2> grippers_;
    std::vector<double> gripper_targets_;
    PayloadTorqueLimiter payload_;
    PayloadLoadGate payload_load_;

    ArmJoints entry_{};
    ArmPathFollower follower_;
    std::uint64_t plan_id_ = 0;
    int stale_plans_ = 0;
    bool have_path_ = false;
    bool camera_failed_ = false;
    std::string hold_reason_;

    ObjectCycle cycle_;
    Stage stage_;
    Tick now_;
};

MujocoVisualGrasp::MujocoVisualGrasp(Config config, const mjModel *model, FrameSource frames)
    : impl_(std::make_unique<Impl>(std::move(config), model, std::move(frames))) {}
MujocoVisualGrasp::~MujocoVisualGrasp() = default;

void MujocoVisualGrasp::Reset() { impl_->Reset(); }
bool MujocoVisualGrasp::Start(double time) { return impl_->Start(time); }
void MujocoVisualGrasp::Cancel() { impl_->Cancel(); }
bool MujocoVisualGrasp::Running() const { return impl_->Running(); }
void MujocoVisualGrasp::Update(double time, const robot_base::ControlCmd &seed,
    const mjData *data, robot_base::ControlCmd *output) {
    impl_->Update(time, seed, data, output);
}
std::uint64_t MujocoVisualGrasp::TakeoverMask() const { return impl_->TakeoverMask(); }
const Status &MujocoVisualGrasp::GetStatus() const { return impl_->GetStatus(); }
const std::vector<double> &MujocoVisualGrasp::GetAuxiliaryTargetPos() const {
    return impl_->GripperTargets();
}

void GraspRequests::Reset() {
    answer_ = {};
    detail_.clear();
    requested_ = false;
}

void GraspRequests::Handle(double time, const robot_base::InteractionRequest &request,
    MujocoVisualGrasp *task) {
    using Operation = robot_base::InteractionRequest::Operation;
    using Answer = robot_base::InteractionStatus::Phase;
    if (request.operation == Operation::NONE) {
        if (task->Running() && requested_) task->Cancel();
        requested_ = false;
        return;
    }
    if (request.sequence == answer_.sequence) return;
    if (request.operation == Operation::CANCEL) {
        // The controller stops asking once it has seen a result. A cancel after that belongs
        // to a start that never arrived, and the old result is not its answer.
        if (!requested_ && !task->Running()) Reset();
        requested_ = true;
        answer_.sequence = request.sequence;
        answer_.request_accepted = true;
        task->Cancel();
        return;
    }
    if (task->Running()) return;  // the previous task has to end first
    requested_ = true;
    answer_ = {request.sequence, true, Answer::BLEND_IN, 0.f, request.action};
    detail_.clear();
    if (request.action != action_) {
        answer_.request_accepted = false;
        answer_.phase = Answer::REJECTED;
        detail_ = "the driver has no such task";
        return;
    }
    task->Start(time);
}

void GraspRequests::Report(const MujocoVisualGrasp &task) {
    using Answer = robot_base::InteractionStatus::Phase;
    if (answer_.phase == Answer::IDLE || answer_.phase == Answer::FINISHED ||
        answer_.phase == Answer::REJECTED)
        return;
    const auto &s = task.GetStatus();
    detail_ = s.reason;
    answer_.progress = std::clamp(s.completed / static_cast<float>(SortingTask::kCount), 0.f, 1.f);
    if (!task.Running())
        answer_.phase = s.phase == Phase::DONE ? Answer::FINISHED : Answer::REJECTED;
    else if (s.phase == Phase::ABORT)
        answer_.phase = Answer::HOLDING;
    else if (s.cancelled || s.phase == Phase::HAND_BACK)
        answer_.phase = Answer::BLEND_OUT;
    else
        answer_.phase = Answer::PLAYING;
}

}  // namespace visual_grasp
