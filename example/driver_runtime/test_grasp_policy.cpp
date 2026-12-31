/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_grasp_policy.cpp
 * @brief 抓放任务的配置检查、相机龄期与放行判据测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "grasp_policy.h"
#include "mujoco_grasp_kinematics.h"
#include <cmath>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace visual_grasp;  // NOLINT(build/namespaces)
namespace {
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

bool Accepts(const Config &config) {
    try {
        ValidateConfig(config);
        return true;
    } catch (const std::invalid_argument &) {
        return false;
    }
}
void TestConfig() {
    assert(Accepts(Config{}));
    const struct {
        double Config::*field;
        std::initializer_list<double> good, bad;
    } cases[] = {
        {&Config::min_depth_m, {.2}, {0., 6.}},
        {&Config::table_top_z, {.7}, {}},
        {&Config::object_height_m, {.04}, {0.}},
        {&Config::payload_mass_kg, {0., .08, 1.5}, {-.01, 1.51}},
        {&Config::approach_height_m, {.25}, {0.}},
        {&Config::grasp_height_m, {.0391}, {.0389}},
        {&Config::lift_height_m, {.2}, {0.}},
        {&Config::lift_success_height_m, {.1}, {0.}},
        {&Config::minimum_clearance_m, {.03}, {0.}},
        {&Config::grasp_clearance_m, {.005}, {0.}},
        {&Config::close_target, {-.06}, {-.061, .001}},
        {&Config::open_target, {-.01}, {-.061, .001}},
        {&Config::target_age_limit_s, {.1}, {0.}},
        {&Config::head_target_age_limit_s, {.5}, {0.}},
        {&Config::align_target_age_limit_s, {.3}, {0.}},
        {&Config::image_center_tolerance_px, {4.}, {0.}},
        {&Config::head_align_gain, {1.}, {0.}},
        // The servo refuses a faster request.
        {&Config::joint_speed_rad_s, {.2, .35}, {0., .351}},
        {&Config::clear_table_speed_rad_s, {.08}, {.079, .201}},
        {&Config::cruise_accel_rad_s2, {0., .6}, {-.1, .61}},
        {&Config::approach_step_m, {.025, .08}, {.024, .081}},
        {&Config::lower_step_m, {.02, .05}, {.019, .051}},
        {&Config::readiness_tolerance_m, {0., .002}, {-.001, .0021}},
        {&Config::release_tcp_speed_limit_m_s, {.02}, {0.}},
        {&Config::release_motion_wait_s, {0., 20.}, {-1., 20.1}},
        {&Config::control_period_s, {.02}, {0., .021}},
        {&Config::phase_timeout_s, {10.}, {0.}},
        {&Config::planner_timeout_s, {.5}, {0.}},
        {&Config::route_planner_timeout_s, {2.}, {0.}},
    };
    for (const auto &item : cases) {
        const auto with = [&](double value) {
            Config config;
            config.*item.field = value;
            return config;
        };
        for (double value : item.good)
            assert(Accepts(with(value)));
        for (double value : item.bad)
            assert(!Accepts(with(value)));
        for (double value : {kNan, kInf, -kInf})
            assert(!Accepts(with(value)));
    }
    Config config;
    config.placement_surface_z = config.table_top_z - .001;
    assert(!Accepts(config));
    config.placement_surface_z = kInf;
    assert(!Accepts(config));
    config.placement_surface_z = .904;
    assert(Accepts(config));
}

void TestCameraSupervision() {
    const Config config;
    assert(CameraAgeLimit(Phase::OBSERVE, config) == 1.);
    assert(CameraAgeLimit(Phase::HEAD_ALIGN, config) == 1.);
    for (Phase phase : {Phase::WRIST_ALIGN, Phase::APPROACH, Phase::CLOSE_PREPARE})
        assert(CameraAgeLimit(phase, config) == .45);
    for (Phase phase :
        {Phase::LIFT_VERIFY, Phase::PLACE_TRANSIT, Phase::PLACE_LOWER, Phase::PLACE_VERIFY})
        assert(CameraAgeLimit(phase, config) == .2);
    // These phases follow a checked trajectory to a locked target, so a late
    // image must not interrupt them.
    for (Phase phase : {Phase::SETTLE, Phase::SIDE_EXTEND, Phase::CLEAR_TABLE, Phase::PREGRASP,
            Phase::RETREAT, Phase::DONE, Phase::ABORT})
        assert(!RequiresFreshCamera(phase));
    for (Phase phase : {Phase::OBSERVE, Phase::HEAD_ALIGN, Phase::WRIST_ALIGN, Phase::APPROACH,
            Phase::LIFT_VERIFY, Phase::PLACE_TRANSIT, Phase::PLACE_LOWER, Phase::PLACE_VERIFY})
        assert(RequiresFreshCamera(phase));
    assert(std::abs(ObservationAge(2., 1.92) - .08) < 1e-12);
    assert(ObservationAge(2., 2.1) == 0.);
    for (double capture : {-1., kNan, kInf})
        assert(std::isinf(ObservationAge(2., capture)));
    assert(std::isinf(ObservationAge(kNan, 1.)));
}

void TestFreshObservation() {
    const Config config;
    Status status;
    assert(!HasFreshOpeningObservation(status, config) && !HasFreshLiftObservation(status, config));
    // A recent image without a detection is not an observation.
    status.target_age_s = .05;
    assert(!HasFreshOpeningObservation(status, config) && !HasFreshLiftObservation(status, config));
    status.target_valid = true;
    assert(HasFreshOpeningObservation(status, config) && HasFreshLiftObservation(status, config));
    // A partly hidden object may supervise the lift but cannot start a pickup.
    status.target_partial = true;
    assert(!HasFreshOpeningObservation(status, config) && HasFreshLiftObservation(status, config));
    status.target_partial = false;
    status.target_age_s = .21;
    assert(HasFreshOpeningObservation(status, config) && !HasFreshLiftObservation(status, config));
    for (double age : {1.01, -.1, kNan, kInf}) {
        status.target_age_s = age;
        assert(!HasFreshOpeningObservation(status, config));
        assert(!HasFreshLiftObservation(status, config));
    }
}

using Edit = std::function<void(Status *)>;
void TestClosing() {
    const Config config;
    Status ready;
    ready.target_locked = ready.target_valid = ready.path_reached = true;
    ready.target_age_s = .05;
    ready.target_error_px = 2.;
    ready.tcp_z = .943;
    ready.gripper_lowest_z = .910;
    ready.alignment_frames = 3;
    assert(!*CloseBlockReason(ready, config));
    const struct {
        const char *reason;
        Edit edit;
    } cases[] = {
        {"BLOCK_TARGET_NOT_LOCKED", [](Status *s) { s->target_locked = false; }},
        {"BLOCK_TARGET_INVALID", [](Status *s) { s->target_valid = false; }},
        {"BLOCK_TARGET_AGE", [](Status *s) { s->target_age_s = .46; }},
        {"BLOCK_TARGET_AGE", [](Status *s) { s->target_age_s = kNan; }},
        {"BLOCK_TARGET_ALIGNMENT", [](Status *s) { s->target_error_px = 9.; }},
        // Invalid errors must never count as perfect alignment.
        {"BLOCK_TARGET_ALIGNMENT", [](Status *s) { s->target_error_px = -1.; }},
        {"BLOCK_TARGET_ALIGNMENT", [](Status *s) { s->target_error_px = kNan; }},
        {"BLOCK_TABLE_CLEARANCE", [](Status *s) { s->gripper_lowest_z = .903; }},
        {"BLOCK_GRASP_HEIGHT", [](Status *s) { s->tcp_z = .952; }},
        {"BLOCK_CONTACT_ALREADY_PRESENT", [](Status *s) { s->contact = true; }},
        {"BLOCK_PATH_NOT_REACHED", [](Status *s) { s->path_reached = false; }},
        {"BLOCK_ALIGNMENT_FRAMES", [](Status *s) { s->alignment_frames = 2; }},
    };
    for (const auto &item : cases) {
        auto status = ready;
        item.edit(&status);
        assert(std::string(CloseBlockReason(status, config)) == item.reason);
    }
}
void TestRelease() {
    const Config config;
    Status ready;
    ready.place_locked = ready.bilateral_contact = ready.path_reached = ready.target_valid = true;
    ready.target_age_s = .05;
    ready.place_error_m = .004;
    ready.tcp_z = .947;
    ready.gripper_lowest_z = .912;
    ready.release_tcp_speed_m_s = .01;
    assert(!*ReleaseBlockReason(ready, config, .947));
    const struct {
        const char *reason;
        Edit edit;
    } cases[] = {
        {"BLOCK_PLACE_NOT_LOCKED", [](Status *s) { s->place_locked = false; }},
        {"BLOCK_HELD_CONTACT_LOST", [](Status *s) { s->bilateral_contact = false; }},
        {"BLOCK_PLACE_CAMERA_STALE", [](Status *s) { s->target_valid = false; }},
        {"BLOCK_PLACE_CAMERA_STALE", [](Status *s) { s->target_age_s = .21; }},
        {"BLOCK_PLACE_ALIGNMENT", [](Status *s) { s->place_error_m = .03; }},
        {"BLOCK_RELEASE_HEIGHT", [](Status *s) { s->tcp_z = 1.06; }},
        {"BLOCK_TABLE_CLEARANCE", [](Status *s) { s->gripper_lowest_z = .902; }},
        {"BLOCK_PATH_NOT_REACHED", [](Status *s) { s->path_reached = false; }},
    };
    for (const auto &item : cases) {
        for (bool waived : {false, true}) {
            auto status = ready;
            status.release_motion_waived = waived;
            item.edit(&status);
            assert(std::string(ReleaseBlockReason(status, config, .947)) == item.reason);
        }
    }
    assert(std::string(ReleaseBlockReason(ready, config, kNan)) == "BLOCK_RELEASE_HEIGHT");
    // An unknown speed blocks too. Only a used-up wait lifts this condition.
    for (double speed : {.015, .04, kInf, kNan}) {
        auto status = ready;
        status.release_tcp_speed_m_s = speed;
        assert(std::string(ReleaseBlockReason(status, config, .947)) == "BLOCK_RELEASE_MOTION");
        status.release_motion_waived = true;
        assert(!*ReleaseBlockReason(status, config, .947));
    }
}

void TestPlacement() {
    Config config;
    assert(PlacementSurfaceZ(config) == .9);
    assert(std::abs(PlacementObjectCenterZ(config) - .937) < 1e-12);
    config.placement_surface_z = .904;
    assert(std::abs(PlacementObjectCenterZ(config) - .941) < 1e-12);
    const auto ahead = PlacementRetreatGoal({.5, .3, 1.1}, 0.);
    assert(std::abs(ahead[0] - .34) < 1e-12 && ahead[1] == .3 && ahead[2] == 1.1);
    const auto left = PlacementRetreatGoal({.5, .3, 1.1}, std::acos(-1.) / 2.);
    assert(std::abs(left[0] - .5) < 1e-12 && std::abs(left[1] - .14) < 1e-12);
    assert(std::isnan(PlacementRetreatGoal({.5, .3, 1.1}, kNan)[0]));

    Status placed;
    placed.place_locked = placed.target_valid = true;
    placed.place_world = {.52, .34, .904};
    placed.observed_object = {.523, .337, .93};
    placed.target_age_s = .05;
    placed.clearance_m = .05;
    assert(PlacementVerified(placed, config));
    const Edit rejected[] = {
        [](Status *s) { s->observed_object[0] = .56; },
        [](Status *s) { s->observed_object[2] = 1.06; },
        [](Status *s) { s->observed_object[2] = .91; },
        [](Status *s) { s->gripper_close = true; },
        [](Status *s) { s->contact = true; },
        [](Status *s) { s->target_partial = true; },
        [](Status *s) { s->target_valid = false; },
        [](Status *s) { s->target_age_s = .21; },
        [](Status *s) { s->place_locked = false; },
        [](Status *s) { s->clearance_m = .039; },
        [](Status *s) { s->clearance_m = kNan; },
    };
    for (const auto &edit : rejected) {
        auto status = placed;
        edit(&status);
        assert(!PlacementVerified(status, config));
    }
}

void TestDescentSegments() {
    for (double last : {.02, .025}) {
        for (double z = .95; z < 1.12; z += .0007)
            assert(NextDescentHeight(z, .943, last, last) == std::max(.943, z - last));
        for (double step : {.03, .04, .05, .08}) {
            for (double height = .0005; height < .2; height += .0007) {
                const double floor = .943;
                double z = floor + height, first = 0.;
                int segments = 0;
                while (z > floor + 1e-6) {
                    const double next = NextDescentHeight(z, floor, step, last);
                    assert(next < z && next >= floor);
                    if (!segments) first = z - next;
                    if (next > floor + 1e-6) {
                        assert(z - next <= 1.1 * step + 1e-12);
                        assert(std::abs(z - next - first) < 1e-9);
                        assert(next - floor >= last - 1e-9);
                    } else {
                        assert(z - next <= 1.2 * last + 1e-9);
                    }
                    z = next;
                    assert(++segments <= 9);
                }
            }
        }
    }
    const auto count = [](double height, double step, double last) {
        int segments = 0;
        for (double z = height; z > 1e-6; ++segments)
            z = NextDescentHeight(z, 0., step, last);
        return segments;
    };
    // The usual descents: 158 mm to the object and 101 mm to the tray.
    assert(count(.158, .025, .025) == 7 && count(.158, .05, .025) == 4);
    assert(count(.101, .02, .02) == 6 && count(.101, .04, .02) == 3);
    assert(NextDescentHeight(.94, .943, .05, .025) == .943);
}

void TestMotionScope() {
    const Config config;
    for (Phase phase : {Phase::IDLE, Phase::SETTLE, Phase::OBSERVE, Phase::HEAD_ALIGN,
            Phase::CLOSE_PREPARE, Phase::CLOSE, Phase::RELEASE, Phase::PLACE_VERIFY,
            Phase::HAND_BACK, Phase::DONE, Phase::ABORT})
        assert(!UsesPoseServo(phase, true) && !UsesSmoothPathClock(phase, true));
    assert(!UsesPoseServo(Phase::PREGRASP, false) && UsesPoseServo(Phase::PREGRASP, true));
    assert(UsesPoseServo(Phase::APPROACH, false) && !UsesSmoothPathClock(Phase::APPROACH, false));
    assert(NominalPathSpeed(Phase::CLEAR_TABLE, false, config) == .2);
    assert(NominalPathSpeed(Phase::PARK_ARM, false, config) == .3);
    assert(NominalPathSpeed(Phase::RETREAT, false, config) == .25);
    // An empty hand leaves an object at the speed of a retreat.
    assert(NominalPathSpeed(Phase::WITHDRAW, false, config) == .25);
    assert(UsesPoseServo(Phase::WITHDRAW, false) && IsNearObject(Phase::WITHDRAW));
    assert(NominalPathSpeed(Phase::PREGRASP, false, config) == .35);
    assert(NominalPathSpeed(Phase::PREGRASP, true, config) == .25);
    // The configured limit is never exceeded.
    auto slow = config;
    slow.joint_speed_rad_s = .1;
    for (int phase = 0; phase <= static_cast<int>(Phase::ABORT); ++phase)
        for (bool correction : {false, true})
            assert(NominalPathSpeed(static_cast<Phase>(phase), correction, slow) <= .1);
    assert(PlanningExecutionBudget(Phase::CLEAR_TABLE, config, 5.) == 20.);
    assert(PlanningExecutionBudget(Phase::PARK_ARM, config, 5.) == 52.5);
    assert(PlanningExecutionBudget(Phase::PARK_ARM, config, 100.) == 0.);
    assert(PlanningExecutionBudget(Phase::PARK_ARM, config, kNan) == 0.);
    assert(PlanningJointMargin(Phase::RETREAT, false) == .08);
    assert(PlanningJointMargin(Phase::RETREAT, true) == 0.);
    assert(std::abs(PlanningTravelClearance(config) - .06) < 1e-12);
}

void TestPayloadTorque() {
    PayloadTorqueLimiter limiter;
    ArmJoints target{2., -2., .4, 0., 0., 0., 0.};
    auto previous = limiter.Value();
    for (int k = 0; k < 200; ++k) {
        const auto next = limiter.Step(k < 100 ? target : ArmJoints{}, .01);
        for (int i = 0; i < 7; ++i) {
            assert(std::abs(next[i]) <= 1.);
            assert(std::abs(next[i] - previous[i]) <= .020000001);
        }
        if (k == 99) assert(next[0] == 1. && next[1] == -1.);
        previous = next;
    }
    assert(limiter.Value() == ArmJoints{});
    assert(limiter.Step(target, .1) == ArmJoints{});
    target[0] = kNan;
    assert(limiter.Step(target, .01) == ArmJoints{});
    target[0] = .4;
    const auto held = limiter.Step(target, .01);
    for (double dt : {0., -.01, kNan})
        assert(limiter.Step(target, dt) == held);
}
}  // namespace

int main() {
    TestConfig();
    TestCameraSupervision();
    TestFreshObservation();
    TestClosing();
    TestRelease();
    TestPlacement();
    TestDescentSegments();
    TestMotionScope();
    TestPayloadTorque();
    std::cout << "grasp policy: PASS\n";
}
