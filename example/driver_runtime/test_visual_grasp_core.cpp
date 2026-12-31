/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_visual_grasp_core.cpp
 * @brief 视觉夹取投影、对准、接触和负载判据测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "visual_grasp_core.h"
#include "gripper_position_command.h"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

namespace {

void TestStationaryTargetRequiresDistinctStableFramesAndFreezes() {
    using namespace visual_grasp;  // NOLINT(build/namespaces)
    StationaryTargetEstimate target;
    const std::array<double, 3> p = {.495, .18, .925};
    for (int i = 1; i <= 4; ++i) {
        target.Observe(i, true, p);
        assert(!target.Ready());
    }
    target.Observe(4, true, p);
    assert(!target.Ready());
    target.Observe(5, false, p);
    assert(!target.Ready());
    for (int i = 6; i <= 10; ++i)
        target.Observe(i, true, p);
    assert(target.Ready());
    assert(target.Center() == p);
    target.Observe(11, true, {.52, .18, .925});
    assert(!target.Ready());
    for (int i = 12; i <= 16; ++i)
        target.Observe(i, true, p);
    assert(target.Ready() && target.Freeze());
    target.Observe(17, true, {.52, .18, .925});
    target.Observe(18, false, {});
    assert(target.Ready() && target.Center() == p);
    StationaryTargetEstimate drift;
    int sequence = 0;
    for (double dx : {0., .004, .006, .008, .0094})
        drift.Observe(++sequence, true, {p[0] + dx, p[1], p[2]});
    assert(!drift.Ready());  // All five observations must fit the stable window.
}

void TestRejectsLowTableClearance() {
    visual_grasp::SafetyConfig config;
    config.table_top_z = 0.90;
    config.minimum_clearance = 0.03;
    assert(!visual_grasp::PassTableClearance(0.91, 0.90, config));
    assert(visual_grasp::PassTableClearance(0.96, 0.95, config));
}

void TestCapturePoseAndWristOffset() {
    visual_grasp::CameraCalibration camera;
    camera.fx = camera.fy = 200.;
    camera.cx = 159.5;
    camera.cy = 119.5;
    camera.position = {0., 0., 1.5};
    camera.rotation = {1., 0., 0., 0., 1., 0., 0., 0., 1.};
    const auto world = visual_grasp::OpticalToWorld(camera, {.1, -.08, .6});
    assert(std::abs(world[0] - .1) < 1e-12);
    assert(std::abs(world[1] - .08) < 1e-12);
    assert(std::abs(world[2] - .9) < 1e-12);
    const auto pixel = visual_grasp::ProjectWorld(camera, {.1, .08, .9});
    assert(pixel.valid && std::abs(pixel.u - 192.8333333333333) < 1e-10);
    assert(std::abs(pixel.v - 92.8333333333333) < 1e-10);
    // A wrist camera 4 cm off the TCP must NOT servo to image center.
    camera.position = {.04, 0., 1.2};
    const auto desired = visual_grasp::ProjectWorld(camera, {0., 0., .95});
    assert(desired.valid && std::abs(desired.u - 127.5) < 1e-12);
    assert(!visual_grasp::ProjectWorld(camera, {0., 0., 1.3}).valid);
}

void TestAlignmentRequiresDistinctConsecutiveFrames() {
    visual_grasp::WristAlignmentGate gate;
    gate.Observe(1, true, 3.1);
    assert(!gate.NeedsCorrection());
    gate.Observe(1, true, 3.1);
    assert(!gate.NeedsCorrection());
    gate.Observe(2, true, 2.9);
    assert(gate.GoodFrames() == 1 && !gate.NeedsCorrection());
    gate.Observe(3, true, 3.1);
    assert(gate.GoodFrames() == 0 && !gate.NeedsCorrection());
    gate.Observe(4, true, 3.2);
    assert(gate.NeedsCorrection());
    gate.Observe(5, false, 2.);
    assert(!gate.NeedsCorrection() && gate.GoodFrames() == 0);
    gate.Observe(5, true, 2.);
    assert(gate.GoodFrames() == 0);  // Cannot reuse a moving-frame sample.
    gate.Observe(6, true, 2.);
    gate.Observe(7, true, 2.);
    gate.Observe(8, true, 2.);
    assert(gate.GoodFrames() == 3);
    gate.Observe(8, false, 2.);
    assert(gate.GoodFrames() == 0);  // Eligibility loss is immediate.
    gate.Observe(9, true, 2.);
    gate.Reset();
    gate.Observe(10, true, 2.);
    assert(gate.GoodFrames() == 1);
    gate.Observe(11, true, -1.);
    assert(gate.GoodFrames() == 0 && !gate.NeedsCorrection());
}

void TestContactQualificationSpansAsynchronousPlanWait() {
    using visual_grasp::ContactTransferGate;
    ContactTransferGate delayed;
    // 4tL60d: qualification finished, but the old implementation transitioned
    // before its lift plan was ready. No motion is permitted during that gap.
    for (int i = 0; i < 25; ++i)
        assert(!delayed.Observe(true, true, .01, false));
    assert(delayed.Observe(true, true, .01, true));  // No second artificial dwell.
    ContactTransferGate early;
    for (int i = 0; i < 14; ++i)
        assert(!early.Observe(true, true, .01, true));
    assert(early.Observe(true, true, .01, true));
    // A result arriving on an unsafe tick cannot inherit earlier qualification.
    assert(!delayed.Observe(true, false, .01, true));
    for (int i = 0; i < 14; ++i)
        assert(!delayed.Observe(true, true, .01, true));
    assert(delayed.Observe(true, true, .01, true));
    assert(!delayed.Observe(false, true, .01, true));
    assert(!delayed.Observe(true, true, .01, true));
}

void TestLiftStartRejectsDeterioratingBoundAndNeedsHistory() {
    using visual_grasp::LiftStartGate;
    LiftStartGate falling;
    for (double bound : {-.0001, -.0002, -.0003, -.0004})
        assert(!falling.Observe(true, bound, .01));
    LiftStartGate settled;
    for (int i = 0; i < 3; ++i)
        assert(!settled.Observe(true, -.0004, .01));
    assert(settled.Observe(true, -.0004, .01));
    assert(!settled.Observe(true, -.0006, .01));  // Too far below measured.
    assert(!settled.Observe(true, -.0004, .01));
    assert(!settled.Observe(true, -.0003, .01));
    assert(settled.Observe(true, -.0002, .01));
    assert(!settled.Observe(false, -.0001, .01));  // Contact/bridge loss resets history.
    for (int i = 0; i < 3; ++i)
        assert(!settled.Observe(true, 0., .01));
    assert(settled.Observe(true, 0., .01));
    for (double dt : {0., -.01, .051, std::numeric_limits<double>::quiet_NaN()}) {
        assert(!settled.Observe(true, 0., dt));
        assert(!settled.Observe(true, 0., .01));
    }
    assert(!settled.Observe(true, std::numeric_limits<double>::infinity(), .01));
    LiftStartGate variable;
    assert(!variable.Observe(true, 0., .011));
    assert(!variable.Observe(true, 0., .011));
    assert(!variable.Observe(true, 0., .01));
    assert(variable.Observe(true, 0., .01));
}

void TestLiftStartBoundedSettlingDoesNotRequireMonotonicError() {
    visual_grasp::LiftStartGate gate;
    assert(!gate.Observe(true, .0004, .01, .001));
    assert(!gate.Observe(true, .0003, .01, .001));
    assert(!gate.Observe(true, .0002, .01, .001));
    assert(gate.Observe(true, .0001, .01, .001));
    assert(!gate.Observe(true, -.0006, .01, .001));  // Absolute lift floor unchanged.
    visual_grasp::LiftStartGate accumulated;
    assert(!accumulated.Observe(true, .003, .01, .001));
    assert(!accumulated.Observe(true, .0026, .01, .001));
    assert(!accumulated.Observe(true, .0022, .01, .001));
    assert(!accumulated.Observe(true, .0018, .01, .001));  // Cumulative drop, not per tick.
    assert(!gate.Observe(false, .0001, .01, .001));
    assert(!gate.Observe(true, .0001, .01, .001));
    for (double tolerance : {-.001, .0021, std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity()}) {
        assert(!gate.Observe(true, .0001, .01, tolerance));
        assert(!gate.Observe(true, .0001, .01, .001));  // Invalid input clears history.
    }
}

void TestRigidPointBoundIncludesOrientationNotObjectTruth() {
    using visual_grasp::RigidPointVerticalBound;
    const std::array<double, 9> identity = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const std::array<double, 9> flip = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    assert(std::abs(RigidPointVerticalBound(.002, identity, identity, .1) - .002) < 1e-15);
    assert(std::abs(RigidPointVerticalBound(.002, identity, flip, .1) - (-.198)) < 1e-15);
    assert(std::isnan(RigidPointVerticalBound(0., identity, identity, -.1)));
    auto invalid = identity;
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    assert(std::isnan(RigidPointVerticalBound(0., invalid, identity, .1)));
    assert(std::isnan(RigidPointVerticalBound(0., identity, invalid, .1)));
    assert(std::isnan(
        RigidPointVerticalBound(std::numeric_limits<double>::infinity(), identity, identity, .1)));
}

}  // namespace

int main() {
    TestLiftStartRejectsDeterioratingBoundAndNeedsHistory();
    TestLiftStartBoundedSettlingDoesNotRequireMonotonicError();
    TestRigidPointBoundIncludesOrientationNotObjectTruth();
    TestContactQualificationSpansAsynchronousPlanWait();
    TestStationaryTargetRequiresDistinctStableFramesAndFreezes();
    visual_grasp::GripperPositionCommand fingers;
    assert(fingers.Advance(-.06, .01));
    assert(std::abs(fingers.Value() + .0008571428571428571) < 1e-12);
    double previous = fingers.Value();
    for (int i = 1; i < 70; ++i) {
        assert(fingers.Advance(-.06, .01));
        assert(std::abs(fingers.Value() - previous) <= .000857142858);
        previous = fingers.Value();
    }
    assert(std::abs(fingers.Value() + .06) < 1e-12);
    assert(fingers.Advance(0., .01));  // Reversal cannot jump open.
    assert(std::abs(fingers.Value() + .05914285714285714) < 1e-12);
    previous = fingers.Value();
    assert(!fingers.Advance(-.061, .01) && fingers.Value() == previous);
    assert(!fingers.Advance(0., .051) && fingers.Value() == previous);
    assert(!fingers.Advance(std::numeric_limits<double>::quiet_NaN(), .01));
    // Entering LIFT / waiting for an asynchronous plan does not remove table
    // support. Load must not alter the hold equilibrium before actual motion.
    visual_grasp::PayloadLoadGate load;
    assert(!load.Observe(true, true, false, .02));
    assert(!load.Observe(true, true, true, .007));
    assert(!load.Observe(true, false, true, .02));
    assert(!load.Observe(true, true, true, std::numeric_limits<double>::quiet_NaN()));
    assert(load.Observe(true, true, true, .009));
    // Once acquired, pauses/contact dropout/descending do not toggle torque.
    assert(load.Observe(true, false, false, 0.));
    assert(!load.Observe(false, true, true, .02));
    assert(!load.Observe(true, true, false, .02));
    // A persistent contact alone is not a safe transition to a rigid-held
    // planner. Unsafe measured-to-command bridges must reset qualification.
    visual_grasp::ContactTransferGate transfer;
    for (int i = 0; i < 100; ++i)
        assert(!transfer.Observe(true, false, .01));
    for (int i = 0; i < 14; ++i)
        assert(!transfer.Observe(true, true, .01));
    assert(transfer.Observe(true, true, .01));
    assert(!transfer.Observe(false, true, .01));
    for (int i = 0; i < 14; ++i)
        assert(!transfer.Observe(true, true, .01));
    assert(!transfer.Observe(true, false, .01));
    assert(!transfer.Observe(true, true, .01));
    TestRejectsLowTableClearance();
    TestCapturePoseAndWristOffset();
    TestAlignmentRequiresDistinctConsecutiveFrames();
    std::cout << "visual grasp core: PASS\n";
    return 0;
}
