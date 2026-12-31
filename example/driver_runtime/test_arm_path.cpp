/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_arm_path.cpp
 * @brief 关节路径搜索与路径跟随测试，不需要机器人模型
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "ompl_grasp_worker.h"
#include <ompl/util/RandomNumbers.h>
#include <cmath>
#include <iostream>
#include <limits>

using namespace visual_grasp;  // NOLINT(build/namespaces)
namespace {
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kStep = .0035;  // .35 rad/s at 100 Hz
constexpr double kCruise = .4;

void TestSearch() {
    ompl::RNG::setSeed(41);
    JointBounds bounds{};
    for (auto &bound : bounds)
        bound = {-1., 1.};
    ArmJoints start{}, goal{};
    start[0] = -.8;
    goal[0] = .8;
    // A wall blocks the direct segment, so the path has to go around its end.
    const auto valid = [](const ArmJoints &q, double *gap) {
        if (gap) *gap = .2;
        return !(std::abs(q[0]) < .06 && q[1] < .55);
    };
    const auto path = PlanOmplJointPath(bounds, start, goal, valid, 2.);
    assert(path.valid && path.waypoints.front() == start && path.waypoints.back() == goal);
    for (std::size_t i = 1; i < path.waypoints.size(); ++i) {
        for (int s = 0; s <= 100; ++s) {
            ArmJoints q{};
            for (int j = 0; j < 7; ++j)
                q[j] = path.waypoints[i - 1][j] +
                    (path.waypoints[i][j] - path.waypoints[i - 1][j]) * s / 100.;
            assert(valid(q, nullptr));
        }
    }
    // Every retained waypoint is a stop, so the path must stay short enough to
    // finish inside one 20 s phase.
    ArmPathFollower follower(kCruise);
    assert(follower.Load(path.waypoints));
    auto command = start;
    bool finished = false;
    for (int tick = 0; tick < 2000 && !finished; ++tick) {
        const auto step = follower.Step(command, command, kStep);
        assert(step.valid);
        command = step.next;
        finished = step.reached;
    }
    assert(finished && command == goal);
    // An unbroken wall must fail, not return an approximate path.
    const auto blocked = PlanOmplJointPath(
        bounds, start, goal, [](const ArmJoints &q, double *) { return std::abs(q[0]) > .05; },
        .05);
    assert(!blocked.valid && blocked.waypoints.empty());
    const auto cancelled = PlanOmplJointPath(bounds, start, goal, valid, 1., [] { return true; });
    assert(!cancelled.valid && cancelled.failure == "CANCELLED");
    for (double outside : {2., kNan}) {
        goal[0] = outside;
        assert(!PlanOmplJointPath(bounds, start, goal, valid, .05).valid);
    }
    // Interpolation must not round an endpoint on the limit past the limit.
    bounds[0] = {-3., 1.5688};
    start[0] = -2.8986799999999997;
    goal[0] = bounds[0][1];
    const auto limit = PlanOmplJointPath(
        bounds, start, goal,
        [&](const ArmJoints &q, double *) { return q[0] >= bounds[0][0] && q[0] <= bounds[0][1]; },
        .2);
    assert(limit.valid && limit.waypoints.back() == goal);
}

void TestCornersAndTrackingError(double cruise) {
    ArmJoints a{}, b{}, c{};
    b[1] = .6;
    c[0] = .8;
    c[1] = .6;
    ArmPathFollower follower(cruise);
    assert(follower.Load({a, b, c}));
    auto command = a;
    bool reached_b = false, done = false;
    for (int tick = 0; tick < 2000 && !done; ++tick) {
        const auto step = follower.Step(command, command, .01);
        assert(step.valid);
        for (int j = 0; j < 7; ++j)
            assert(std::abs(step.next[j] - command[j]) <= .010000001);
        reached_b = reached_b || command[1] >= .59999;
        if (step.next[0] > 0.) assert(reached_b);
        command = step.next;
        done = step.reached;
    }
    assert(done && command == c);
    auto measured = command;
    measured[0] -= .3;
    assert(!follower.Step(command, measured, .01).valid);
    assert(!follower.Load({}));
}

void TestLimits(double cruise) {
    ArmJoints a{}, b{}, c{};
    b[0] = .7;
    b[1] = .2;
    c[0] = .7;
    c[1] = -.1;
    ArmPathFollower follower(cruise);
    assert(follower.Load({a, b, c}));
    ArmJoints q = a, velocity{}, acceleration{};
    bool done = false;
    for (int tick = 0; tick < 3000 && !done; ++tick) {
        const auto step = follower.Step(q, q, kStep);
        assert(step.valid);
        for (int j = 0; j < 7; ++j) {
            const double v = (step.next[j] - q[j]) / .01;
            const double a_now = (v - velocity[j]) / .01;
            assert(std::abs(v) <= .350001);
            assert(std::abs(a_now) <= .800001);
            assert(std::abs(a_now - acceleration[j]) / .01 <= 5.001);
            velocity[j] = v;
            acceleration[j] = a_now;
        }
        q = step.next;
        done = step.reached;
    }
    assert(done && q == c);
}

void TestCruiseIsNeverSlower() {
    const auto duration = [](double cruise, double distance) {
        ArmJoints from{}, to{};
        to[0] = distance;
        ArmPathFollower follower(cruise);
        assert(follower.Load({from, to}));
        auto q = from;
        for (int tick = 1; tick < 5000; ++tick) {
            const auto step = follower.Step(q, q, kStep);
            assert(step.valid);
            q = step.next;
            if (step.reached) return tick * .01;
        }
        assert(false);
        return 0.;
    };
    for (double distance : {.05, .3, .7, 1.4}) {
        const double cruise = duration(kCruise, distance);
        assert(cruise <= duration(0., distance) + .011);
        assert(cruise <= ArmPathFollower::NominalDuration({{}, {distance}}, .35, .01) + 1e-9);
    }
    assert(duration(kCruise, 1.4) < .8 * duration(0., 1.4));
    assert(std::isinf(ArmPathFollower::NominalDuration({{}, {kNan}}, .35, .01)));
}

void TestProgressScale() {
    ArmJoints a{}, b{};
    b[0] = .2;
    ArmPathFollower follower(kCruise);
    assert(follower.Load({a, b}));
    auto command = a;
    for (int k = 0; k < 50; ++k) {
        auto measured = command;
        measured[1] = k % 2 ? .001 : 0.;
        const auto step = follower.Step(command, measured, kStep, .01, .02, nullptr, 0.);
        assert(step.valid && step.next == command && !step.reached);
        if (k > 0) assert(std::abs(step.measured_speed_rad_s - .1) < 1e-10);
    }
    bool reached = false;
    for (int k = 0; k < 1000 && !reached; ++k) {
        const auto step = follower.Step(command, command, kStep, .01, 0., nullptr, .5);
        assert(step.valid && step.next[0] >= command[0] && step.next[0] - command[0] <= kStep);
        command = step.next;
        reached = step.reached;
    }
    assert(reached && command == b);
    for (double scale : {-.1, 1.1, kNan})
        assert(!follower.Step(command, command, kStep, .01, 0., nullptr, scale).valid);
}

void TestReferenceOffset() {
    ArmJoints a{}, b{}, offset{};
    b[0] = .12;
    offset[1] = .04;
    ArmPathFollower follower(kCruise);
    assert(follower.Load({a, b}));
    auto command = a;
    bool done = false;
    for (int tick = 0; tick < 500 && !done; ++tick) {
        auto measured = command;
        measured[1] += offset[1];
        const auto step = follower.Step(command, measured, kStep, .01, 0., &offset);
        assert(step.valid);
        command = step.next;
        done = step.reached;
    }
    assert(done && command == b);
    // The offset must not hide joint speed or a tracking error.
    assert(follower.Load({a, b}));
    command = a;
    for (int tick = 0; tick < 500; ++tick) {
        offset[1] = .04 + (tick % 2 ? .001 : -.001);
        auto measured = command;
        measured[1] += offset[1];
        const auto step = follower.Step(command, measured, kStep, .01, 0., &offset);
        assert(step.valid && !step.reached);
        if (tick) assert(step.measured_speed_rad_s >= .19);
        command = step.next;
    }
    auto measured = command;
    measured[1] += offset[1] + .19;
    assert(!follower.Step(command, measured, kStep, .01, 0., &offset).valid);
    offset[1] = kNan;
    assert(!follower.Step(command, command, kStep, .01, 0., &offset).valid);
}

void TestArrivalNeedsSettledJoints() {
    ArmJoints goal{};
    goal[0] = .7;
    ArmPathFollower follower(kCruise);
    assert(follower.Load({goal, goal}));
    assert(!follower.Step(goal, goal, kStep).reached);
    for (int k = 0; k < 20; ++k) {
        auto measured = goal;
        measured[0] += k % 2 ? -.003 : .003;  // close to the goal but still moving
        assert(!follower.Step(goal, measured, kStep).reached);
    }
    for (int k = 0; k < 10; ++k)
        assert(!follower.Step(goal, goal, kStep).reached);
    bool reached = false;
    for (int k = 0; k < 8; ++k)
        reached = follower.Step(goal, goal, kStep).reached;
    assert(reached);
    auto displaced = goal;
    displaced[0] += .03;
    assert(!follower.Step(goal, displaced, kStep).reached);
    assert(!follower.Step(goal, goal, kStep).reached);
    // A new path starts with no settled time.
    assert(follower.Load({goal, goal}));
    assert(!follower.Step(goal, goal, kStep).reached);
}

void TestEndpointErrorRequestsReplan() {
    const ArmJoints goal{};
    ArmPathFollower follower(kCruise);
    assert(follower.Load({goal, goal}));
    const auto step = [&](double error) { return follower.Step(goal, goal, kStep, .01, error); };
    // Noise across the 8 mm limit neither replans nor counts as arrival.
    for (int k = 0; k < 100; ++k) {
        const auto noisy = step(k % 2 ? .0079 : .0081);
        assert(noisy.valid && !noisy.replan && !noisy.reached);
    }
    for (int k = 0; k < 19; ++k)
        assert(!step(.009).replan);
    assert(step(.009).replan);
    assert(!step(.007).replan);
    for (int k = 0; k < 15; ++k)
        assert(!step(.009).replan);
    // An invalid sample and a new path both clear the accumulated time.
    assert(!step(kNan).valid);
    assert(!step(.009).replan);
    assert(follower.Load({goal, goal}));
    assert(!step(.009).replan);
}

void TestPauseRestartsAtRest() {
    ArmJoints from{}, to{};
    to[0] = .7;
    ArmPathFollower follower(kCruise);
    assert(follower.Load({from, to}));
    auto q = from;
    for (int k = 0; k < 100; ++k)
        q = follower.Step(q, q, kStep).next;
    follower.Pause();
    const auto next = follower.Step(q, q, kStep);
    assert(next.valid && !next.reached && std::abs(next.next[0] - q[0]) < .00001);
    bool done = false;
    for (int k = 0; k < 1000 && !done; ++k) {
        const auto step = follower.Step(q, q, kStep);
        assert(step.valid);
        q = step.next;
        done = step.reached;
    }
    assert(done && q == to);
}
}  // namespace

int main() {
    TestSearch();
    for (double cruise : {0., kCruise}) {
        TestCornersAndTrackingError(cruise);
        TestLimits(cruise);
    }
    TestCruiseIsNeverSlower();
    TestProgressScale();
    TestReferenceOffset();
    TestArrivalNeedsSettledJoints();
    TestEndpointErrorRequestsReplan();
    TestPauseRestartsAtRest();
    std::cout << "arm path: PASS\n";
}
