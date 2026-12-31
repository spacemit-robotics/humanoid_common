/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_arm_tracking_qp.cpp
 * @brief 手臂末端跟踪 QP 的限幅、到位精度与机身摆动补偿测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "arm_tracking_qp.h"
#include "mujoco_grasp_kinematics.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <functional>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace visual_grasp;  // NOLINT(build/namespaces)
namespace {
// Late left-arm descent posture, where the arm has little room to spare.
const std::array<double, 7> kBase = {
    -0.044108, -0.001311, 0.980875, 0.999897, 0.004060, -0.013734, -0.001137};
const ArmJoints kStart = {-0.527836, 0.490121, -0.270627, 0.606242, -0.574612, 0.430142, 0.013738};
// Mirror of kStart: roll and yaw joints change sign.
const ArmJoints kStartRight = {
    -0.527836, -0.490121, 0.270627, 0.606242, 0.574612, 0.430142, -0.013738};

struct Scene {  // loading compiles every mesh, so all tests share one
    explicit Scene(const std::string &root) {
        char error[1024]{};
        model = mj_loadXML(
            (root + "/resources/xml/scene_picker.xml").c_str(), nullptr, error, sizeof(error));
        assert(model);
        data = mj_makeData(model);
    }
    ~Scene() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
    Scene(const Scene &) = delete;
    Scene &operator=(const Scene &) = delete;
    void Pose(const ArmJoints &q, double sway, int first = 14) {
        std::copy(kBase.begin(), kBase.end(), data->qpos);
        mj_normalizeQuat(model, data->qpos);
        data->qpos[0] += sway;
        const double half = sway / 1.4;
        const mjtNum pitch[4] = {std::cos(half), 0., std::sin(half), 0.};
        mjtNum turned[4];
        mju_mulQuat(turned, data->qpos + 3, pitch);
        std::copy(turned, turned + 4, data->qpos + 3);
        for (int i = 0; i < 7; ++i)
            data->qpos[model->jnt_qposadr[model->actuator_trnid[2 * (first + i)]]] = q[i];
        mj_forward(model, data);
    }
    mjModel *model = nullptr;
    mjData *data = nullptr;
};
double Period(int tick) {
    return tick % 3 ? .011 : .02;
}  // recorded irregular control ticks

// Checks what was actually issued, from successive commands only.
struct Limits {
    ArmJoints velocity{}, acceleration{};
    void Check(const ArmJoints &from, const ArmJoints &to, double dt) {
        for (int i = 0; i < 7; ++i) {
            const double v = (to[i] - from[i]) / dt, a = (v - velocity[i]) / dt;
            assert(std::abs(v) <= .35 + 1e-8);
            assert(std::abs(a) <= .8 + 1e-6);
            assert(std::abs(a - acceleration[i]) / dt <= 5. + 1e-3);
            velocity[i] = v;
            acceleration[i] = a;
        }
    }
};
// Largest settled 3D TCP error; infinity if the tracker stops.
double SwayError(Scene &scene, double amplitude, double hz, bool track) {
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    ArmPoseServo servo;
    Limits limits;
    auto command = kStart;
    const ArmJoints still{};
    scene.Pose(command, 0.);
    const auto goal = arm.ToolPose(scene.data, command);
    double time = 0., worst = 0.;
    for (int k = 0; time < 9.; ++k) {
        const double dt = Period(k);
        time += dt;
        scene.Pose(command, amplitude * std::sin(2. * mjPI * hz * time) * std::min(1., time));
        if (time > 4.) {
            const auto now = arm.ToolPose(scene.data, command);
            double squared = 0.;
            for (int i = 0; i < 3; ++i)
                squared += std::pow(now.position[i] - goal.position[i], 2);
            worst = std::max(worst, std::sqrt(squared));
        }
        if (!track) continue;
        const auto next = servo.StepQp(arm, scene.data, command, goal, dt, .35, &still, &kStart);
        if (!next.valid) {
            std::cerr << "stopped: " << next.failure << " t=" << time << '\n';
            return std::numeric_limits<double>::infinity();
        }
        limits.Check(command, next.joints, dt);
        command = next.joints;
    }
    return worst;
}
void TestSway(Scene &scene) {
    for (const auto &[amplitude, hz] :
        std::vector<std::pair<double, double>>{{.004, .67}, {.006, .67}, {.006, .9}, {.008, .9}}) {
        const double after = SwayError(scene, amplitude, hz, true);
        const double still = SwayError(scene, amplitude, hz, false);
        std::cerr << "sway " << amplitude * 1e3 << " mm " << hz << " Hz hold=" << still * 1e3
                << " tracked=" << after * 1e3 << " mm\n";
        // At .67 Hz the compensation has to beat a motionless arm. The faster
        // sway needs more acceleration than allowed, so only boundedness is required.
        if (hz < .8)
            assert(after < .95 * still);
        else
            assert(after < .012);
    }
}
// The arm pushes the standing body, which yaws back on compliant hips. A fixed
// world target must not turn that into a sustained swing. Prescribed sway
// cannot show this. Without the band-pass, .3 gives a swing similar
// in size and frequency to the one seen in the full simulation.
double ReactionSwing(Scene &scene, double hz, double reaction) {
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    ArmPoseServo servo;
    Limits limits;
    auto command = kStart, actual = kStart;
    const ArmJoints still{};
    const auto pose = [&](double yaw) {
        scene.Pose(actual, 0.);
        const mjtNum turn[4] = {std::cos(yaw / 2.), 0., 0., std::sin(yaw / 2.)};
        mjtNum turned[4];
        mju_mulQuat(turned, turn, scene.data->qpos + 3);
        std::copy(turned, turned + 4, scene.data->qpos + 3);
        mj_kinematics(scene.model, scene.data);
        mj_comPos(scene.model, scene.data);
    };
    pose(0.);
    const auto goal = arm.ToolPose(scene.data, command);
    const double lever = goal.position[0] - scene.data->qpos[0], w = 2. * mjPI * hz;
    double time = 0., yaw = 0., rate = .02, before = goal.position[1], speed = 0., late = 0.;
    for (int k = 0; time < 14.; ++k) {
        const double dt = Period(k);
        time += dt;
        for (int i = 0; i < 7; ++i)
            actual[i] += dt / (dt + .03) * (command[i] - actual[i]);
        pose(0.);
        const double y = arm.ToolPose(scene.data, actual).position[1], v = (y - before) / dt;
        rate += dt * (-2. * .08 * w * rate - w * w * yaw - reaction * (v - speed) / dt / lever);
        yaw += dt * rate;
        before = y;
        speed = v;
        pose(yaw);
        if (time > 10.)
            late = std::max(
                late, std::abs(arm.ToolPose(scene.data, actual).position[1] - goal.position[1]));
        const auto next = servo.StepQp(arm, scene.data, command, goal, dt, .35, &still, &kStart);
        assert(next.valid);
        limits.Check(command, next.joints, dt);
        command = next.joints;
    }
    return late;
}
void TestReactionSwing(Scene &scene) {
    for (double hz : {1.6, 2., 2.4})
        for (double reaction : {.15, .3}) {
            const double swing = ReactionSwing(scene, hz, reaction);
            std::cerr << "reaction " << reaction << " at " << hz
                    << " Hz: swing left=" << swing * 1e3 << " mm\n";
            assert(swing < .0005);
        }
}
// Opening and parking follow a checked joint route. Tracking only its tool pose
// lets the seventh joint wander, and the next plan then starts from, and ends
// in, another posture. In simulation that posture kept the body swinging.
void TestRouteEnd(Scene &scene) {
    const std::vector<ArmJoints> route = {{.149, .227, -.01, 1.177, .001, .016, -.005},
        {.15, 1.45, 0., .4, 0., 0., 0.}, {-.559, 1.125, -.127, .926, -.579, .36, -.845}};
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    ArmPoseServo servo;
    Limits limits;
    auto command = route[0], nominal = route[0];
    double time = 0.;
    int tick = 0;
    for (std::size_t leg = 1; leg < route.size(); ++leg) {
        double span = 0.;
        for (int i = 0; i < 7; ++i)
            span = std::max(span, std::abs(route[leg][i] - route[leg - 1][i]));
        const double duration = 1.875 * span / .3;
        for (double elapsed = 0.; elapsed < duration + 1.;) {
            const double dt = Period(tick++);
            time += dt;
            elapsed += dt;
            const double u = std::min(1., elapsed / duration),
                        s = u * u * u * (10. + u * (-15. + 6. * u));
            ArmJoints rate{};
            for (int i = 0; i < 7; ++i) {
                const double q = route[leg - 1][i] + s * (route[leg][i] - route[leg - 1][i]);
                rate[i] = (q - nominal[i]) / dt;
                nominal[i] = q;
            }
            scene.Pose(command, .004 * std::sin(2. * mjPI * .67 * time));
            const auto next = servo.StepQp(arm, scene.data, command,
                arm.ToolPose(scene.data, nominal), dt, .35, &rate, &nominal);
            assert(next.valid);
            limits.Check(command, next.joints, dt);
            command = next.joints;
        }
        double off = 0.;
        for (int i = 0; i < 7; ++i)
            off = std::max(off, std::abs(command[i] - route[leg][i]));
        std::cerr << "route leg " << leg << " ends " << off << " rad from its waypoint\n";
        assert(off < .01);
    }
}
// Same thresholds as the settled-command gate used before finger closure.
bool CommandSettled(const ArmPoseServo &servo) {
    const double period = .01;
    return std::all_of(servo.Velocity().begin(), servo.Velocity().end(),
            [=](double v) { return std::abs(v) <= 1.25 * period * period; }) &&
        std::all_of(servo.Acceleration().begin(), servo.Acceleration().end(),
            [=](double a) { return std::abs(a) <= 1.25 * period; });
}
struct OffsetResult {
    double overshoot = 0., reached = 0., settled = std::numeric_limits<double>::infinity();
};
OffsetResult Offset(Scene &scene, bool left, double offset, bool keep_posture) {
    ArmKinematics arm(scene.model, left ? "left_grasp_tcp" : "right_grasp_tcp", left ? 14 : 21);
    ArmPoseServo servo;
    Limits limits;
    OffsetResult out;
    const auto posture = left ? kStart : kStartRight;
    auto command = posture;
    const int first = left ? 14 : 21;
    scene.Pose(command, 0., first);
    auto goal = arm.ToolPose(scene.data, command);
    goal.position[2] += offset;
    double time = 0.;
    for (int k = 0; time < 5.; ++k) {
        const double dt = Period(k);
        scene.Pose(command, 0., first);
        const auto next = servo.StepQp(
            arm, scene.data, command, goal, dt, .35, nullptr, keep_posture ? &posture : nullptr);
        if (!next.valid) std::cerr << next.failure << " t=" << time << '\n';
        assert(next.valid);
        limits.Check(command, next.joints, dt);
        command = next.joints;
        time += dt;
        const double z = arm.ToolPose(scene.data, command).position[2] - goal.position[2];
        out.overshoot = std::max(out.overshoot, offset > 0. ? z : -z);
        if (std::abs(z) > .0005) out.reached = time;
        if (!CommandSettled(servo))
            out.settled = std::numeric_limits<double>::infinity();
        else if (!std::isfinite(out.settled))
            out.settled = time;
    }
    return out;
}
// A fixed offset must be reached and held without overshoot or a limit cycle.
void TestOffset(Scene &scene) {
    for (bool left : {true, false})
        for (double offset : {.005, .02, -.02}) {
            for (bool keep_posture : {false, true}) {
                // Returning to the planned posture must not cost tool accuracy.
                const auto out = Offset(scene, left, offset, keep_posture);
                std::cerr << (left ? "left " : "right ") << offset * 1e3 << " mm"
                        << (keep_posture ? " with posture" : "")
                        << " overshoot=" << out.overshoot * 1e3 << " mm reached=" << out.reached
                        << " s settled=" << out.settled << " s\n";
                assert(out.overshoot < .0005 && out.reached < 1.5);
                // Finger closure waits for a settled command. It has no planned posture.
                if (!keep_posture) assert(out.settled < 2.5);
            }
        }
}
// The target sits past a joint stop. The arm has to brake and stay inside,
// and every tick must stay solvable from any starting gap.
void TestJointRange(Scene &scene) {
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    const auto bounds = arm.JointBounds();
    for (int joint = 0; joint < 7; ++joint)
        for (int side = 0; side < 2; ++side)
            for (double gap : {.03, .01, .002}) {
                auto command = kStart;
                const double sign = side ? 1. : -1.;
                command[joint] = bounds[joint][side] - sign * gap;
                scene.Pose(command, 0.);
                // Largest overtravel request that fits the servo's local pose envelope.
                auto beyond = command;
                beyond[joint] += sign * (gap + .05);
                auto goal = arm.ToolPose(scene.data, beyond);
                while (!arm.DifferentialTarget(scene.data, command, goal).valid) {
                    beyond[joint] = command[joint] + .8 * (beyond[joint] - command[joint]);
                    goal = arm.ToolPose(scene.data, beyond);
                    assert(std::abs(beyond[joint] - command[joint]) > .005);
                }
                ArmPoseServo servo;
                Limits limits;
                for (int k = 0; k < 200; ++k) {
                    const double dt = Period(k);
                    scene.Pose(command, 0.);
                    const auto next = servo.StepQp(arm, scene.data, command, goal, dt, .35);
                    if (!next.valid)
                        std::cerr << "joint " << joint << " side " << side << " gap " << gap
                                << " tick " << k << ' ' << next.failure << '\n';
                    assert(next.valid);
                    limits.Check(command, next.joints, dt);
                    command = next.joints;
                    for (int i = 0; i < 7; ++i)
                        assert(command[i] >= bounds[i][0] && command[i] <= bounds[i][1]);
                }
            }
}
void TestRejectsWithoutStateChange(Scene &scene) {
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    ArmPoseServo servo;
    auto command = kStart;
    scene.Pose(command, 0.);
    auto goal = arm.ToolPose(scene.data, command);
    goal.position[2] += .01;
    for (int k = 0; k < 10; ++k) {
        const auto next = servo.StepQp(arm, scene.data, command, goal, .011, .35);
        assert(next.valid);
        command = next.joints;
        scene.Pose(command, 0.);
    }
    const auto velocity = servo.Velocity(), acceleration = servo.Acceleration();
    auto far = goal;
    far.position[2] += .05;
    ArmJoints fast{};
    fast[2] = .4;
    assert(!servo.StepQp(arm, scene.data, command, far, .011, .35).valid);
    assert(!servo.StepQp(arm, scene.data, command, goal, .06, .35).valid);
    assert(!servo.StepQp(arm, scene.data, command, goal, .011, .35, &fast).valid);
    assert(servo.Velocity() == velocity && servo.Acceleration() == acceleration);
}
// Random reachable goals from random states, driven until they settle. With one
// iteration the solver cannot finish, so this also covers the clamped steps.
void TestUnfinishedSolve(int max_iterations) {
    std::mt19937 random(7);
    std::uniform_real_distribution<double> unit(-1., 1.);
    int solves = 0, clamped = 0, most = 0;
    double slowest = 0., left = 0.;
    for (int trial = 0; trial < 60; ++trial) {
        TrackingQpInput in;
        in.max_iterations = max_iterations;
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 7; ++c)
                in.jacobian(r, c) = (r < 3 ? .5 : .25) * unit(random);
        in.lower.setConstant(-1.);
        in.upper.setConstant(1.);
        for (int i = 0; i < 7; ++i)
            in.position[i] = .95 * unit(random);
        in.velocity.setZero();
        in.acceleration.setZero();
        TrackingQpInput::Joints goal = in.position;
        for (int i = 0; i < 7; ++i)
            goal[i] = std::clamp(goal[i] + .15 * unit(random), -.97, .97);
        const double phase = 3. * unit(random);
        double time = 0.;
        for (int k = 0; k < 500; ++k) {
            in.dt = Period(k);
            time += in.dt;
            // Sway for the first half, then a still target.
            const double sway = k < 250 ? .02 * std::sin(6. * time + phase) : 0.;
            in.error = in.jacobian * (goal - in.position);
            in.error[k % 3] += sway;
            in.sway_power = k < 250 ? .01 : 0.;
            const auto begin = std::chrono::steady_clock::now();
            const auto out = SolveTrackingQp(in);
            slowest = std::max(slowest,
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                    .count());
            if (!out.valid)
                std::cerr << "trial " << trial << " tick " << k << ' ' << out.failure << '\n';
            assert(out.valid);
            solves += out.iterations > 0;
            clamped += *out.clamped != 0;
            most = std::max(most, out.iterations);
            for (int i = 0; i < 7; ++i) {
                assert(std::abs(out.acceleration[i]) <= in.max_acceleration + 1e-9);
                assert(std::abs(out.acceleration[i] - in.acceleration[i]) <=
                    in.max_jerk * in.dt + 1e-9);
            }
            in.acceleration = out.acceleration;
            in.velocity += in.acceleration * in.dt;
            in.position += in.velocity * in.dt;
            for (int i = 0; i < 7; ++i) {
                assert(std::abs(in.velocity[i]) <= in.max_velocity + 1e-9);
                assert(in.position[i] >= in.lower[i] && in.position[i] <= in.upper[i]);
            }
        }
        left = std::max(left, (in.jacobian * (goal - in.position)).norm());
    }
    std::cerr << "max_iterations=" << max_iterations << " solves=" << solves
            << " clamped=" << clamped << " most iterations=" << most << " slowest=" << slowest
            << " ms error left=" << left * 1e3 << " mm\n";
    // Clamping every step keeps the limits but does not converge near joint
    // stops. It only bridges single ticks; the pose envelope ends anything longer.
    if (max_iterations == 1)
        assert(clamped > 0);
    else
        assert(clamped <= solves / 100 && left < .005);
}
void ReportTiming(Scene &scene) {
    ArmKinematics arm(scene.model, "left_grasp_tcp", 14);
    std::vector<double> milliseconds;
    for (double offset : {.005, .015, .024}) {
        ArmPoseServo servo;
        auto command = kStart;
        scene.Pose(command, 0.);
        auto goal = arm.ToolPose(scene.data, command);
        goal.position[2] += offset;
        for (int k = 0; k < 150; ++k) {
            scene.Pose(command, 0.);
            const auto begin = std::chrono::steady_clock::now();
            const auto next = servo.StepQp(arm, scene.data, command, goal, Period(k), .35);
            milliseconds.push_back(
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                    .count());
            assert(next.valid);
            command = next.joints;
        }
    }
    std::sort(milliseconds.begin(), milliseconds.end());
    std::cerr << "step ms median=" << milliseconds[milliseconds.size() / 2]
            << " p99=" << milliseconds[milliseconds.size() * 99 / 100]
            << " max=" << milliseconds.back() << '\n';
}
}  // namespace
int main(int argc, char **argv) {
    assert(argc == 2);
    TestUnfinishedSolve(50);
    TestUnfinishedSolve(1);
    const std::string root = argv[1];
    if (!std::filesystem::exists(root + "/resources/xml/scene_picker.xml")) {
        std::cerr << "no robot model: SKIPPED\n";
        return 77;
    }
    Scene scene(root);
    TestRejectsWithoutStateChange(scene);
    TestOffset(scene);
    ReportTiming(scene);
    TestJointRange(scene);
    TestSway(scene);
    TestReactionSwing(scene);
    TestRouteEnd(scene);
}
