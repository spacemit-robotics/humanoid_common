/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file arm_tracking_qp.cpp
 * @brief 手臂末端跟踪的二次规划求解
 */

#include "arm_tracking_qp.h"
#include <Eigen/Cholesky>
#include <proxsuite/proxqp/dense/dense.hpp>
#include <algorithm>
#include <array>
#include <cmath>

namespace visual_grasp {
namespace {
constexpr int kJoints = 7, kKnots = 4, kVariables = kJoints * kKnots;
// Time between the free acceleration knots. The last segment ends at zero
// acceleration, so holding the final velocity continues any feasible plan.
constexpr std::array<double, kKnots> kSegments = {.04, .06, .08, .12};
// Tool velocity error counts as kVelocityTime seconds of tool position error.
constexpr double kVelocityTime = .12;
constexpr double kAccelerationWeight = 1e-6, kPostureWeight = 1e-4;
// A small joint velocity weight settles quickly on a still target, but asks
// for more acceleration than allowed under strong sway and then oscillates.
// The weight therefore grows with the measured mean square sway speed.
constexpr double kStillVelocityWeight = 5e-5, kSwayVelocityWeight = 2.;
constexpr double kTargetVelocityDecay = .35;
constexpr double kCostScale = 1e3;
using Coefficients = Eigen::Matrix<double, 1, kKnots>;
struct Affine {  // value = offset + gain * acceleration knots, for one joint
    Coefficients gain = Coefficients::Zero();
    double from_velocity = 0.;
};
// Farthest travel along +x before the joint stops, from velocity v and
// acceleration a, when jerk brakes at its limit from now on.
double StoppingTravel(double v, double a, double max_acceleration, double max_jerk) {
    const double ramp = (a + max_acceleration) / max_jerk;  // time to full braking
    // During the ramp v(t)=v+a*t-j*t^2/2. Its later root is the turning point.
    const double root = a * a + 2. * max_jerk * v;
    if (root < 0.) return 0.;
    const double turn = (a + std::sqrt(root)) / max_jerk;
    if (turn <= 0.) return 0.;
    const auto travel = [&](double t) { return t * (v + t * (a / 2. - max_jerk * t / 6.)); };
    // Issued steps integrate velocity after acceleration. While speeding up,
    // that travels up to half a tick further than the continuous motion.
    const double rise = a > 0. ? a * a / (2. * max_jerk) : 0.;
    const double tick = .025 * rise;
    if (turn <= ramp) return std::max(0., travel(turn)) + tick;
    const double left = v + ramp * (a - max_jerk * ramp / 2.);
    return std::max(0., travel(ramp) + left * left / (2. * max_acceleration)) + tick;
}
// Largest acceleration for this tick that still lets the joint stop within
// room. Travel grows with acceleration, so bisection is exact enough.
double StoppableAcceleration(
    double low, double high, double room, const TrackingQpInput &in, double v) {
    const auto fits = [&](double a) {
        const double next = v + a * in.dt;
        return next * in.dt + StoppingTravel(next, a, in.max_acceleration, in.max_jerk) <= room;
    };
    if (high <= low || fits(high)) return high;
    if (!fits(low)) return low;  // brake as hard as the jerk limit allows
    for (int i = 0; i < 30; ++i) {
        const double middle = .5 * (low + high);
        (fits(middle) ? low : high) = middle;
    }
    return low;
}
}  // namespace

TrackingQpResult SolveTrackingQp(const TrackingQpInput &in) {
    TrackingQpResult out;
    out.failure = "QP_INPUT";
    if (!in.jacobian.allFinite() || !in.error.allFinite() || !in.target_velocity.allFinite() ||
        !in.position.allFinite() || !in.velocity.allFinite() || !in.acceleration.allFinite() ||
        !in.nominal_velocity.allFinite() || !std::isfinite(in.sway_power) || in.sway_power < 0. ||
        !in.lower.allFinite() || !in.upper.allFinite() || !std::isfinite(in.dt) || in.dt <= 0. ||
        !(in.max_velocity > 0.) || !(in.max_acceleration > 0.) || !(in.max_jerk > 0.))
        return out;

    // Predicted velocity and position. The first step reproduces the servo's
    // semi-implicit integrator; later segments interpolate linearly.
    constexpr int points = kKnots + 1;
    std::array<Affine, points> velocity, position;
    std::array<double, points> time{};
    velocity[0].gain[0] = in.dt;
    velocity[0].from_velocity = 1.;
    position[0].gain[0] = in.dt * in.dt;
    position[0].from_velocity = in.dt;
    time[0] = in.dt;
    for (int k = 0; k < kKnots; ++k) {
        const double h = kSegments[k];
        velocity[k + 1] = velocity[k];
        position[k + 1] = position[k];
        time[k + 1] = time[k] + h;
        position[k + 1].gain += h * velocity[k].gain;
        position[k + 1].from_velocity += h;
        velocity[k + 1].gain[k] += h / 2.;
        position[k + 1].gain[k] += h * h / 3.;
        if (k + 1 < kKnots) {
            velocity[k + 1].gain[k + 1] += h / 2.;
            position[k + 1].gain[k + 1] += h * h / 6.;
        }
    }

    Eigen::Matrix<double, kVariables, kVariables> hessian =
        Eigen::Matrix<double, kVariables, kVariables>::Zero();
    Eigen::Matrix<double, kVariables, 1> gradient = Eigen::Matrix<double, kVariables, 1>::Zero();
    const Eigen::Matrix<double, kJoints, kJoints> gram = in.jacobian.transpose() * in.jacobian;
    const double joint_velocity_weight = kStillVelocityWeight + kSwayVelocityWeight * in.sway_power;
    const auto identity = Eigen::Matrix<double, kJoints, kJoints>::Identity();
    for (int p = 0; p < points; ++p) {
        // The target velocity fades out: base sway reverses within a second.
        const double ahead =
            kTargetVelocityDecay * (1. - std::exp(-(time[p] - in.dt) / kTargetVelocityDecay));
        const TrackingQpInput::Task wanted = in.error + in.target_velocity * ahead;
        const TrackingQpInput::Joints coast = position[p].from_velocity * in.velocity;
        const TrackingQpInput::Joints position_gradient =
            in.jacobian.transpose() * (in.jacobian * coast - wanted) +
            kPostureWeight * (coast - time[p] * in.nominal_velocity);
        const TrackingQpInput::Task wanted_velocity =
            in.target_velocity * std::exp(-(time[p] - in.dt) / kTargetVelocityDecay);
        const TrackingQpInput::Joints velocity_gradient = kVelocityTime * kVelocityTime *
                in.jacobian.transpose() * (in.jacobian * in.velocity - wanted_velocity) +
            joint_velocity_weight * (in.velocity - in.nominal_velocity);
        for (int r = 0; r < kKnots; ++r) {
            gradient.segment<kJoints>(r * kJoints) +=
                position[p].gain[r] * position_gradient + velocity[p].gain[r] * velocity_gradient;
            for (int c = 0; c < kKnots; ++c)
                hessian.block<kJoints, kJoints>(r * kJoints, c * kJoints) +=
                    position[p].gain[r] * position[p].gain[c] * (gram + kPostureWeight * identity) +
                    velocity[p].gain[r] * velocity[p].gain[c] *
                        (kVelocityTime * kVelocityTime * gram + joint_velocity_weight * identity);
        }
    }
    hessian.diagonal().array() += kAccelerationWeight;
    hessian *= kCostScale;
    gradient *= kCostScale;

    using Vector = Eigen::VectorXd;
    Vector box_low = Vector::Constant(kVariables, -in.max_acceleration);
    Vector box_high = Vector::Constant(kVariables, in.max_acceleration);
    // Exact discrete reserve for slewing acceleration back to zero before the
    // velocity limit.
    const double slew = in.max_jerk * in.dt;
    const auto braking = [&](double room) {
        return std::sqrt(slew * slew + 2. * in.max_jerk * std::max(0., room)) - slew;
    };
    for (int i = 0; i < kJoints; ++i) {
        box_low[i] = std::max({-in.max_acceleration, in.acceleration[i] - slew,
            -braking(in.max_velocity + in.velocity[i])});
        box_high[i] = std::min({in.max_acceleration, in.acceleration[i] + slew,
            braking(in.max_velocity - in.velocity[i])});
        if (box_low[i] > box_high[i] + 1e-12) {
            out.failure = "BRAKING_ENVELOPE";
            return out;
        }
        box_high[i] = std::max(box_high[i], box_low[i]);
        // A bound on this tick alone keeps every later tick solvable. Position
        // rows at the coarse prediction points could not guarantee that.
        constexpr double margin = 1e-6;
        const double high = StoppableAcceleration(
            box_low[i], box_high[i], in.upper[i] - in.position[i] - margin, in, in.velocity[i]);
        const double low = -StoppableAcceleration(
            -box_high[i], -box_low[i], in.position[i] - in.lower[i] - margin, in, -in.velocity[i]);
        if (low <= high) {
            box_low[i] = low;
            box_high[i] = high;
        }
    }

    // Rows: jerk between knots and velocity at each later point.
    constexpr int rows = 2 * kKnots * kJoints;
    Eigen::MatrixXd constraint = Eigen::MatrixXd::Zero(rows, kVariables);
    Vector low(rows), high(rows);
    // Braking at full jerk can end between two knots, which the linear segments
    // cannot represent. The excess predicted velocity is at most jerk*h^2/8.
    // Only predicted points get this margin; the issued step keeps exact bounds.
    const double coarse = in.max_jerk * kSegments[2] * kSegments[2] / 8. + 1e-4;
    int row = 0;
    const auto add = [&](int joint, const Coefficients &gain, double lo, double hi) {
        for (int k = 0; k < kKnots; ++k)
            constraint(row, k * kJoints + joint) = gain[k];
        low[row] = lo;
        high[row] = hi;
        ++row;
    };
    for (int i = 0; i < kJoints; ++i) {
        for (int k = 0; k < kKnots; ++k) {
            Coefficients gain = Coefficients::Zero();
            gain[k] = -1.;
            if (k + 1 < kKnots) gain[k + 1] = 1.;
            add(i, gain, -in.max_jerk * kSegments[k], in.max_jerk * kSegments[k]);
        }
        const double limit = in.max_velocity + coarse;
        for (int p = 1; p < points; ++p)
            add(i, velocity[p].gain, -limit - in.velocity[i], limit - in.velocity[i]);
    }

    // Most ticks touch no limit. A feasible unconstrained minimum is the QP
    // solution, so the iterative solver is only needed near the limits.
    Vector solution = hessian.llt().solve(-gradient);
    if (!solution.allFinite()) {
        out.failure = "QP_FACTORIZATION";
        return out;
    }
    const auto feasible = [&](const Vector &x, double tolerance) {
        const Vector value = constraint * x;
        return (x.array() >= box_low.array() - tolerance).all() &&
            (x.array() <= box_high.array() + tolerance).all() &&
            (value.array() >= low.array() - tolerance).all() &&
            (value.array() <= high.array() + tolerance).all();
    };
    if (!feasible(solution, 0.)) {
        namespace proxqp = proxsuite::proxqp;
        proxqp::dense::QP<double> qp(kVariables, 0, rows, true);
        qp.settings.eps_abs = 1e-6;
        qp.settings.eps_rel = 0.;
        // The library default allows 1500 inner iterations per outer one, which
        // would stall the physics thread. Recorded problems need far fewer.
        qp.settings.max_iter = in.max_iterations;
        qp.settings.max_iter_in = 100;
        // The default 1e-4 test reports feasible problems of this size as
        // infeasible after two or three iterations.
        qp.settings.eps_primal_inf = 1e-12;
        qp.settings.eps_dual_inf = 1e-12;
        qp.init(Eigen::MatrixXd(hessian), Vector(gradient), proxsuite::nullopt, proxsuite::nullopt,
            constraint, low, high, box_low, box_high);
        qp.solve();
        out.iterations = std::max(1, static_cast<int>(qp.results.info.iter));
        // An unfinished solve must not end the task. The bounds on this tick
        // hold every limit and leave room to brake, so clamping stays safe.
        if (qp.results.info.status == proxqp::QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE)
            out.clamped = "QP_INFEASIBLE";
        else if (qp.results.info.status != proxqp::QPSolverOutput::PROXQP_SOLVED)
            out.clamped = "QP_NOT_SOLVED";
        else if (!qp.results.x.allFinite() || !feasible(qp.results.x, 1e-5))
            out.clamped = "QP_RESIDUAL";
        else
            solution = qp.results.x;
    }
    // Remove solver tolerance from the issued step, or clamp an unfinished one.
    out.acceleration = solution.head<kJoints>()
                        .cwiseMax(box_low.head<kJoints>())
                        .cwiseMin(box_high.head<kJoints>());
    out.valid = true;
    out.failure = "";
    return out;
}
}  // namespace visual_grasp
