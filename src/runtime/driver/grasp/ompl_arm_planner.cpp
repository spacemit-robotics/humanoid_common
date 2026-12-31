/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file ompl_arm_planner.cpp
 * @brief 用 OMPL 规划手臂关节路径
 */

#include "ompl_arm_planner.h"
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace visual_grasp {
namespace ob = ompl::base;
namespace og = ompl::geometric;
JointPath CompactCollinearJointPath(const JointPath &path) {
    for (const auto &q : path)
        for (double v : q)
            if (!std::isfinite(v)) return path;
    JointPath out;
    const auto redundant = [](const ArmJoints &a, const ArmJoints &b, const ArmJoints &c) {
        int axis = 0;
        for (int i = 1; i < 7; ++i)
            if (std::abs(c[i] - a[i]) > std::abs(c[axis] - a[axis])) axis = i;
        const double span = c[axis] - a[axis];
        if (span == 0.) return a == b;  // Preserve a genuine reversal, even on one line.
        const double u = (b[axis] - a[axis]) / span;
        if (u < 0. || u > 1.) return false;
        for (int i = 0; i < 7; ++i)
            if (std::abs(b[i] - (a[i] + u * (c[i] - a[i]))) > 1e-12) return false;
        return true;
    };
    for (const auto &q : path) {
        out.push_back(q);
        while (out.size() >= 3) {
            const auto n = out.size();
            if (!redundant(out[n - 3], out[n - 2], out[n - 1])) break;
            out[n - 2] = out[n - 1];
            out.pop_back();
        }
    }
    return out;
}
namespace {
constexpr double kResolution = .008;
double MaxDelta(const ArmJoints &a, const ArmJoints &b) {
    double result = 0.;
    for (int i = 0; i < 7; ++i)
        result = std::max(result, std::abs(a[i] - b[i]));
    return result;
}
ArmJoints Read(const ob::State *state) {
    ArmJoints q{};
    std::copy_n(state->as<ob::RealVectorStateSpace::StateType>()->values, 7, q.begin());
    return q;
}
}  // namespace

OmplPathResult PlanOmplJointPath(const JointBounds &limits, const ArmJoints &start,
    const ArmJoints &goal, const JointValidity &valid, double timeout_s,
    const CancelPlanning &cancel) {
    OmplPathResult result;
    const auto begin = std::chrono::steady_clock::now();
    auto expired = [&] {
        return (cancel && cancel()) ||
            std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() >=
            timeout_s;
    };
    auto fail = [&](const char *reason) {
        result.valid = false;
        result.failure = reason;
        result.waypoints.clear();
        return result;
    };
    if (!valid || !std::isfinite(timeout_s) || timeout_s <= 0.) return fail("INVALID_REQUEST");
    if (cancel && cancel()) return fail("CANCELLED");
    auto space = std::make_shared<ob::RealVectorStateSpace>(7);
    ob::RealVectorBounds bounds(7);
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(limits[i][0]) || !std::isfinite(limits[i][1]) ||
            limits[i][0] >= limits[i][1])
            return fail("INVALID_BOUNDS");
        if (!std::isfinite(start[i]) || !std::isfinite(goal[i])) return fail("NONFINITE_JOINT");
        if (start[i] < limits[i][0] || start[i] > limits[i][1] || goal[i] < limits[i][0] ||
            goal[i] > limits[i][1])
            return fail("JOINT_LIMIT");
        bounds.setLow(i, limits[i][0]);
        bounds.setHigh(i, limits[i][1]);
    }
    if (!valid(start, nullptr)) return fail("INVALID_START");
    if (!valid(goal, nullptr)) return fail("INVALID_GOAL");
    space->setBounds(bounds);
    // This API uses a fraction of the whole state-space extent, not radians.
    space->setLongestValidSegmentFraction(std::min(.5, kResolution / space->getMaximumExtent()));
    og::SimpleSetup setup(space);
    bool simplifying = false;
    auto simplify_deadline = begin;
    setup.setStateValidityChecker([&](const ob::State *s) {
        return !expired() &&
            (!simplifying || std::chrono::steady_clock::now() < simplify_deadline) &&
            valid(Read(s), nullptr);
    });
    ob::ScopedState<> from(space), to(space);
    for (int i = 0; i < 7; ++i) {
        from[i] = start[i];
        to[i] = goal[i];
    }
    setup.setStartAndGoalStates(from, to, 1e-9);
    auto planner = std::make_shared<og::RRTConnect>(setup.getSpaceInformation());
    planner->setRange(.25);
    setup.setPlanner(planner);
    setup.setup();
    ob::PlannerStatus solved;
    // Prefer OMPL's validated straight connection when it exists. Starting
    // RRTConnect unconditionally introduces random excursions in empty space.
    if (setup.getSpaceInformation()->checkMotion(from.get(), to.get())) {
        auto direct = std::make_shared<og::PathGeometric>(setup.getSpaceInformation());
        direct->append(from.get());
        direct->append(to.get());
        setup.getProblemDefinition()->addSolutionPath(direct, false, 0., "OMPL/direct");
        solved = ob::PlannerStatus::EXACT_SOLUTION;
    } else
        solved = setup.solve(ob::PlannerTerminationCondition(expired));
    if (cancel && cancel()) return fail("CANCELLED");
    if (solved != ob::PlannerStatus::EXACT_SOLUTION) return fail("NO_EXACT_PATH");
    auto &path = setup.getSolutionPath();
    if (path.getStateCount() > 2) {
        // Tree expansion vertices are not mandatory stops. OMPL removes a
        // vertex only after its checkMotion validates the replacement edge.
        // Keep the same collision predicate/resolution and reserve at least
        // 75% of the remaining budget for our independent edge validation.
        const auto now = std::chrono::steady_clock::now();
        const double remaining = timeout_s - std::chrono::duration<double>(now - begin).count();
        simplify_deadline = now +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(std::max(0., std::min(.2, .25 * remaining))));
        simplifying = true;
        setup.getPathSimplifier()->reduceVertices(path, 64, 16, 1.);
        simplifying = false;
    }
    if (path.getStateCount() < 1 || MaxDelta(Read(path.getState(0)), start) > 1e-8 ||
        MaxDelta(Read(path.getState(path.getStateCount() - 1)), goal) > 1e-8)
        return fail("ENDPOINT_MISMATCH");
    // Recheck every retained/replacement edge, including exact endpoints.
    result.minimum_clearance_m = std::numeric_limits<double>::infinity();
    result.waypoints.push_back(start);
    for (std::size_t i = 1; i < path.getStateCount(); ++i) {
        const auto a = Read(path.getState(i - 1)), b = Read(path.getState(i));
        const int count = std::max(1, static_cast<int>(std::ceil(MaxDelta(a, b) / kResolution)));
        for (int k = 0; k <= count; ++k) {
            if (expired()) return fail(cancel && cancel() ? "CANCELLED" : "VALIDATION_TIMEOUT");
            ArmJoints q{};
            for (int j = 0; j < 7; ++j)
                q[j] = k == 0 ? a[j]
                            : (k == count ? b[j]
                                            : std::clamp(a[j] + (b[j] - a[j]) * k / count,
                                                std::min(a[j], b[j]), std::max(a[j], b[j])));
            double gap = std::numeric_limits<double>::infinity();
            if (!valid(q, &gap)) return fail("EDGE_INVALID");
            result.minimum_clearance_m = std::min(result.minimum_clearance_m, gap);
        }
        result.waypoints.push_back(b);
    }
    if (result.waypoints.size() == 1) {
        double gap = 0.;
        if (!valid(start, &gap)) return fail("EDGE_INVALID");
        result.minimum_clearance_m = gap;
        result.waypoints.push_back(goal);
    }
    result.waypoints.front() = start;
    result.waypoints.back() = goal;
    result.valid = true;
    return result;
}

OmplArmPlanner::OmplArmPlanner(const mjModel *model, ArmKinematics &arm)
    : model_(model), arm_(&arm) {
    if (!model) throw std::invalid_argument("OMPL arm planner requires a model");
}

OmplPathResult OmplArmPlanner::Plan(const mjData *data, const ArmJoints &start,
    const ArmJoints &goal, double clearance, double timeout, const CancelPlanning &cancel,
    const ArmPathOptions &options) const {
    if (!data || !std::isfinite(clearance) || clearance <= 0.) {
        OmplPathResult r;
        r.failure = "INVALID_REQUEST";
        return r;
    }
    const auto a = arm_->ToolPose(data, start), b = arm_->ToolPose(data, goal);
    std::string invalid_reason;
    auto valid = [&](const ArmJoints &q, double *gap) {
        if (!arm_->CheckState(data, q, clearance, gap, options.near_object, options.holding_object,
                &invalid_reason))
            return false;
        if (!options.near_object) return true;
        const auto p = arm_->ToolPose(data, q);
        double length = 0., dot = 0.;
        for (int i = 0; i < 3; ++i) {
            const double v = b.position[i] - a.position[i];
            length += v * v;
            dot += (p.position[i] - a.position[i]) * v;
        }
        const double t = length > 1e-12 ? std::clamp(dot / length, 0., 1.) : 0.;
        double distance = 0., trace = 0.;
        for (int i = 0; i < 3; ++i) {
            const double e = p.position[i] - a.position[i] - t * (b.position[i] - a.position[i]);
            distance += e * e;
        }
        for (int i = 0; i < 9; ++i)
            trace += p.rotation[i] * b.rotation[i];
        const bool within = distance <= options.corridor_radius_m * options.corridor_radius_m &&
            std::acos(std::clamp((trace - 1.) / 2., -1., 1.)) <= options.rotation_tolerance_rad;
        if (!within) invalid_reason = "CARTESIAN_CORRIDOR";
        return within;
    };
    if (options.cartesian || options.near_object) {
        OmplPathResult out;
        const auto begin = std::chrono::steady_clock::now();
        auto expired = [&] {
            return (cancel && cancel()) ||
                std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() >=
                timeout;
        };
        auto fail = [&](const char *why) {
            out.valid = false;
            out.failure = why;
            out.waypoints.clear();
            return out;
        };
        if (!std::isfinite(timeout) || timeout <= 0.) return fail("INVALID_REQUEST");
        if (!valid(start, nullptr)) return fail("INVALID_START");
        if (!valid(goal, nullptr)) return fail("INVALID_GOAL");
        using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
        auto rotation = [](const ToolTransform &p) {
            return Eigen::Quaterniond(Eigen::Map<const Matrix>(p.rotation.data()));
        };
        const auto qa = rotation(a), qb = rotation(b);
        double distance = 0.;
        for (int i = 0; i < 3; ++i)
            distance += std::pow(b.position[i] - a.position[i], 2);
        const int count = std::max({1, static_cast<int>(std::ceil(std::sqrt(distance) / .01)),
            static_cast<int>(std::ceil(qa.angularDistance(qb) / .06)),
            static_cast<int>(std::ceil(MaxDelta(start, goal) / .06))});
        if (count > 400) return fail("CARTESIAN_TOO_LONG");
        JointPath dense{start};
        const char *refinement_failure = "CARTESIAN_JOINT_JUMP";
        // Cartesian spacing alone does not bound joint motion near a workspace
        // boundary. Subdivide only the offending interval; never accept a
        // jump or change either endpoint. A genuine discontinuity still fails
        // the same 0.20 rad check at the bounded refinement limit.
        auto append = [&](auto &&self, double from, double to, const ArmJoints &next,
                        int depth) -> bool {
            if (expired()) {
                refinement_failure = "CARTESIAN_TIMEOUT";
                return false;
            }
            if (dense.size() >= 401) {
                refinement_failure = "CARTESIAN_TOO_LONG";
                return false;
            }
            if (MaxDelta(dense.back(), next) <= .20) {
                dense.push_back(next);
                return true;
            }
            if (depth >= 8) return false;
            const double t = (from + to) * .5;
            std::array<double, 3> p{};
            ArmJoints seed{};
            for (int i = 0; i < 3; ++i)
                p[i] = a.position[i] + t * (b.position[i] - a.position[i]);
            for (int i = 0; i < 7; ++i)
                seed[i] = start[i] + t * (goal[i] - start[i]);
            const Matrix r = qa.slerp(t, qb).toRotationMatrix();
            std::array<double, 9> target_rotation{};
            std::copy_n(r.data(), 9, target_rotation.begin());
            const auto mid = arm_->Solve(data, p, target_rotation, seed);
            if (!mid.valid || mid.position_error_m > .0015 || mid.angle_error_rad > .015) {
                refinement_failure = "CARTESIAN_IK";
                return false;
            }
            return self(self, from, t, mid.joints, depth + 1) && self(self, t, to, next, depth + 1);
        };
        for (int k = 1; k < count; ++k) {
            if (expired()) return fail("CARTESIAN_TIMEOUT");
            const double t = static_cast<double>(k) / count;
            std::array<double, 3> p{};
            ArmJoints seed{};
            for (int i = 0; i < 3; ++i)
                p[i] = a.position[i] + t * (b.position[i] - a.position[i]);
            for (int i = 0; i < 7; ++i)
                seed[i] = start[i] + t * (goal[i] - start[i]);
            const Matrix r = qa.slerp(t, qb).toRotationMatrix();
            std::array<double, 9> target_rotation{};
            std::copy_n(r.data(), 9, target_rotation.begin());
            const auto solved = arm_->Solve(data, p, target_rotation, seed);
            if (!solved.valid || solved.position_error_m > .0015 || solved.angle_error_rad > .015)
                return fail("CARTESIAN_IK");
            if (!append(append, static_cast<double>(k - 1) / count, t, solved.joints, 0))
                return fail(refinement_failure);
        }
        if (!append(append, static_cast<double>(count - 1) / count, 1., goal, 0))
            return fail(refinement_failure);
        out.minimum_clearance_m = std::numeric_limits<double>::infinity();
        auto edge = [&](const ArmJoints &x, const ArmJoints &y) {
            const auto px = arm_->ToolPose(data, x), py = arm_->ToolPose(data, y);
            const auto rx = rotation(px), ry = rotation(py);
            const int samples =
                std::max(1, static_cast<int>(std::ceil(MaxDelta(x, y) / kResolution)));
            for (int k = 0; k <= samples; ++k) {
                if (expired()) return false;
                const double t = static_cast<double>(k) / samples;
                ArmJoints q{};
                for (int i = 0; i < 7; ++i)
                    q[i] = k == 0 ? x[i] : (k == samples ? y[i] : x[i] + t * (y[i] - x[i]));
                const auto pose = arm_->ToolPose(data, q);
                double e = 0.;
                for (int i = 0; i < 3; ++i)
                    e += std::pow(
                        pose.position[i] - px.position[i] - t * (py.position[i] - px.position[i]),
                        2);
                if (e > .002 * .002 || rotation(pose).angularDistance(rx.slerp(t, ry)) > .025)
                    return false;
                double gap = 0.;
                if (!valid(q, &gap)) return false;
                out.minimum_clearance_m = std::min(out.minimum_clearance_m, gap);
            }
            return true;
        };
        // Remove only bends whose replacement is still Cartesian AND collision
        // checked. This keeps timing compact without unchecked spline corners.
        out.waypoints.push_back(start);
        for (std::size_t i = 0; i + 1 < dense.size();) {
            if (!edge(dense[i], dense[i + 1]))
                return fail(expired() ? "VALIDATION_TIMEOUT" : "CARTESIAN_EDGE_INVALID");
            std::size_t last = i + 1;
            for (std::size_t j = i + 2; j < dense.size(); ++j) {
                if (!edge(dense[i], dense[j])) break;
                last = j;
            }
            if (expired()) return fail("VALIDATION_TIMEOUT");
            out.waypoints.push_back(dense[last]);
            i = last;
        }
        out.valid = true;
        return out;
    }
    auto result = PlanOmplJointPath(arm_->JointBounds(), start, goal, valid, timeout, cancel);
    if (!result.valid &&
        (result.failure == "EDGE_INVALID" || result.failure == "INVALID_START" ||
            result.failure == "INVALID_GOAL"))
        result.failure += "/" + invalid_reason;
    return result;
}
}  // namespace visual_grasp
