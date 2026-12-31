/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file ompl_grasp_worker.cpp
 * @brief 在独立线程里规划手臂路径，并按时间推进
 */

#include "ompl_grasp_worker.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace visual_grasp {
namespace {
double Delta(const ArmJoints &a, const ArmJoints &b) {
    double d = 0.;
    for (int i = 0; i < 7; ++i)
        d = std::max(d, std::abs(a[i] - b[i]));
    return d;
}
double SegmentDuration(const ArmJoints &a, const ArmJoints &b, double speed) {
    const double delta = Delta(a, b);
    return std::max({1.875 * delta / speed, std::sqrt((10. / std::sqrt(3.)) * delta / .8),
        std::cbrt(60. * delta / 5.)});
}
double JointMargin(const ArmJoints &q, const std::array<std::array<double, 2>, 7> &bounds) {
    double margin = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(q[i])) return -std::numeric_limits<double>::infinity();
        margin = std::min(margin, std::min(q[i] - bounds[i][0], bounds[i][1] - q[i]));
    }
    return margin;
}
double PathJointMargin(const JointPath &path, const std::array<std::array<double, 2>, 7> &bounds) {
    double margin = std::numeric_limits<double>::infinity();
    for (const auto &q : path)
        margin = std::min(margin, JointMargin(q, bounds));
    return margin;
}
}  // namespace
CruiseProfile CruiseProfile::Plan(double distance, double speed, double accel, double jerk) {
    CruiseProfile p;
    if (!(distance > 0.) || !(speed > 0.) || !(accel > 0.) || !(jerk > 0.)) return p;
    p.distance = distance;
    // Highest speed reachable when there is no room to cruise.
    double peak = .5 * accel *
        (std::sqrt(accel * accel / (jerk * jerk) + 4. * distance / accel) - accel / jerk);
    if (peak * jerk < accel * accel) peak = std::cbrt(distance * distance * jerk / 4.);
    p.speed = std::min(speed, peak);
    p.accel = std::min(accel, std::sqrt(p.speed * jerk));
    p.jerk_time = p.accel / jerk;
    p.ramp_time = p.speed / p.accel + p.jerk_time;
    p.duration = std::max(2. * p.ramp_time, distance / p.speed + p.ramp_time);
    return p;
}
double CruiseProfile::Fraction(double time) const {
    if (!(duration > 0.)) return 1.;
    const double t = std::clamp(time, 0., duration);
    const auto ramp = [this](double x) {
        const double jerk = accel / jerk_time;
        if (x <= jerk_time) return jerk * x * x * x / 6.;
        if (x <= ramp_time - jerk_time) {
            const double y = x - jerk_time;
            return jerk * jerk_time * jerk_time * jerk_time / 6. + .5 * accel * jerk_time * y +
                .5 * accel * y * y;
        }
        const double left = ramp_time - x;
        return .5 * speed * ramp_time - speed * left + jerk * left * left * left / 6.;
    };
    double travelled;
    if (t < ramp_time)
        travelled = ramp(t);
    else if (t > duration - ramp_time)
        travelled = distance - ramp(duration - t);
    else
        travelled = .5 * speed * ramp_time + speed * (t - ramp_time);
    return std::clamp(travelled / distance, 0., 1.);
}
OpeningPathResult PrepareOpeningPath(const JointPath &path, const JointEdgeCheck &check,
    double budget, double speed, const CancelPlanning &cancel, bool preserve_waypoints) {
    OpeningPathResult out;
    const auto fail = [&](const char *why) {
        out.valid = false;
        out.path.clear();
        out.failure = why;
        return out;
    };
    if (path.size() < 2 || !check || !std::isfinite(budget) || budget <= 0. ||
        !std::isfinite(speed) || speed <= 0.)
        return fail("INVALID_OPENING_REQUEST");
    for (const auto &q : path)
        for (double x : q)
            if (!std::isfinite(x)) return fail("NONFINITE_OPENING");
    if (preserve_waypoints) {
        // The raise-to-side edge is most often obstructed. Reject it before
        // scanning the safe retract edge. This only changes CHECK order:
        // each edge keeps its direction and the executed vertices stay intact.
        double duration = 0.;
        for (std::size_t j = path.size() - 1; j > 0; --j) {
            if (cancel && cancel()) return fail("OPENING_PREPARATION_CANCELLED");
            const bool safe = check(path[j - 1], path[j]);
            if (cancel && cancel()) return fail("OPENING_PREPARATION_CANCELLED");
            if (!safe) return fail("OPENING_NO_VALID_EDGES");
        }
        for (std::size_t j = 1; j < path.size(); ++j)
            duration += SegmentDuration(path[j - 1], path[j], speed) + .10;
        out.estimated_duration_s = duration / .60 + .17;
        if (out.estimated_duration_s > budget) return fail("OPENING_TIME_BUDGET");
        out.path = path;
        out.valid = true;
        return out;
    }
    // Ordered-vertex DAG. Cost is the executor's stopped quintic duration,
    // not Euclidean path length. Every selected shortcut is checked in full.
    // Two max ticks per edge cover quantization and corner advancement. The
    // 40% reserve is an admission margin, not a guarantee for arbitrary base
    // motion. The runtime timeout, tracking and sweep checks still apply.
    const auto n = path.size();
    std::vector<double> cost(n, std::numeric_limits<double>::infinity());
    std::vector<std::size_t> parent(n, n);
    cost[0] = 0.;
    for (std::size_t j = 1; j < n; ++j)
        for (std::size_t i = 0; i < j; ++i) {
            if (cancel && cancel()) return fail("OPENING_PREPARATION_CANCELLED");
            const double candidate = cost[i] + SegmentDuration(path[i], path[j], speed) + .10;
            if (!std::isfinite(candidate) || candidate >= cost[j]) continue;
            const bool safe = check(path[i], path[j]);
            if (cancel && cancel()) return fail("OPENING_PREPARATION_CANCELLED");
            if (safe) {
                cost[j] = candidate;
                parent[j] = i;
            }
        }
    out.estimated_duration_s = cost.back() / .60 + .17;
    if (!std::isfinite(cost.back())) return fail("OPENING_NO_VALID_EDGES");
    if (out.estimated_duration_s > budget) return fail("OPENING_TIME_BUDGET");
    for (auto i = n - 1;; i = parent[i]) {
        out.path.push_back(path[i]);
        if (i == 0) break;
    }
    std::reverse(out.path.begin(), out.path.end());
    out.valid = true;
    return out;
}
double ArmPathFollower::NominalDuration(const JointPath &path, double speed, double dt) {
    const double invalid = std::numeric_limits<double>::infinity();
    if (path.size() < 2 || !std::isfinite(speed) || speed <= 0. || !std::isfinite(dt) || dt <= 0. ||
        dt > .05)
        return invalid;
    for (const auto &q : path)
        for (double value : q)
            if (!std::isfinite(value)) return invalid;
    double duration = .12;  // Endpoint settling time, as required by Step().
    for (std::size_t i = 1; i < path.size(); ++i) {
        const double segment = std::max(dt, SegmentDuration(path[i - 1], path[i], speed));
        duration += std::ceil(segment / dt) * dt + dt;  // Corner advancement/rounding.
    }
    return std::isfinite(duration) ? duration : invalid;
}
ArmExecutionBudget::ArmExecutionBudget(double base) : base_s_(base), limit_s_(base) {
    if (!std::isfinite(base) || base <= 0. || !std::isfinite(3. * base))
        throw std::invalid_argument("invalid arm phase execution budget");
}
bool ArmExecutionBudget::Admit(const JointPath &path, double speed, double dt, double elapsed) {
    const double nominal = ArmPathFollower::NominalDuration(path, speed, dt);
    if (!std::isfinite(nominal) || !std::isfinite(elapsed) || elapsed < 0. || elapsed >= limit_s_)
        return false;
    if (admitted_) return true;
    // A finite allowance for balance-induced clock slowing and physical
    // settling. A completely stalled clock still expires at this deadline.
    const double requested = std::max(base_s_, elapsed + nominal / .60 + 2.);
    if (!std::isfinite(requested) || requested > 3. * base_s_) return false;
    limit_s_ = requested;
    admitted_ = true;
    return true;
}
bool ArmPathFollower::Load(JointPath path) {
    path_.clear();
    index_ = 0;
    elapsed_ = 0.;
    duration_ = 0.;
    segment_ready_ = false;
    Pause();
    if (path.size() < 2) return false;
    for (const auto &q : path)
        for (double v : q)
            if (!std::isfinite(v)) return false;
    path_ = std::move(path);
    return true;
}
void ArmPathFollower::Pause() {
    have_measured_ = false;
    settled_time_ = 0.;
    residual_time_ = 0.;
    aligned_time_ = 0.;
    segment_ready_ = false;
}
ArmPathStep ArmPathFollower::Step(const ArmJoints &command, const ArmJoints &measured,
    double max_step, double dt, double goal_error_m, const ArmJoints *reference_offset,
    double progress_scale) {
    ArmPathStep out;
    out.next = command;
    auto invalid = [&] {
        Pause();
        return out;
    };
    if (path_.empty() || !std::isfinite(max_step) || max_step <= 0. ||
        !std::isfinite(progress_scale) || progress_scale < 0. || progress_scale > 1. ||
        !std::isfinite(dt) || dt <= 0. || dt > .05 || !std::isfinite(goal_error_m) ||
        goal_error_m < 0.)
        return invalid();
    for (int i = 0; i < 7; ++i)
        if (!std::isfinite(command[i]) || !std::isfinite(measured[i]) ||
            (reference_offset && !std::isfinite((*reference_offset)[i])))
            return invalid();
    const auto compensated = [&](ArmJoints q) {
        if (reference_offset)
            for (int i = 0; i < 7; ++i)
                q[i] += (*reference_offset)[i];
        return q;
    };
    if (Delta(compensated(command), measured) > .18) return invalid();
    out.measured_speed_rad_s = have_measured_ ? Delta(measured, previous_measured_) / dt
                                            : std::numeric_limits<double>::infinity();
    const bool slow = out.measured_speed_rad_s < .08;
    previous_measured_ = measured;
    have_measured_ = true;
    if (index_ + 1 < path_.size() && (!segment_ready_ || elapsed_ >= duration_) &&
        Delta(command, path_[index_]) < 1e-9 && Delta(measured, compensated(path_[index_])) < .02) {
        ++index_;
        segment_ready_ = false;
    }
    if (!segment_ready_) {
        segment_start_ = command;
        elapsed_ = 0.;
        // Synchronized quintic time scaling: every output lies on the exact
        // validated segment. Stop at corners; never smooth through obstacles.
        // max |s'|=1.875, |s''|=10/sqrt(3), |s'''|=60.
        duration_ = std::max(dt, SegmentDuration(command, path_[index_], max_step / dt));
        cruise_ = {};
        if (cruise_accel_ > 0.) {
            // 2 rad/s^3 leaves most of the 5 rad/s^3 limit to base compensation.
            const auto cruise = CruiseProfile::Plan(
                Delta(command, path_[index_]), max_step / dt, cruise_accel_, 2.);
            if (cruise.duration > 0. && cruise.duration < duration_) {
                cruise_ = cruise;
                duration_ = std::max(dt, cruise.duration);
            }
        }
        duration_ = std::ceil(duration_ / dt) * dt;
        segment_ready_ = true;
    }
    // Slow only the nominal trajectory clock. Measured speed, settling and
    // servo integration still use the real tick. The downstream bounded servo
    // retains physical v/a/jerk limits when this clock changes rate.
    elapsed_ = std::min(duration_, elapsed_ + dt * progress_scale);
    const double u = elapsed_ / duration_;
    const double alpha = cruise_.duration > 0. ? cruise_.Fraction(elapsed_)
                                            : u * u * u * (10. + u * (-15. + 6. * u));
    for (int i = 0; i < 7; ++i)
        out.next[i] = segment_start_[i] + alpha * (path_[index_][i] - segment_start_[i]);
    if (elapsed_ >= duration_) out.next = path_[index_];
    out.valid = true;
    const bool at_end = index_ + 1 == path_.size() && elapsed_ >= duration_ &&
        out.next == path_.back() && Delta(measured, compensated(path_.back())) < .02;
    // A moving arm can cross the position tolerance without having settled.
    // Qualify measured settling, not time elapsed since planning began.
    settled_time_ = at_end && slow ? settled_time_ + dt : 0.;
    aligned_time_ = at_end && slow && goal_error_m < .008 ? aligned_time_ + dt : 0.;
    residual_time_ = at_end && goal_error_m > .008 ? residual_time_ + dt : 0.;
    out.reached = aligned_time_ >= .12 - 1e-9;
    out.replan = settled_time_ >= .12 - 1e-9 && residual_time_ >= .2 - 1e-9;
    out.settled_time_s = settled_time_;
    out.residual_time_s = residual_time_;
    return out;
}

OmplGraspWorker::OmplGraspWorker(const mjModel *m, std::string tcp, int first)
    : model_(m),
        tcp_(std::move(tcp)),
        first_(first),
        queued_data_(m ? mj_makeData(m) : nullptr, mj_deleteData),
        work_data_(m ? mj_makeData(m) : nullptr, mj_deleteData) {
    if (!m || !queued_data_ || !work_data_)
        throw std::invalid_argument("OMPL worker requires model/data");
    thread_ = std::thread(&OmplGraspWorker::Run, this);
}
OmplGraspWorker::~OmplGraspWorker() {
    {
        // Atomic predicate storage alone cannot prevent a lost notification
        // between the waiter's predicate check and its actual wait. Publish
        // shutdown under the same mutex used by condition_variable::wait.
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_.store(true);
        Cancel();
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
}
void OmplGraspWorker::Cancel() {
    generation_.fetch_add(1);
}
std::uint64_t OmplGraspWorker::Submit(const mjData *data, const GraspPlanRequest &request) {
    if (!data) return 0;
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return 0;
    mj_copyData(queued_data_.get(), model_, data);
    queued_request_ = request;
    queued_id_ = generation_.fetch_add(1) + 1;
    ready_ = false;
    pending_ = true;
    wake_.notify_one();
    return queued_id_;
}
bool OmplGraspWorker::Poll(std::uint64_t id, GraspPlanResult *out) {
    if (!out) return false;
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !ready_ || result_.id != id || generation_.load() != id) return false;
    *out = std::move(result_);
    ready_ = false;
    return true;
}
bool OmplGraspWorker::SnapshotCompatible(
    const mjModel *m, const mjData *d, const std::vector<double> &snapshot, bool ignore_neck) {
    if (!m || !d || snapshot.size() != static_cast<std::size_t>(m->nq)) return false;
    int neck_qpos[2] = {-1, -1};
    if (ignore_neck && m->nu > 13) {
        for (int i = 0; i < 2; ++i) {
            const int actuator = 12 + i;
            const int joint = m->actuator_trnid[2 * actuator];
            if (m->actuator_trntype[actuator] != mjTRN_JOINT || joint < 0 || joint >= m->njnt)
                return false;
            neck_qpos[i] = m->jnt_qposadr[joint];
        }
    }
    for (int j = 0; j < m->njnt; ++j) {
        const int a = m->jnt_qposadr[j];
        if (ignore_neck && (a == neck_qpos[0] || a == neck_qpos[1])) {
            // Allow the finite head-alignment motion, never invalid state.
            if (!std::isfinite(d->qpos[a]) || !std::isfinite(snapshot[a])) return false;
            continue;
        }
        if (m->jnt_type[j] == mjJNT_FREE) {
            double distance = 0., dot = 0.;
            for (int i = 0; i < 3; ++i) {
                const double e = d->qpos[a + i] - snapshot[a + i];
                distance += e * e;
            }
            for (int i = 0; i < 4; ++i)
                dot += d->qpos[a + 3 + i] * snapshot[a + 3 + i];
            if (!std::isfinite(distance) || !std::isfinite(dot) || distance > .01 * .01 ||
                2. * std::acos(std::clamp(std::abs(dot), 0., 1.)) > .04)
                return false;
        } else if (m->jnt_type[j] == mjJNT_HINGE || m->jnt_type[j] == mjJNT_SLIDE) {
            const double error = std::abs(d->qpos[a] - snapshot[a]);
            if (!std::isfinite(error) || error > (m->jnt_type[j] == mjJNT_SLIDE ? .005 : .05))
                return false;
        } else
            return false;
    }
    return true;
}
void OmplGraspWorker::Run() {
    // Worker owns a separate IK/collision scratch; live callback never shares it.
    std::unique_ptr<ArmKinematics> arm;
    try {
        arm = std::make_unique<ArmKinematics>(model_, tcp_, first_);
    } catch (...) {
    }
    for (;;) {
        GraspPlanRequest request;
        std::uint64_t id = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return stopping_.load() || pending_; });
            if (stopping_.load()) return;
            request = queued_request_;
            id = queued_id_;
            pending_ = false;
            mj_copyData(work_data_.get(), model_, queued_data_.get());
        }
        GraspPlanResult out;
        out.id = id;
        const auto begin = std::chrono::steady_clock::now();
        auto cancelled = [&] { return stopping_.load() || generation_.load() != id; };
        auto remaining = [&] {
            return request.budget_s -
                std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        };
        try {
            if (!arm) throw std::runtime_error("missing kinematics");
            if (!arm->SelectObject(request.object_geom))
                throw std::runtime_error("invalid grasp object identity");
            mj_kinematics(model_, work_data_.get());
            mj_comPos(model_, work_data_.get());
            out.snapshot_qpos.assign(work_data_->qpos, work_data_->qpos + model_->nq);
            OmplArmPlanner planner(model_, *arm);
            const auto measured = arm->Joints(work_data_.get());
            const auto start = request.command_start.value_or(measured);
            std::string bridge_failure;
            if (request.command_start && Delta(measured, start) > .18)
                out.failure = "COMMAND_START_TRACKING_ERROR";
            else if (request.command_start &&
                !arm->CheckMotion(work_data_.get(), measured, start, request.travel_clearance,
                    nullptr, request.options.near_object, request.options.holding_object,
                    &bridge_failure))
                out.failure = "COMMAND_START_COLLISION/" + bridge_failure;
            if (!out.failure.empty()) {
            }  // Both full routes and corrections need a safe bridge.
            else if (request.joint_goal) {
                if (request.whole_route || request.placement_route ||
                    request.options.holding_object || request.options.near_object ||
                    request.options.cartesian)
                    out.failure = "INVALID_EMPTY_ARM_RETURN";
                else {
                    if (request.opening_time_budget_s > 0.) {
                        // The direct fold grazes the table clearance corridor
                        // and a random detour spends the return budget. Try
                        // bounded retraction arcs and use only edges that
                        // were swept in full, so no random search is needed.
                        const auto expired = [&] { return cancelled() || remaining() <= 0.; };
                        struct CheckedEdge {
                            ArmJoints from, to;
                            bool valid;
                            double clearance_m;
                        };
                        std::vector<CheckedEdge> checked;
                        double edge_clearance = request.travel_clearance;
                        const auto edge = [&](const ArmJoints &a, const ArmJoints &b) {
                            if (expired()) return false;
                            // This entire scope owns one immutable snapshot
                            // and clearance. In particular, do not rescan the
                            // same rejected direct shortcut for every arc.
                            for (const auto &e : checked)
                                if (e.from == a && e.to == b) return e.valid;
                            double gap = std::numeric_limits<double>::infinity();
                            const bool valid =
                                arm->CheckMotion(work_data_.get(), a, b, edge_clearance,
                                    &gap, false, false, nullptr, nullptr, true);
                            checked.push_back({a, b, valid, gap});
                            return valid;
                        };
                        OpeningPathResult prepared;
                        for (const double wanted :
                            {request.preferred_clearance, request.travel_clearance}) {
                            if (wanted < request.travel_clearance) continue;
                            edge_clearance = wanted;
                            checked.clear();
                            // Folding half way before pulling back lowers the
                            // wrist into the tabletop corridor. Also consider
                            // an earlier retraction corner. All candidates use the
                            // same full swept checks and stopped-path time budget.
                            for (const auto arc : std::array<std::array<double, 2>, 7>{{{.5, 0.},
                                    {.2, .3}, {.5, .3}, {.5, .45}, {.5, .6}, {.2, .45}, {.3, .45}}}) {
                                const double fraction = arc[0], retract = arc[1];
                                JointPath candidate{start};
                                if (retract > 0.) {
                                    ArmJoints mid{};
                                    for (int i = 0; i < 7; ++i)
                                        mid[i] =
                                            start[i] + fraction * ((*request.joint_goal)[i] - start[i]);
                                    // Shoulder pitch has the same sign on both arms.
                                    // Positive retracts the hand from the tabletop.
                                    mid[0] += retract;
                                    candidate.push_back(mid);
                                }
                                candidate.push_back(*request.joint_goal);
                                prepared =
                                    PrepareOpeningPath(candidate, edge, request.opening_time_budget_s,
                                        request.opening_speed_rad_s, expired);
                                if (prepared.valid || expired()) break;
                            }
                            if (!prepared.valid && !request.way_back.empty()) {
                                JointPath candidate{start};
                                candidate.insert(candidate.end(), request.way_back.begin(),
                                    request.way_back.end());
                                candidate.push_back(*request.joint_goal);
                                prepared =
                                    PrepareOpeningPath(candidate, edge, request.opening_time_budget_s,
                                        request.opening_speed_rad_s, expired);
                            }
                            if (prepared.valid || expired()) break;
                        }
                        out.valid = prepared.valid;
                        out.failure = prepared.failure;
                        if (out.valid) {
                            out.path.valid = true;
                            out.path.waypoints = std::move(prepared.path);
                            const auto &path = out.path.waypoints;
                            out.path.minimum_clearance_m = std::numeric_limits<double>::infinity();
                            for (std::size_t i = 1; i < path.size(); ++i)
                                for (const auto &e : checked)
                                    if (e.from == path[i - 1] && e.to == path[i])
                                        out.path.minimum_clearance_m = std::min(
                                            out.path.minimum_clearance_m, e.clearance_m);
                        }
                    } else {
                        out.path = planner.Plan(work_data_.get(), start, *request.joint_goal,
                            request.travel_clearance, remaining(), cancelled);
                        out.valid = out.path.valid;
                        out.failure = out.path.failure;
                    }
                }
            } else if (request.whole_route) {
                std::string detail;
                const RouteConnector connect = [&](const ArmJoints &a, const ArmJoints &b,
                                                double clearance, bool near, double *gap,
                                                JointPath *path) {
                    if (cancelled() || remaining() <= 0.) {
                        detail = "CANCELLED_OR_BUDGET";
                        return false;
                    }
                    if (request.structured_opening && !near && Delta(a, start) < 1e-10) {
                        // Empty-hand opening: fixed finite retract-and-raise
                        // arcs before any random search. Positive shoulder
                        // pitch moves both hands away from the table. Keep
                        // extra planned margin for the floating base; runtime
                        // still checks the measured 40 mm corridor.
                        const auto expired = [&] { return cancelled() || remaining() <= 0.; };
                        OpeningPathResult prepared;
                        for (double retract : {.3, .45, .6}) {
                            ArmJoints mid{};
                            for (int i = 0; i < 7; ++i)
                                mid[i] = .5 * (a[i] + b[i]);
                            mid[0] += retract;
                            const auto edge = [&](const ArmJoints &x, const ArmJoints &y) {
                                return !expired() &&
                                    arm->CheckMotion(work_data_.get(), x, y, clearance + .06,
                                        nullptr, false, false, nullptr, nullptr, true);
                            };
                            prepared =
                                PrepareOpeningPath({a, mid, b}, edge, request.opening_time_budget_s,
                                    request.opening_speed_rad_s, expired, true);
                            if (prepared.valid || expired()) break;
                        }
                        if (!prepared.valid) {
                            detail = prepared.failure;
                            return false;
                        }
                        *path = {a};
                        *gap = std::numeric_limits<double>::infinity();
                        for (std::size_t i = 1; i < prepared.path.size(); ++i) {
                            const auto segment =
                                planner.Plan(work_data_.get(), prepared.path[i - 1],
                                    prepared.path[i], clearance + .06, remaining(), cancelled);
                            if (!segment.valid) {
                                detail = segment.failure;
                                return false;
                            }
                            *gap = std::min(*gap, segment.minimum_clearance_m);
                            path->insert(path->end(), segment.waypoints.begin() + 1,
                                segment.waypoints.end());
                        }
                        return true;
                    }
                    ArmPathOptions options;
                    options.near_object = near;
                    const auto pa = arm->ToolPose(work_data_.get(), a),
                            pb = arm->ToolPose(work_data_.get(), b);
                    double trace = 0.;
                    for (int i = 0; i < 9; ++i)
                        trace += pa.rotation[i] * pb.rotation[i];
                    options.cartesian =
                        near || std::acos(std::clamp((trace - 1.) / 2., -1., 1.)) < .04;
                    const auto result = planner.Plan(
                        work_data_.get(), a, b, clearance, remaining(), cancelled, options);
                    *gap = result.minimum_clearance_m;
                    if (!result.valid) {
                        detail = result.failure;
                        return false;
                    }
                    *path = result.waypoints;
                    return true;
                };
                out.route = arm->PlanCompactTabletop(work_data_.get(), request.seed, request.goal,
                    request.grasp_z, request.lift_z, request.travel_clearance,
                    request.grasp_clearance, connect, &start);
                out.valid = out.route.valid;
                out.failure =
                    out.valid ? "" : out.route.failure + (detail.empty() ? "" : "/" + detail);
                out.ik_residual_m = out.route.position_error_m;
                if (out.valid && request.opening_time_budget_s != 0.) {
                    const auto expired = [&] { return cancelled() || remaining() <= 0.; };
                    const JointEdgeCheck edge = [&](const ArmJoints &a, const ArmJoints &b) {
                        return !expired() &&
                            arm->CheckMotion(work_data_.get(), a, b,
                                request.travel_clearance + (request.structured_opening ? .06 : 0.),
                                nullptr);
                    };
                    auto prepared =
                        PrepareOpeningPath(out.route.side_path, edge, request.opening_time_budget_s,
                            request.opening_speed_rad_s, expired, request.structured_opening);
                    if (prepared.valid)
                        out.route.side_path = std::move(prepared.path);
                    else {
                        out.valid = false;
                        out.route.valid = false;
                        out.failure = prepared.failure;
                    }
                }
            } else {
                // Start from the robot's CURRENT branch. A preflight branch
                // can saturate a wrist limit after the free base has moved,
                // although a nearby solution from the measured arm exists.
                if (request.placement_route && out.failure.empty()) {
                    if (!request.options.holding_object || !request.options.near_object ||
                        !request.options.cartesian)
                        out.failure = "INVALID_PLACEMENT_OPTIONS";
                    else {
                        std::string detail;
                        const RouteConnector connect = [&](const ArmJoints &a, const ArmJoints &b,
                                                        double clearance, bool, double *gap,
                                                        JointPath *path) {
                            if (cancelled() || remaining() <= 0.) {
                                detail = "CANCELLED_OR_BUDGET";
                                return false;
                            }
                            const auto result = planner.Plan(work_data_.get(), a, b, clearance,
                                remaining(), cancelled, request.options);
                            *gap = result.minimum_clearance_m;
                            if (!result.valid) {
                                detail = result.failure;
                                return false;
                            }
                            *path = result.waypoints;
                            return true;
                        };
                        out.placement = arm->PlanPlacement(work_data_.get(), start,
                            request.object_goal, request.object_in_tcp, request.rotation,
                            request.lift_z, request.travel_clearance, connect);
                        out.valid = out.placement.valid;
                        out.path.valid = out.valid;
                        out.path.waypoints = out.placement.path;
                        out.failure = out.valid
                            ? std::string{}
                            : out.placement.failure + (detail.empty() ? "" : "/" + detail);
                    }
                } else if (!request.placement_route) {
                    // Keep a current-state solution that is already compact.
                    // Otherwise try the preflight branch: a successful IK from
                    // the side pose can wind the wrist past that corridor.
                    const auto compact = [](const ArmJoints &q) {
                        return std::abs(q[4]) < 1.6 && std::abs(q[2]) < 1.6;
                    };
                    auto solution = out.failure.empty()
                        ? arm->Solve(work_data_.get(), request.goal, request.rotation, start)
                        : PoseSolution{};
                    if (out.failure.empty() &&
                        (!solution.valid ||
                            (request.structured_opening && !compact(solution.joints))) &&
                        !cancelled() && remaining() > 0.)
                        solution = arm->Solve(
                            work_data_.get(), request.goal, request.rotation, request.seed);
                    // Only a failed structured empty-hand solve uses the bounded
                    // fallback. Preserve successful existing branches and every
                    // ordinary/loaded caller. No target or acceptance tolerance
                    // is changed, and the budget and collision checks still apply.
                    if (out.failure.empty() && request.structured_opening && !solution.valid &&
                        !cancelled() && remaining() > 0.) {
                        solution = arm->Solve(
                            work_data_.get(), request.goal, request.rotation, start, true);
                        if ((!solution.valid || !compact(solution.joints)) && !cancelled() &&
                            remaining() > 0.)
                            solution = arm->Solve(work_data_.get(), request.goal, request.rotation,
                                request.seed, true);
                    }
                    out.ik_residual_m = solution.position_error_m;
                    if (!out.failure.empty()) {
                    }  // Preserve the actionable bridge failure.
                    else if (!solution.valid)
                        out.failure = "POSE_IK_FAILED";
                    else if (request.structured_opening && !compact(solution.joints))
                        out.failure = "POSTURE_TWIST";
                    else if (cancelled() || remaining() <= 0.)
                        out.failure = "CANCELLED_OR_BUDGET";
                    else if (request.minimum_joint_margin_rad > 0.) {
                        if (!std::isfinite(request.minimum_joint_margin_rad) ||
                            request.minimum_joint_margin_rad > .5) {
                            out.failure = "INVALID_JOINT_MARGIN";
                        } else {
                            const auto bounds = arm->JointBounds();
                            std::vector<PoseSolution> candidates;
                            if (JointMargin(solution.joints, bounds) >=
                                request.minimum_joint_margin_rad)
                                candidates.push_back(solution);
                            // The regular IK seed can be valid yet leave the arm
                            // almost fully extended. For explicitly qualified
                            // return motions, explore two bounded wrist-pitch
                            // redundancy seeds and rank by actual model margin.
                            for (const auto &seed : {request.seed, solution.joints}) {
                                if (!candidates.empty()) break;
                                for (const double offset : {-1.8, 1.8}) {
                                    if (cancelled() || remaining() <= 0.) break;
                                    auto alternate_seed = seed;
                                    alternate_seed[5] = std::clamp(alternate_seed[5] + offset,
                                        bounds[5][0] + .01, bounds[5][1] - .01);
                                    if (std::abs(alternate_seed[5] - seed[5]) < .05) continue;
                                    auto alternate = arm->Solve(work_data_.get(), request.goal,
                                        request.rotation, alternate_seed);
                                    if (alternate.valid &&
                                        (!request.structured_opening ||
                                            compact(alternate.joints)) &&
                                        JointMargin(alternate.joints, bounds) >=
                                            request.minimum_joint_margin_rad)
                                        candidates.push_back(alternate);
                                }
                            }
                            // A high pregrasp can saturate wrist pitch for every
                            // pitch-only seed. Then explore the other two wrist
                            // redundancy directions.
                            if (candidates.empty() && request.structured_opening) {
                                for (const auto &seed : {request.seed, solution.joints}) {
                                    if (!candidates.empty()) break;
                                    for (int joint : {4, 6})
                                        for (double offset : {-1.8, 1.8}) {
                                            if (cancelled() || remaining() <= 0.) break;
                                            auto alternate_seed = seed;
                                            alternate_seed[joint] = std::clamp(seed[joint] + offset,
                                                bounds[joint][0] + .01, bounds[joint][1] - .01);
                                            if (std::abs(alternate_seed[joint] - seed[joint]) < .05)
                                                continue;
                                            auto alternate = arm->Solve(work_data_.get(),
                                                request.goal, request.rotation, alternate_seed);
                                            if (alternate.valid && compact(alternate.joints) &&
                                                JointMargin(alternate.joints, bounds) >=
                                                    request.minimum_joint_margin_rad)
                                                candidates.push_back(alternate);
                                        }
                                }
                            }
                            std::stable_sort(candidates.begin(), candidates.end(),
                                [&](const PoseSolution &a, const PoseSolution &b) {
                                    return JointMargin(a.joints, bounds) >
                                        JointMargin(b.joints, bounds);
                                });
                            if (candidates.empty()) out.failure = "JOINT_MARGIN_UNAVAILABLE";
                            for (const auto &candidate : candidates) {
                                if (cancelled() || remaining() <= 0.) break;
                                auto planned = planner.Plan(work_data_.get(), start,
                                    candidate.joints, request.travel_clearance, remaining(),
                                    cancelled, request.options);
                                if (planned.valid && request.structured_opening &&
                                    !std::all_of(planned.waypoints.begin(), planned.waypoints.end(),
                                        compact)) {
                                    out.failure = "PATH_POSTURE_TWIST";
                                    continue;
                                }
                                if (!planned.valid ||
                                    PathJointMargin(planned.waypoints, bounds) <
                                        request.minimum_joint_margin_rad) {
                                    out.failure = planned.valid ? "PATH_JOINT_MARGIN_UNAVAILABLE"
                                                                : planned.failure;
                                    continue;
                                }
                                out.path = std::move(planned);
                                out.valid = true;
                                out.failure.clear();
                                solution = candidate;
                                out.ik_residual_m = candidate.position_error_m;
                                break;
                            }
                        }
                    } else {
                        out.path = planner.Plan(work_data_.get(), start, solution.joints,
                            request.travel_clearance, remaining(), cancelled, request.options);
                        out.valid = out.path.valid;
                        out.failure = out.path.failure;
                        // Every executed segment interpolates these joint
                        // vertices, so a per-joint box also covers its edges.
                        if (out.valid && request.structured_opening &&
                            !std::all_of(
                                out.path.waypoints.begin(), out.path.waypoints.end(), compact)) {
                            out.valid = false;
                            out.path.valid = false;
                            out.failure = "PATH_POSTURE_TWIST";
                        }
                    }
                }
            }
        } catch (const std::exception &e) {
            out.failure = std::string("PLANNER_EXCEPTION:") + e.what();
        }
        if (remaining() <= 0.) {
            out.valid = false;
            out.failure =
                "PLANNING_BUDGET" + (out.failure.empty() ? std::string{} : "/" + out.failure);
        }
        out.planning_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                .count();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!cancelled()) {
            result_ = std::move(out);
            ready_ = true;
        }
    }
}
}  // namespace visual_grasp
