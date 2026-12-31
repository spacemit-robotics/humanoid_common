/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_grasp_kinematics.cpp
 * @brief 手臂运动学、碰撞检查、抓取与放置路线和末端跟踪
 */

#include "mujoco_grasp_kinematics.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "arm_tracking_qp.h"
#include "grasp_policy.h"

namespace visual_grasp {
namespace {
// A transformed bounding box supplies a conservative lower bound. In 3.4.0
// native CCD can return zero for nearly parallel, separated thin boxes. Never
// interpret that zero as proof of penetration when the full AABBs are apart.
double BoundsDistance(
    const mjModel *model, const mjData *data, int a, int b, bool tight_mesh = false) {
    std::array<double, 3> ac{}, bc{}, ae{}, be{};
    for (int r = 0; r < 3; ++r) {
        ac[r] = data->geom_xpos[3 * a + r];
        bc[r] = data->geom_xpos[3 * b + r];
        for (int c = 0; c < 3; ++c) {
            ac[r] += data->geom_xmat[9 * a + 3 * r + c] * model->geom_aabb[6 * a + c];
            bc[r] += data->geom_xmat[9 * b + 3 * r + c] * model->geom_aabb[6 * b + c];
            ae[r] += std::abs(data->geom_xmat[9 * a + 3 * r + c]) * model->geom_aabb[6 * a + 3 + c];
            be[r] += std::abs(data->geom_xmat[9 * b + 3 * r + c]) * model->geom_aabb[6 * b + 3 + c];
        }
    }
    if (tight_mesh) {
        // Transform vertices, not the corners of their local bounding box.
        // This still encloses the entire convex collision hull, so it is a
        // lower bound even when native CCD has a degenerate zero result.
        // Use only as a fallback; normal broad-phase remains constant-cost.
        const auto tighten = [&](int geom, auto &center, auto &extent) {
            if (model->geom_type[geom] != mjGEOM_MESH) return;
            const int mesh = model->geom_dataid[geom];
            if (mesh < 0 || model->mesh_vertnum[mesh] <= 0) return;
            std::array<double, 3> lo, hi;
            lo.fill(std::numeric_limits<double>::infinity());
            hi.fill(-std::numeric_limits<double>::infinity());
            const float *vertices = model->mesh_vert + 3 * model->mesh_vertadr[mesh];
            for (int v = 0; v < model->mesh_vertnum[mesh]; ++v)
                for (int r = 0; r < 3; ++r) {
                    double x = data->geom_xpos[3 * geom + r];
                    for (int c = 0; c < 3; ++c)
                        x += data->geom_xmat[9 * geom + 3 * r + c] * vertices[3 * v + c];
                    lo[r] = std::min(lo[r], x);
                    hi[r] = std::max(hi[r], x);
                }
            for (int r = 0; r < 3; ++r) {
                center[r] = .5 * (lo[r] + hi[r]);
                extent[r] = .5 * (hi[r] - lo[r]) + 1e-9;  // Round outward, never inward.
            }
        };
        tighten(a, ac, ae);
        tighten(b, bc, be);
    }
    double sum = 0.;
    for (int r = 0; r < 3; ++r) {
        const double gap = std::max(0., std::abs(ac[r] - bc[r]) - ae[r] - be[r]);
        sum += gap * gap;
    }
    return std::sqrt(sum);
}
double BoxProjectionDistance(const mjModel *model, const mjData *data, int a, int b) {
    if (model->geom_type[a] != mjGEOM_BOX || model->geom_type[b] != mjGEOM_BOX) return 0.;
    using Vec = Eigen::Vector3d;
    using Mat = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    const Eigen::Map<const Mat> ra(data->geom_xmat + 9 * a), rb(data->geom_xmat + 9 * b);
    const Vec delta = Eigen::Map<const Vec>(data->geom_xpos + 3 * b) -
        Eigen::Map<const Vec>(data->geom_xpos + 3 * a);
    double lower = 0.;
    const auto project = [&](Vec axis) {
        const double norm = axis.norm();
        if (norm < 1e-10) return;  // Parallel-axis degeneracy: retain other bounds.
        axis /= norm;
        double radius = 0.;
        for (int i = 0; i < 3; ++i)
            radius += std::abs(axis.dot(ra.col(i))) * model->geom_size[3 * a + i] +
                std::abs(axis.dot(rb.col(i))) * model->geom_size[3 * b + i];
        // A normalized projection gap is a conservative distance lower bound.
        // Never sum these correlated axes; round down for floating-point error.
        lower = std::max(lower, std::abs(axis.dot(delta)) - radius - 1e-9);
    };
    for (int i = 0; i < 3; ++i) {
        project(ra.col(i));
        project(rb.col(i));
        for (int j = 0; j < 3; ++j)
            project(ra.col(i).cross(rb.col(j)));
    }
    return lower;
}
double ClearanceDistance(const mjModel *model, const mjData *data, int a, int b, double threshold) {
    const double bounds = BoundsDistance(model, data, a, b);
    if (bounds > std::max(.02, threshold)) return bounds;
    const double narrow = mj_geomDistance(model, data, a, b, .2, nullptr);
    double gap = std::max(bounds, narrow);
    if (gap < threshold && narrow <= 0.) {
        gap = std::max(gap, BoundsDistance(model, data, a, b, true));
        if (gap < threshold) gap = std::max(gap, BoxProjectionDistance(model, data, a, b));
    }
    return gap;
}
}  // namespace
ToolTransform LiftHandoffReference(const ToolTransform &nominal, const ToolTransform &start,
    const ToolTransform &end, const ToolTransform &held) {
    auto out = nominal;
    const auto finite = [](const auto &values) {
        return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
    };
    for (const auto *pose : {&nominal, &start, &end, &held})
        if (!finite(pose->position) || !finite(pose->rotation)) {
            out.position.fill(std::numeric_limits<double>::quiet_NaN());
            return out;
        }
    using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    const Eigen::Map<const Eigen::Vector3d> a(start.position.data()), b(end.position.data()),
        p(nominal.position.data());
    const Eigen::Vector3d delta = b - a;
    if (delta.squaredNorm() < 1e-12) {
        out.position.fill(std::numeric_limits<double>::quiet_NaN());
        return out;
    }
    if (nominal.position == start.position && nominal.rotation == start.rotation) return held;
    const double u = std::clamp((p - a).dot(delta) / delta.squaredNorm(), 0., 1.);
    if (u >= 1.) return nominal;
    const double weight = 1. - u * u * u * (10. + u * (-15. + 6. * u));
    for (int i = 0; i < 3; ++i)
        out.position[i] += weight * (held.position[i] - start.position[i]);
    const Eigen::Map<const Matrix> initial(start.rotation.data()), target(held.rotation.data()),
        current(nominal.rotation.data());
    const Eigen::Quaterniond alignment(target * initial.transpose());
    Eigen::Map<Matrix> result(out.rotation.data());
    result =
        Eigen::Quaterniond::Identity().slerp(weight, alignment.normalized()).toRotationMatrix() *
        current;
    return out;
}
ArmKinematics::ArmKinematics(const mjModel *model, const std::string &tcp, int first)
    : model_(model),
        scratch_(model ? mj_makeData(model) : nullptr, mj_deleteData),
        closure_scratch_(model ? mj_makeData(model) : nullptr, mj_deleteData) {
    if (!model || !scratch_ || (first != 14 && first != 21) || model->nu != 30)
        throw std::invalid_argument("visual grasp requires canonical 28 joints + two grippers");
    site_ = mj_name2id(model, mjOBJ_SITE, tcp.c_str());
    left_ = first == 14;
    if (site_ < 0) throw std::invalid_argument("visual grasp TCP missing");
    for (int i = 0; i < 7; ++i) {
        const int actuator = first + i;
        joints_[i] = model->actuator_trnid[2 * actuator];
        if (model->actuator_trntype[actuator] != mjTRN_JOINT || joints_[i] < 0 ||
            joints_[i] >= model->njnt || model->jnt_type[joints_[i]] != mjJNT_HINGE)
            throw std::invalid_argument("noncanonical arm actuator mapping");
        const char *actuator_name = mj_id2name(model, mjOBJ_ACTUATOR, actuator);
        const char *joint_name = mj_id2name(model, mjOBJ_JOINT, joints_[i]);
        if (!actuator_name || !joint_name || std::string(actuator_name) != joint_name)
            throw std::invalid_argument("arm actuator and joint names differ");
        qpos_[i] = model->jnt_qposadr[joints_[i]];
        dofs_[i] = model->jnt_dofadr[joints_[i]];
    }
    const int root = model->jnt_bodyid[joints_[0]];
    const int table_root = mj_name2id(model, mjOBJ_BODY, "table");
    const std::string prefix = first == 14 ? "left_gripper_" : "right_gripper_";
    for (int geom = 0; geom < model->ngeom; ++geom) {
        if (!model->geom_contype[geom] && !model->geom_conaffinity[geom]) continue;
        const char *raw = mj_id2name(model, mjOBJ_GEOM, geom);
        const std::string name = raw ? raw : "";
        // Sorted and waiting blocks remain obstacles; only the selected target
        // is excluded below and handled by the explicit finger-contact checks.
        int owner = model->geom_bodyid[geom];
        while (owner > 0 && owner != table_root)
            owner = model->body_parentid[owner];
        const bool owned_by_table = table_root > 0 && owner == table_root;
        if (owned_by_table || name == "table_top" || name.rfind("table_leg_", 0) == 0 ||
            name.rfind("sort_tray_", 0) == 0 || name.rfind("sort_object_", 0) == 0)
            table_geoms_.push_back(geom);
        int body = model->geom_bodyid[geom];
        while (body > 0 && body != root)
            body = model->body_parentid[body];
        if (body == root) arm_geoms_.push_back(geom);
        if (name.rfind(prefix, 0) == 0) gripper_geoms_.push_back(geom);
    }
    if (table_geoms_.empty() || gripper_geoms_.empty())
        throw std::invalid_argument("grasp table/gripper collision geometry missing");
    active_geom_.assign(model->ngeom, false);
    for (int g : arm_geoms_)
        active_geom_[g] = true;
    SelectObject("grasp_object_geom");
    positive_pad_ = mj_name2id(model, mjOBJ_GEOM, (prefix + "positive_pad").c_str());
    negative_pad_ = mj_name2id(model, mjOBJ_GEOM, (prefix + "negative_pad").c_str());
    jp_.resize(3 * model->nv);
    jr_.resize(3 * model->nv);
    collision_snapshot_.resize(model->nq + 7 * model->nmocap);
}
bool ArmKinematics::SelectObject(const std::string &name) {
    collision_cache_size_ = 0;
    object_geom_ = -1;
    object_qpos_ = -1;
    const int geom = mj_name2id(model_, mjOBJ_GEOM, name.c_str());
    if (geom < 0 || model_->geom_type[geom] != mjGEOM_BOX ||
        (!model_->geom_contype[geom] && !model_->geom_conaffinity[geom]))
        return false;
    const int body = model_->geom_bodyid[geom];
    if (body <= 0 || model_->body_jntnum[body] != 1 || model_->body_geomnum[body] != 1)
        return false;
    const int joint = model_->body_jntadr[body];
    if (joint < 0 || model_->jnt_type[joint] != mjJNT_FREE || active_geom_[geom]) return false;
    object_geom_ = geom;
    object_qpos_ = model_->jnt_qposadr[joint];
    return true;
}
ArmJoints ArmKinematics::Joints(const mjData *data) const {
    ArmJoints q{};
    for (int i = 0; i < 7; ++i)
        q[i] = data->qpos[qpos_[i]];
    return q;
}
void ArmKinematics::CopyGeometryState(const mjData *data) {
    // Rigid, awake geometry only depends on qpos/mocap. Do not copy the MBs
    // of solver/dynamics workspace for every sampled configuration. Models and
    // callbacks needing additional state still get the full copy.
    if (model_->nflex || model_->nplugin || (model_->opt.enableflags & mjENBL_SLEEP) ||
        mjcb_contactfilter) {
        mj_copyData(scratch_.get(), model_, data);
        return;
    }
    scratch_->time = data->time;
    mju_copy(scratch_->qpos, data->qpos, model_->nq);
    if (model_->nmocap) {
        mju_copy(scratch_->mocap_pos, data->mocap_pos, 3 * model_->nmocap);
        mju_copy(scratch_->mocap_quat, data->mocap_quat, 4 * model_->nmocap);
    }
}
std::array<std::array<double, 2>, 7> ArmKinematics::JointBounds() const {
    std::array<std::array<double, 2>, 7> bounds{};
    for (int i = 0; i < 7; ++i) {
        bounds[i] = {
            model_->jnt_range[2 * joints_[i]] + .002, model_->jnt_range[2 * joints_[i] + 1] - .002};
    }
    return bounds;
}
ArmKinematics::CollisionBatch::CollisionBatch(ArmKinematics &owner) : owner_(owner) {
    if (owner_.collision_batch_) throw std::logic_error("nested collision batch");
    owner_.collision_batch_ = true;
    owner_.collision_evaluations_ = owner_.collision_hits_ = 0;
    owner_.collision_cache_size_ = 0;
    owner_.collision_snapshot_valid_ = false;
}
ArmKinematics::CollisionBatch::~CollisionBatch() {
    owner_.collision_batch_ = false;
}
std::size_t ArmKinematics::CollisionBatch::Evaluations() const {
    return owner_.collision_evaluations_;
}
std::size_t ArmKinematics::CollisionBatch::Hits() const {
    return owner_.collision_hits_;
}
bool ArmKinematics::CheckState(const mjData *data, const ArmJoints &q, double clearance,
    double *minimum, bool allow_pad_contact, bool holding_object, std::string *failure,
    CollisionTrace *trace) {
    const bool reusable = collision_batch_ && data && !model_->nflex && !model_->nplugin &&
        !(model_->opt.enableflags & mjENBL_SLEEP) && !mjcb_contactfilter;
    if (!reusable) {
        collision_cache_size_ = 0;
        collision_snapshot_valid_ = false;
        if (collision_batch_) ++collision_evaluations_;
        return CheckStateUncached(
            data, q, clearance, minimum, allow_pad_contact, holding_object, failure, trace);
    }
    const auto same = [&](const mjtNum *src, int n, int offset) {
        return std::equal(src, src + n, collision_snapshot_.begin() + offset);
    };
    const bool unchanged = collision_snapshot_valid_ && same(data->qpos, model_->nq, 0) &&
        (!model_->nmocap ||
            (same(data->mocap_pos, 3 * model_->nmocap, model_->nq) &&
                same(data->mocap_quat, 4 * model_->nmocap, model_->nq + 3 * model_->nmocap)));
    if (!unchanged) {
        collision_cache_size_ = 0;
        collision_snapshot_valid_ = true;
        std::copy_n(data->qpos, model_->nq, collision_snapshot_.begin());
        if (model_->nmocap) {
            std::copy_n(
                data->mocap_pos, 3 * model_->nmocap, collision_snapshot_.begin() + model_->nq);
            std::copy_n(data->mocap_quat, 4 * model_->nmocap,
                collision_snapshot_.begin() + model_->nq + 3 * model_->nmocap);
        }
    }
    for (std::size_t i = 0; i < collision_cache_size_; ++i) {
        const auto &entry = collision_cache_[i];
        if (entry.joints == q && entry.clearance == clearance &&
            entry.allow_pad == allow_pad_contact && entry.holding == holding_object) {
            ++collision_hits_;
            if (minimum) *minimum = entry.minimum;
            if (trace) *trace = entry.trace;
            // CheckState leaves failure untouched on success.
            return true;
        }
    }
    ++collision_evaluations_;
    CollisionTrace observed;
    double gap = .2;
    const bool valid = CheckStateUncached(
        data, q, clearance, &gap, allow_pad_contact, holding_object, failure, &observed);
    if (trace) *trace = observed;
    // Invalid requests can return before assigning a distance. The caller's
    // value then stays as it was.
    if (minimum && std::isfinite(observed.table_min)) *minimum = gap;
    if (valid && collision_cache_size_ < collision_cache_.size()) {
        auto &entry = collision_cache_[collision_cache_size_++];
        entry.joints = q;
        entry.clearance = clearance;
        entry.minimum = gap;
        entry.allow_pad = allow_pad_contact;
        entry.holding = holding_object;
        entry.trace = observed;
    }
    // Never memoize rejection: retain native failure diagnostics on every
    // failed query. Capacity exhaustion falls back to the complete checker.
    return valid;
}
bool ArmKinematics::CheckStateUncached(const mjData *data, const ArmJoints &q, double clearance,
    double *minimum_distance, bool allow_pad_contact, bool holding_object, std::string *failure,
    CollisionTrace *trace) {
    if (trace) {
        *trace = CollisionTrace{};
        trace->states = 1;
    }
    auto fail = [&](const char *reason) {
        if (failure) *failure = reason;
        return false;
    };
    if (!data || !(clearance > 0.) || !std::isfinite(clearance)) return fail("INVALID_REQUEST");
    CopyGeometryState(data);
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(q[i])) return fail("NONFINITE_JOINT");
        if (q[i] < model_->jnt_range[2 * joints_[i]] + .002 ||
            q[i] > model_->jnt_range[2 * joints_[i] + 1] - .002)
            return fail("JOINT_LIMIT");
    }
    ToolTransform measured_tcp;
    if (holding_object) {
        if (object_geom_ < 0 || object_qpos_ < 0) return fail("HELD_OBJECT_MISSING");
        // mj_step advances qpos but can leave source site transforms at the
        // preceding integration stage. Derive BOTH ends from this qpos slice;
        // even a stationary arm must never translate the measured object.
        mj_kinematics(model_, scratch_.get());
        std::copy_n(scratch_->site_xpos + 3 * site_, 3, measured_tcp.position.begin());
        std::copy_n(scratch_->site_xmat + 9 * site_, 9, measured_tcp.rotation.begin());
    }
    Set(q);
    if (holding_object) {
        // Carry the measured object rigidly with the TCP in the planning copy.
        // Never alter live object state or disable its environment collisions.
        double delta[9], old_transpose[9], relative[3], offset[3], rotation[9];
        mju_transpose(old_transpose, measured_tcp.rotation.data(), 3, 3);
        mju_mulMatMat(delta, scratch_->site_xmat + 9 * site_, old_transpose, 3, 3, 3);
        for (int i = 0; i < 3; ++i)
            relative[i] = data->qpos[object_qpos_ + i] - measured_tcp.position[i];
        mju_mulMatVec(offset, delta, relative, 3, 3);
        for (int i = 0; i < 3; ++i)
            scratch_->qpos[object_qpos_ + i] = scratch_->site_xpos[3 * site_ + i] + offset[i];
        double object_rotation[9];
        mju_quat2Mat(object_rotation, data->qpos + object_qpos_ + 3);
        mju_mulMatMat(rotation, delta, object_rotation, 3, 3, 3);
        mju_mat2Quat(scratch_->qpos + object_qpos_ + 3, rotation);
        mj_kinematics(model_, scratch_.get());
        mj_comPos(model_, scratch_.get());
    }
    const double distance = TableDistance(scratch_.get(), clearance);
    if (trace) trace->table_min = distance;
    if (minimum_distance) *minimum_distance = distance;
    if (distance < clearance) {
        return fail("TABLE_CLEARANCE");
    }
    if (object_geom_ >= 0 && model_->geom_type[object_geom_] == mjGEOM_BOX) {
        for (int g : arm_geoms_) {
            if (model_->geom_type[g] != mjGEOM_BOX ||
                (allow_pad_contact && (g == positive_pad_ || g == negative_pad_)))
                continue;
            // MuJoCo 3.4 native CCD can return zero *without a contact* for
            // coincident thin boxes. Zero is not evidence of clearance.
            // Fail closed on overlapping AABBs unless narrow phase proves a
            // positive gap. This may conservatively reject a rotated box.
            if (BoundsDistance(model_, scratch_.get(), g, object_geom_) <= 0. &&
                mj_geomDistance(model_, scratch_.get(), g, object_geom_, .01, nullptr) <= 0.)
                return fail("OBJECT_BOX_OVERLAP");
        }
    }
    // MuJoCo applies collision masks, adjacent-link filtering and explicit
    // model exclusions. Only named finger-pad/target contact is allowed.
    mj_collision(model_, scratch_.get());
    for (int i = 0; i < scratch_->ncon; ++i) {
        const auto &c = scratch_->contact[i];
        if (c.geom1 < 0 || c.geom2 < 0) continue;
        const bool active = active_geom_[c.geom1] || active_geom_[c.geom2];
        const bool object = c.geom1 == object_geom_ || c.geom2 == object_geom_;
        const int other = c.geom1 == object_geom_ ? c.geom2 : c.geom1;
        if (object && allow_pad_contact && (other == positive_pad_ || other == negative_pad_))
            continue;
        if (trace && holding_object && object) {
            if (trace->held_contacts++ == 0 || c.dist < trace->held_min) trace->held_min = c.dist;
        }
        if (active && c.dist < 0.) {
            return fail("ROBOT_CONTACT");
        }
        // Initial supported object/table contact is allowed, penetration is not.
        if (holding_object && object && c.dist < -.001) {
            return fail("HELD_OBJECT_CONTACT");
        }
    }
    return true;
}
bool ArmKinematics::FreeClosureSafe(const mjData *data, const ArmJoints &from, const ArmJoints &to,
    double next_aperture, const std::array<double, 3> &center, double edge) {
    if (!data || !closure_scratch_ || model_->nflex || model_->nplugin || mjcb_contactfilter ||
        (model_->opt.enableflags & mjENBL_SLEEP) || !std::isfinite(next_aperture) ||
        next_aperture < -.06 || next_aperture > 0. || !std::isfinite(edge) || edge <= 0. ||
        !std::all_of(center.begin(), center.end(), [](double x) { return std::isfinite(x); }))
        return false;
    auto *closed = closure_scratch_.get();
    // Geometry-only snapshot. Never copy a speculative state into live data.
    std::copy_n(data->qpos, model_->nq, closed->qpos);
    closed->time = data->time;
    if (model_->nmocap) {
        std::copy_n(data->mocap_pos, 3 * model_->nmocap, closed->mocap_pos);
        std::copy_n(data->mocap_quat, 4 * model_->nmocap, closed->mocap_quat);
    }
    const std::string prefix = left_ ? "left_gripper_" : "right_gripper_";
    std::array<int, 2> fingers{};
    std::array<double, 2> final_fingers{};
    int finger_index = 0;
    double closure = 0.;
    for (const char *side : {"positive", "negative"}) {
        const int joint = mj_name2id(model_, mjOBJ_JOINT, (prefix + side + "_joint").c_str());
        const int pad = mj_name2id(model_, mjOBJ_GEOM, (prefix + side + "_pad").c_str());
        const double sign = std::string(side) == "positive" ? 1. : -1.;
        if (joint < 0 || pad < 0 || model_->jnt_type[joint] != mjJNT_SLIDE ||
            model_->geom_type[pad] != mjGEOM_BOX ||
            model_->geom_bodyid[pad] != model_->jnt_bodyid[joint] ||
            model_->jnt_axis[3 * joint] != 0. || model_->jnt_axis[3 * joint + 1] != sign ||
            model_->jnt_axis[3 * joint + 2] != 0. || model_->geom_quat[4 * pad] != 1.)
            return false;
        // The smaller of measured and commanded openings includes existing
        // finger lag/asymmetry. A new opening command cannot hide a closed pad.
        const int index = model_->jnt_qposadr[joint];
        fingers[finger_index] = index;
        final_fingers[finger_index] = std::min(data->qpos[index], next_aperture);
        closure = std::max(closure, data->qpos[index] - final_fingers[finger_index]);
        ++finger_index;
    }
    // Bounded work: a large finger tracking lag requires waiting, not a
    // coarse sweep or unbounded work in the physics producer.
    if (closure > .004) return false;
    const int finger_steps = std::max(1, static_cast<int>(std::ceil(closure / .001)));
    const auto measured = Joints(data);
    for (const auto &start : {from, measured}) {
        double delta = 0.;
        for (int i = 0; i < 7; ++i) {
            if (!std::isfinite(start[i]) || !std::isfinite(to[i])) return false;
            delta = std::max(delta, std::abs(start[i] - to[i]));
        }
        if (delta > 6.4) return false;
        const int count = std::max(1, static_cast<int>(std::ceil(delta / .008)));
        for (int k = 0; k <= count; ++k)
            for (int f = 0; f <= finger_steps; ++f) {
                ArmJoints q{};
                for (int i = 0; i < 7; ++i)
                    q[i] = start[i] + (to[i] - start[i]) * k / count;
                for (int i = 0; i < 2; ++i)
                    closed->qpos[fingers[i]] = data->qpos[fingers[i]] +
                        (final_fingers[i] - data->qpos[fingers[i]]) * f / finger_steps;
                // The arm/table/self/non-pad-object checks, repeated with the
                // more-closed finger geometry. No cached scratch is assumed.
                if (!CheckState(closed, q, .004, nullptr, true, false)) return false;
                CopyGeometryState(closed);
                Set(q);
                for (int pad : {positive_pad_, negative_pad_}) {
                    const double sign = pad == positive_pad_ ? 1. : -1.;
                    double distance = 0., extent = 0.;
                    for (int axis = 0; axis < 3; ++axis) {
                        const double normal = scratch_->geom_xmat[9 * pad + 3 * axis + 1];
                        distance +=
                            sign * normal * (scratch_->geom_xpos[3 * pad + axis] - center[axis]);
                        extent += .5 * edge * std::abs(normal);
                    }
                    // Separating-plane proof for the whole upright cube, not
                    // just its center. Finger motion toward this final opening
                    // monotonically decreases this gap in the parallel proxy.
                    if (distance - model_->geom_size[3 * pad + 1] - extent - .005 < .004)
                        return false;
                }
            }
    }
    return true;
}
ToolTransform ArmKinematics::ToolPose(const mjData *data, const ArmJoints &q) {
    CopyGeometryState(data);
    Set(q);
    ToolTransform result;
    std::copy_n(scratch_->site_xpos + 3 * site_, 3, result.position.begin());
    std::copy_n(scratch_->site_xmat + 9 * site_, 9, result.rotation.begin());
    return result;
}
ToolTransform ArmKinematics::ToolPoseAtSnapshot(
    const mjData *data, const std::vector<double> &snapshot, const ArmJoints &q) {
    if (snapshot.size() != static_cast<std::size_t>(model_->nq))
        throw std::invalid_argument("invalid pose reference snapshot");
    CopyGeometryState(data);
    std::copy(snapshot.begin(), snapshot.end(), scratch_->qpos);
    Set(q);
    ToolTransform result;
    std::copy_n(scratch_->site_xpos + 3 * site_, 3, result.position.begin());
    std::copy_n(scratch_->site_xmat + 9 * site_, 9, result.rotation.begin());
    return result;
}
PoseSolution ArmKinematics::DifferentialTarget(
    const mjData *data, const ArmJoints &q, const ToolTransform &target) {
    PoseSolution out;
    out.joints = q;
    out.failure = "INVALID_POSE";
    const auto finite = [](double v) { return std::isfinite(v); };
    if (!data || !std::all_of(q.begin(), q.end(), finite) ||
        !std::all_of(target.position.begin(), target.position.end(), finite) ||
        !std::all_of(target.rotation.begin(), target.rotation.end(), finite))
        return out;
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> desired(
        target.rotation.data());
    if ((desired * desired.transpose() - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
        std::abs(desired.determinant() - 1.) > 1e-5)
        return out;
    CopyGeometryState(data);
    Set(q);
    const Eigen::Map<const Eigen::Vector3d> current(scratch_->site_xpos + 3 * site_);
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> actual(
        scratch_->site_xmat + 9 * site_);
    const Eigen::Vector3d ep = Eigen::Map<const Eigen::Vector3d>(target.position.data()) - current;
    const Eigen::AngleAxisd difference(desired * actual.transpose());
    const Eigen::Vector3d er = difference.axis() * difference.angle();
    out.position_error_m = ep.norm();
    out.angle_error_rad = er.norm();
    // This servo corrects a local prevalidated route, never replaces global IK.
    out.failure = "LOCAL_POSE_ENVELOPE";
    if (!ep.allFinite() || !er.allFinite() || ep.norm() > .025 || er.norm() > .12) return out;
    mj_jacSite(model_, scratch_.get(), jp_.data(), jr_.data(), site_);
    Eigen::Matrix<double, 6, 7> jac;
    for (int c = 0; c < 7; ++c)
        for (int r = 0; r < 3; ++r) {
            jac(r, c) = jp_[r * model_->nv + dofs_[c]];
            jac(r + 3, c) = .25 * jr_[r * model_->nv + dofs_[c]];
        }
    Eigen::Matrix<double, 6, 1> error;
    error << ep, .25 * er;
    const Eigen::Matrix<double, 6, 6> a =
        jac * jac.transpose() + .0001 * Eigen::Matrix<double, 6, 6>::Identity();
    // This is a target regularizer, never an unchecked actuator increment.
    const Eigen::Matrix<double, 7, 1> dq = jac.transpose() * a.ldlt().solve(error);
    if (!dq.allFinite()) return out;
    for (int i = 0; i < 7; ++i)
        out.joints[i] += dq[i];
    out.valid = true;
    out.failure = "";
    return out;
}
PoseSolution ArmKinematics::LinearizePose(const mjData *data, const ArmJoints &q,
    const ToolTransform &target, std::array<double, 6> *error, std::array<double, 42> *jacobian) {
    // DifferentialTarget validates the request and leaves the scratch state at q.
    PoseSolution out = DifferentialTarget(data, q, target);
    if (!out.valid) return out;
    const Eigen::Map<const Eigen::Vector3d> current(scratch_->site_xpos + 3 * site_);
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> actual(
        scratch_->site_xmat + 9 * site_),
        desired(target.rotation.data());
    const Eigen::AngleAxisd difference(desired * actual.transpose());
    const Eigen::Vector3d ep = Eigen::Map<const Eigen::Vector3d>(target.position.data()) - current;
    const Eigen::Vector3d er = .25 * difference.axis() * difference.angle();
    for (int r = 0; r < 3; ++r) {
        (*error)[r] = ep[r];
        (*error)[r + 3] = er[r];
        for (int c = 0; c < 7; ++c) {
            (*jacobian)[7 * r + c] = jp_[r * model_->nv + dofs_[c]];
            (*jacobian)[7 * (r + 3) + c] = .25 * jr_[r * model_->nv + dofs_[c]];
        }
    }
    return out;
}
PoseSolution ArmPoseServo::StepQp(ArmKinematics &arm, const mjData *data, const ArmJoints &command,
    const ToolTransform &target, double dt, double speed, const ArmJoints *reference_velocity,
    const ArmJoints *posture_reference) {
    PoseSolution out;
    out.joints = command;
    out.failure = "INVALID_SERVO_REQUEST";
    if (!std::isfinite(dt) || dt <= 0. || dt > .05 || !std::isfinite(speed) || speed <= 0. ||
        speed > kMaxJointSpeedRadS)
        return out;
    const auto bounded = [speed](double v) {
        return std::isfinite(v) && std::abs(v) <= speed + 1e-8;
    };
    if (reference_velocity &&
        !std::all_of(reference_velocity->begin(), reference_velocity->end(), bounded))
        return out;
    const auto bounds = arm.JointBounds();
    TrackingQpInput input;
    TrackingQpInput::Joints posture_offset = TrackingQpInput::Joints::Zero();
    for (int i = 0; i < 7; ++i) {
        input.lower[i] = bounds[i][0];
        input.upper[i] = bounds[i][1];
        if (posture_reference) {
            const double value = (*posture_reference)[i];
            if (!std::isfinite(value) || value < bounds[i][0] || value > bounds[i][1]) {
                out.failure = "INVALID_POSTURE_REFERENCE";
                return out;
            }
            posture_offset[i] = value - command[i];
        }
    }
    std::array<double, 6> error{};
    std::array<double, 42> jacobian{};
    const auto pose = arm.LinearizePose(data, command, target, &error, &jacobian);
    if (!pose.valid) return pose;
    input.jacobian =
        Eigen::Map<const Eigen::Matrix<double, 6, 7, Eigen::RowMajor>>(jacobian.data());
    input.error = Eigen::Map<const TrackingQpInput::Task>(error.data());
    input.position = Eigen::Map<const TrackingQpInput::Joints>(command.data());
    input.velocity = Eigen::Map<const TrackingQpInput::Joints>(velocity_.data());
    input.acceleration = Eigen::Map<const TrackingQpInput::Joints>(acceleration_.data());
    if (reference_velocity)
        input.nominal_velocity =
            Eigen::Map<const TrackingQpInput::Joints>(reference_velocity->data());
    if (posture_reference) {
        // Return to the planned posture at a set rate, using only motion that
        // leaves the tool pose alone. The horizon is too short for a weak
        // position weight to do this, and a strong one would cost tool accuracy
        // once the base has moved since planning.
        Eigen::Matrix<double, 6, 6> gram = input.jacobian * input.jacobian.transpose();
        gram.diagonal().array() += 1e-8;
        const TrackingQpInput::Task moved = input.jacobian * posture_offset;
        const TrackingQpInput::Joints free =
            posture_offset - input.jacobian.transpose() * gram.ldlt().solve(moved);
        constexpr double rate = 3., limit = .1;  // [1/s], [rad/s]
        input.nominal_velocity +=
            free * std::min(rate, limit / std::max(free.cwiseAbs().maxCoeff(), 1e-9));
    }
    input.dt = dt;
    input.max_velocity = speed;

    // Target motion between two ticks = error change + own motion. What the
    // nominal route does not explain comes from the floating base. A larger
    // step is a new reference, not base motion, and keeps the old estimate.
    auto base_velocity = base_velocity_;
    TrackingQpInput::Task seen = TrackingQpInput::Task::Zero();
    const bool continuous = have_previous_error_ && command == issued_command_;
    if (continuous) {
        const Eigen::Map<const TrackingQpInput::Task> before(previous_error_.data());
        const TrackingQpInput::Joints moved =
            input.position - Eigen::Map<const TrackingQpInput::Joints>(previous_command_.data());
        const TrackingQpInput::Task observed =
            (input.error - before + input.jacobian * moved) / dt -
            input.jacobian * input.nominal_velocity;
        if (observed.head<3>().norm() < .15 && observed.tail<3>().norm() < .10) {
            const double blend = dt / (dt + .04);
            for (int i = 0; i < 6; ++i)
                base_velocity[i] += blend * (observed[i] - base_velocity[i]);
            seen = observed;
        }
    } else
        base_velocity.fill(0.);
    // The standing body yaws at about 2 Hz when the arm pushes against it.
    // Answering that motion feeds it, so a band-pass picks it out of the base
    // displacement and the arm leaves it alone. Slower sway is still followed.
    // Centered below 2 Hz to keep the closed loop calm down to 1.6 Hz.
    constexpr double w0 = 2. * mjPI * 1.6, width = .9 * w0;
    auto resonance = resonance_, resonance_rate = resonance_rate_;
    for (int i = 0; i < 6; ++i) {
        // Semi-implicit, damping implicit: stable for every accepted dt.
        resonance_rate[i] = (resonance_rate[i] + dt * (width * seen[i] - w0 * w0 * resonance[i])) /
            (1. + dt * width);
        resonance[i] += dt * resonance_rate[i];
    }
    // Sway repeats over one to two seconds, so its strength fades slowly and
    // survives both the turning points and a new reference.
    double strength = 0.;
    for (int i = 0; i < 3; ++i)
        strength += base_velocity[i] * base_velocity[i];
    const double sway_power =
        sway_power_ + dt / (dt + (strength > sway_power_ ? .3 : 1.)) * (strength - sway_power_);
    input.sway_power = sway_power;
    TrackingQpInput::Task base = Eigen::Map<const TrackingQpInput::Task>(base_velocity.data());
    base -= Eigen::Map<const TrackingQpInput::Task>(resonance_rate.data());
    input.error -= Eigen::Map<const TrackingQpInput::Task>(resonance.data());
    input.target_velocity = base + input.jacobian * input.nominal_velocity;
    input.error += base * dt;

    const auto solved = SolveTrackingQp(input);
    if (!solved.valid) {
        out.failure = solved.failure;
        return out;
    }
    if (*solved.clamped)
        std::cerr << "[arm-qp] clamped step: " << solved.clamped
                << " iterations=" << solved.iterations << '\n';
    auto velocity = velocity_, acceleration = acceleration_;
    for (int i = 0; i < 7; ++i) {
        acceleration[i] = solved.acceleration[i];
        velocity[i] += acceleration[i] * dt;
        out.joints[i] += velocity[i] * dt;
        if (std::abs(velocity[i]) > speed + 1e-12) {
            out.failure = "SPEED_LIMIT";
            return out;
        }
        // Solver tolerance is 1e-5 rad at most; never issue it.
        if (out.joints[i] < bounds[i][0] || out.joints[i] > bounds[i][1]) {
            out.failure = "JOINT_LIMIT";
            return out;
        }
    }
    velocity_ = velocity;
    acceleration_ = acceleration;
    base_velocity_ = base_velocity;
    sway_power_ = sway_power;
    resonance_ = resonance;
    resonance_rate_ = resonance_rate;
    previous_error_ = error;
    previous_command_ = command;
    issued_command_ = out.joints;
    have_previous_error_ = true;
    out.valid = true;
    out.failure = "";
    out.position_error_m = pose.position_error_m;
    out.angle_error_rad = pose.angle_error_rad;
    return out;
}
double ArmPathProgressLimiter::Step(double desired, double dt) {
    if (!std::isfinite(desired) || desired < 0. || desired > 1. || !std::isfinite(dt) || dt <= 0. ||
        dt > .05)
        return std::numeric_limits<double>::quiet_NaN();
    const double wanted_rate = std::clamp(2. * (desired - scale_), -.5, .5);
    rate_ += std::clamp(wanted_rate - rate_, -dt, dt);
    scale_ = std::clamp(scale_ + dt * rate_, 0., 1.);
    return scale_;
}
ArmJoints ArmKinematics::PayloadGravityTorque(const mjData *data, double mass_kg) {
    if (!data || !std::isfinite(mass_kg) || mass_kg < 0. || mass_kg > 1.5)
        throw std::invalid_argument("invalid configured payload mass/state");
    ArmJoints torque{};
    if (mass_kg == 0.) return torque;
    CopyGeometryState(data);
    Set(Joints(data));
    mj_jacSite(model_, scratch_.get(), jp_.data(), nullptr, site_);
    // Counteract the configured payload gravity through the TCP Jacobian.
    // No target-body state, contact force, or live model mutation is needed.
    for (int i = 0; i < 7; ++i)
        for (int axis = 0; axis < 3; ++axis)
            torque[i] -= mass_kg * model_->opt.gravity[axis] * jp_[axis * model_->nv + dofs_[i]];
    return torque;
}
ArmJoints ArmKinematics::GravityTorque(const mjData *data) {
    CopyGeometryState(data);
    // With zero velocity the bias force is the gravity load alone.
    mju_zero(scratch_->qvel, model_->nv);
    mj_kinematics(model_, scratch_.get());
    mj_comPos(model_, scratch_.get());
    mj_comVel(model_, scratch_.get());
    mj_rne(model_, scratch_.get(), 0, scratch_->qfrc_bias);
    ArmJoints torque{};
    for (int i = 0; i < 7; ++i) torque[i] = scratch_->qfrc_bias[dofs_[i]];
    return torque;
}
ArmJoints PayloadTorqueLimiter::Step(const ArmJoints &target, double dt) {
    if (!std::isfinite(dt) || dt <= 0. || dt > .05 ||
        !std::all_of(target.begin(), target.end(), [](double x) { return std::isfinite(x); }))
        return torque_;
    for (int i = 0; i < 7; ++i)
        torque_[i] += std::clamp(std::clamp(target[i], -1., 1.) - torque_[i], -2. * dt, 2. * dt);
    return torque_;
}
bool ArmKinematics::CheckMotion(const mjData *data, const ArmJoints &from, const ArmJoints &to,
    double clearance, double *minimum, bool allow_pad_contact, bool holding_object,
    std::string *failure, CollisionTrace *trace, bool midpoint_first) {
    if (trace) *trace = CollisionTrace{};
    auto fail = [&](const char *reason) {
        if (failure) *failure = reason;
        return false;
    };
    if (failure) failure->clear();
    double delta = 0., gap = .2;
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(from[i]) || !std::isfinite(to[i])) return fail("NONFINITE_JOINT");
        delta = std::max(delta, std::abs(from[i] - to[i]));
    }
    if (delta > 6.4) return fail("JOINT_STEP_RANGE");
    const int count = std::max(1, static_cast<int>(std::ceil(delta / .008)));
    // Planner-only early rejection: same integer sample grid, different order.
    // Successful edges still visit every grid sample and both endpoints.
    // Runtime callers retain sequential prefix/failed-fraction diagnostics.
    std::vector<int> order;
    if (midpoint_first) {
        order.reserve(count + 1);
        order.push_back(0);
        order.push_back(count);
        std::vector<std::pair<int, int>> pending;
        if (count > 1) pending.emplace_back(1, count - 1);
        for (std::size_t i = 0; i < pending.size(); ++i) {
            const auto [lo, hi] = pending[i];
            const int mid = (lo + hi) / 2;
            order.push_back(mid);
            if (lo < mid) pending.emplace_back(lo, mid - 1);
            if (mid < hi) pending.emplace_back(mid + 1, hi);
        }
    }
    for (int k = 0; k <= count; ++k) {
        const int s = midpoint_first ? order[k] : k;
        ArmJoints q{};
        for (int i = 0; i < 7; ++i)
            q[i] = s == 0 ? from[i]
                        : (s == count ? to[i]
                                        : std::clamp(from[i] + (to[i] - from[i]) * s / count,
                                            std::min(from[i], to[i]), std::max(from[i], to[i])));
        CollisionTrace state_trace;
        double d = .2;
        const bool valid = CheckState(data, q, clearance, &d, allow_pad_contact, holding_object,
            failure, trace ? &state_trace : nullptr);
        if (trace) {
            trace->states += state_trace.states;
            if (std::isfinite(state_trace.table_min) &&
                (!std::isfinite(trace->table_min) || state_trace.table_min < trace->table_min))
                trace->table_min = state_trace.table_min;
            if (state_trace.held_contacts &&
                (!trace->held_contacts || state_trace.held_min < trace->held_min))
                trace->held_min = state_trace.held_min;
            trace->held_contacts += state_trace.held_contacts;
            if (!valid) trace->failed_fraction = static_cast<double>(s) / count;
        }
        gap = std::min(gap, d);
        if (minimum) *minimum = gap;
        if (!valid) return false;
    }
    return true;
}
void ArmKinematics::Set(const ArmJoints &q) {
    for (int i = 0; i < 7; ++i)
        scratch_->qpos[qpos_[i]] = q[i];
    mj_kinematics(model_, scratch_.get());
    mj_comPos(model_, scratch_.get());
}
PoseSolution ArmKinematics::Solve(const mjData *data, const std::array<double, 3> &position,
    const std::array<double, 9> &rotation, const ArmJoints &initial, bool constrained_step) {
    PoseSolution out;
    out.joints = initial;
    CopyGeometryState(data);
    const Eigen::Map<const Eigen::Vector3d> target(position.data());
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> desired(rotation.data());
    constexpr int kMaxSteps = 180;
    for (int it = 0; it <= kMaxSteps; ++it) {
        Set(out.joints);
        const Eigen::Map<const Eigen::Vector3d> current(scratch_->site_xpos + 3 * site_);
        const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> actual(
            scratch_->site_xmat + 9 * site_);
        const Eigen::AngleAxisd difference(desired * actual.transpose());
        const Eigen::Vector3d ep = target - current, er = difference.axis() * difference.angle();
        out.position_error_m = ep.norm();
        out.angle_error_rad = er.norm();
        if (!ep.allFinite() || !er.allFinite()) return out;
        if (out.position_error_m < .001 && out.angle_error_rad < .01) {
            out.valid = true;
            return out;
        }
        // The last pass only evaluates, so the errors belong to the returned joints.
        if (it == kMaxSteps) break;
        mj_jacSite(model_, scratch_.get(), jp_.data(), jr_.data(), site_);
        Eigen::Matrix<double, 6, 7> jac;
        for (int c = 0; c < 7; ++c)
            for (int r = 0; r < 3; ++r) {
                jac(r, c) = jp_[r * model_->nv + dofs_[c]];
                jac(r + 3, c) = .25 * jr_[r * model_->nv + dofs_[c]];
            }
        Eigen::Matrix<double, 6, 1> error;
        error << ep, .25 * er;
        const Eigen::Matrix<double, 6, 6> a =
            jac * jac.transpose() + .0001 * Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::Matrix<double, 7, 1> dq = jac.transpose() * a.ldlt().solve(error);
        if (constrained_step)
            for (int active = 0; active < 7; ++active) {
                bool blocked = false;
                for (int c = 0; c < 7; ++c) {
                    const double lower = model_->jnt_range[2 * joints_[c]] + .002;
                    const double upper = model_->jnt_range[2 * joints_[c] + 1] - .002;
                    if ((out.joints[c] <= lower + 1e-10 && dq[c] < 0.) ||
                        (out.joints[c] >= upper - 1e-10 && dq[c] > 0.)) {
                        jac.col(c).setZero();
                        blocked = true;
                    }
                }
                if (!blocked) break;
                // A saturated joint cannot supply its requested Cartesian
                // motion. Redistribute the residual over the remaining columns;
                // joint bounds, damping and pose tolerances still apply.
                const Eigen::Matrix<double, 6, 6> free =
                    jac * jac.transpose() + .0001 * Eigen::Matrix<double, 6, 6>::Identity();
                dq = jac.transpose() * free.ldlt().solve(error);
            }
        dq /= std::max(1., dq.cwiseAbs().maxCoeff() / .07);
        for (int c = 0; c < 7; ++c)
            out.joints[c] =
                std::clamp(out.joints[c] + dq[c], model_->jnt_range[2 * joints_[c]] + .002,
                    model_->jnt_range[2 * joints_[c] + 1] - .002);
    }
    out.valid = out.position_error_m < .003 && out.angle_error_rad < .03;
    return out;
}
double ArmKinematics::TableDistance(const mjData *data, double refine_below) const {
    double distance = .2;
    for (int arm : arm_geoms_)
        for (int table : table_geoms_) {
            if (table == object_geom_) continue;
            // AABB distance is a lower bound, not the mesh separation. When it
            // cannot prove the requested clearance, query CCD.
            // Keep the AABB lower bound for the near-parallel thin-box CCD case.
            distance =
                std::min(distance, ClearanceDistance(model_, data, arm, table, refine_below));
        }
    return distance;
}
std::array<double, 3> ArmKinematics::ClearWaypoint(
    const mjData *data, const LateralRoute &route, bool body_relative) {
    if (!body_relative || !data || route.side_path.empty()) return route.clear_position;
    auto waypoint = ToolPose(data, route.side_path.back()).position;
    // Keep the transition above the table in the fixed world frame. Only the
    // lateral/forward position is rebased from the body-relative side pose.
    waypoint[2] = route.clear_position[2];
    const int base = mj_name2id(model_, mjOBJ_BODY, "base_link");
    if (base < 0) return waypoint;
    const double yaw = std::atan2(data->xmat[9 * base + 3], data->xmat[9 * base]);
    // The side pose sits at the edge of the arm's reach once the floating base
    // has moved during SIDE_EXTEND. Bias only this empty-hand transition 5 mm
    // toward the sagittal plane. World height, object and grasp targets, and
    // the collision and IK checks do not depend on the bias.
    return InboardClearPoint(waypoint, yaw, left_, .005);
}
std::array<double, 3> ArmKinematics::InboardClearPoint(
    const std::array<double, 3> &point, double body_yaw, bool left_arm, double margin) {
    if (!std::isfinite(body_yaw) || !std::isfinite(margin) || margin <= 0. ||
        !std::all_of(point.begin(), point.end(), [](double value) { return std::isfinite(value); }))
        return point;
    const double sign = left_arm ? 1. : -1.;
    auto shifted = point;
    shifted[0] += sign * std::sin(body_yaw) * margin;
    shifted[1] -= sign * std::cos(body_yaw) * margin;
    return shifted;
}
LateralRoute ArmKinematics::PlanLateral(const mjData *data, const ArmJoints &initial,
    const ArmJoints &side, const std::array<double, 3> &clear, const std::array<double, 3> &high,
    double grasp_z, const std::array<double, 9> &rotation, double travel_clearance,
    double grasp_clearance, const RouteConnector &connector) {
    LateralRoute route;
    if (!connector) {
        route.failure = "INVALID_REQUEST";
        return route;
    }
    route.rotation = rotation;
    auto record = [&](const PoseSolution &solution) {
        route.position_error_m = solution.position_error_m;
        route.angle_error_rad = solution.angle_error_rad;
    };
    const auto top = Solve(data, high, rotation, initial);
    record(top);
    if (!top.valid) {
        route.failure = "HIGH_IK";
        return route;
    }
    auto bottom_position = high;
    bottom_position[2] = grasp_z;
    const auto bottom = Solve(data, bottom_position, rotation, top.joints);
    record(bottom);
    if (!bottom.valid) {
        route.failure = "GRASP_IK";
        return route;
    }
    const auto outboard = Solve(data, clear, rotation, top.joints);
    record(outboard);
    if (!outboard.valid) {
        route.failure = "OUTBOARD_IK";
        return route;
    }
    double gap = 0.;
    int segment_index = 0;
    for (const auto &segment : std::array<std::pair<ArmJoints, ArmJoints>, 2>{
            {{side, outboard.joints}, {outboard.joints, top.joints}}}) {
        auto *path = segment_index++ == 0 ? &route.clear_path : &route.high_path;
        if (!connector(segment.first, segment.second, travel_clearance, false, &gap, path)) {
            route.minimum_distance = gap;
            route.failure = "TRAVEL_PATH";
            return route;
        }
        route.minimum_distance = std::min(route.minimum_distance, gap);
    }
    if (!connector(top.joints, bottom.joints, grasp_clearance, true, &gap, &route.grasp_path)) {
        route.minimum_distance = gap;
        route.failure = "DESCENT_PATH";
        return route;
    }
    route.minimum_distance = std::min(route.minimum_distance, gap);
    route.clear = outboard.joints;
    route.high = top.joints;
    route.grasp = bottom.joints;
    route.valid = true;
    return route;
}
LateralRoute ArmKinematics::PlanCompactTabletop(const mjData *data, const ArmJoints &initial,
    const std::array<double, 3> &high, double grasp_z, double lift_z, double travel_clearance,
    double grasp_clearance, const RouteConnector &connector, const ArmJoints *command_start) {
    LateralRoute last;
    last.failure = "NO_COMPACT_ROUTE";
    if (!data || !connector ||
        !std::all_of(high.begin(), high.end(), [](double v) { return std::isfinite(v); }) ||
        !std::isfinite(grasp_z) || !std::isfinite(lift_z) || lift_z <= grasp_z ||
        !(travel_clearance > 0.) || !(grasp_clearance > 0.))
        return last;
    const double sign = left_ ? 1. : -1.;
    struct Candidate {
        ArmJoints side;
        std::array<double, 3> clear;
        double score;
    };
    std::vector<Candidate> candidates;
    // The elbow's model zero is already a bent arm. Keeping it near zero
    // raises a folded arm instead of unfolding the TCP 90 cm sideways.
    for (double roll : {1.0, 1.15, 1.3, 1.45, 1.6})
        for (double elbow : {0., .2, .4, .6}) {
            ArmJoints side = {.15, sign * roll, 0., elbow, 0., 0., 0.};
            const auto pose = ToolPose(data, side);
            const double lateral = sign * (pose.position[1] - data->qpos[1]);
            if (pose.position[2] < high[2] || lateral > .68 || lateral < .30) continue;
            double gap = 0.;
            if (!CheckState(data, side, travel_clearance, &gap)) continue;
            auto clear = pose.position;
            clear[2] = high[2];
            candidates.push_back({side, clear, lateral + .15 * roll});
        }
    std::sort(candidates.begin(), candidates.end(),
        [](const auto &a, const auto &b) { return a.score < b.score; });
    for (const auto &candidate : candidates) {
        double gap = 0.;
        JointPath side_path;
        // The caller validates the measured-to-command bridge. Replay starts
        // at the last issued target, without a stop/reversal through lagging
        // measured joints before the actual side raise.
        if (!connector(command_start ? *command_start : Joints(data), candidate.side,
                travel_clearance, false, &gap, &side_path))
            continue;
        // Equivalent two-finger grasp with the closing axis unflipped. A
        // tilted approach is needed at the measured SONIC standing height.
        for (double tilt : {60., 45., 30.}) {
            const double angle = tilt * std::acos(-1.) / 180., c = std::cos(angle),
                        s = std::sin(angle);
            const std::array<double, 9> rotation = {-c, 0., s, 0., 1., 0., -s, 0., -c};
            last = PlanLateral(data, initial, candidate.side, candidate.clear, high, grasp_z,
                rotation, travel_clearance, grasp_clearance, connector);
            last.candidate_index = static_cast<int>(tilt);
            if (!last.valid) continue;
            last.valid = false;
            // Reject gratuitous roll/twist even if IK and collision succeed.
            bool compact = true;
            for (const auto &q : {last.clear, last.high, last.grasp})
                compact = compact && std::abs(q[4]) < 1.6 && std::abs(q[2]) < 1.6;
            if (!compact) {
                last.failure = "POSTURE_TWIST";
                continue;
            }
            auto lift_position = high;
            lift_position[2] = lift_z;
            const auto lift = Solve(data, lift_position, rotation, last.grasp);
            if (!lift.valid) {
                last.failure = "LIFT_IK";
                continue;
            }
            if (!connector(last.grasp, lift.joints, grasp_clearance, true, &gap, &last.lift_path) ||
                !connector(
                    lift.joints, last.high, grasp_clearance, true, &gap, &last.retreat_path)) {
                last.failure = "LIFT_OR_RETREAT_PATH";
                continue;
            }
            last.lift = lift.joints;
            last.side_path = side_path;
            last.clear_position = candidate.clear;
            last.valid = true;
            return last;
        }
    }
    return last;
}
std::array<double, 3> ObjectToTcpTarget(const std::array<double, 3> &object,
    const std::array<double, 3> &offset, const std::array<double, 9> &rotation) {
    auto p = object;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            p[i] -= rotation[3 * i + j] * offset[j];
    return p;
}
PlacementRoute ArmKinematics::PlanPlacement(const mjData *data, const ArmJoints &start,
    const std::array<double, 3> &object, const std::array<double, 3> &offset,
    const std::array<double, 9> &pickup, double transit_z, double clearance,
    const RouteConnector &connector) {
    PlacementRoute best;
    const auto finite = [](const auto &v) {
        return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
    };
    if (!data || !connector || !finite(object) || !finite(offset) || !finite(pickup) ||
        !std::isfinite(transit_z) || !std::isfinite(clearance) || clearance <= 0.)
        return best;
    // World-Z yaw preserves the carried object's upright/support height.
    // All candidates remain inside the 0.12 rad pose corridor.
    // Prefer the outboard candidate, which leaves the elbow more headroom.
    // Return the first complete route, since ranking further candidates can
    // exhaust the planning budget after a success.
    for (double degrees : {5., 0., -5.}) {
        PlacementRoute candidate;
        candidate.yaw_rad = (left_ ? 1. : -1.) * degrees * std::acos(-1.) / 180.;
        const double c = std::cos(candidate.yaw_rad), s = std::sin(candidate.yaw_rad);
        for (int j = 0; j < 3; ++j) {
            candidate.rotation[j] = c * pickup[j] - s * pickup[3 + j];
            candidate.rotation[3 + j] = s * pickup[j] + c * pickup[3 + j];
            candidate.rotation[6 + j] = pickup[6 + j];
        }
        candidate.release = ObjectToTcpTarget(object, offset, candidate.rotation);
        candidate.high = candidate.release;
        candidate.high[2] = transit_z;
        if (transit_z <= candidate.release[2]) continue;
        const auto high = Solve(data, candidate.high, candidate.rotation, start);
        if (!high.valid) continue;
        const auto low = Solve(data, candidate.release, candidate.rotation, high.joints);
        if (!low.valid) continue;
        double gap = 0.;
        JointPath descent, retreat;
        if (!connector(start, high.joints, clearance, true, &gap, &candidate.path) ||
            !connector(high.joints, low.joints, clearance, true, &gap, &descent) ||
            !connector(low.joints, high.joints, clearance, true, &gap, &retreat))
            continue;
        candidate.valid = true;
        candidate.failure.clear();
        return candidate;
    }
    return best;
}
double ArmKinematics::LowestGripperZ(const mjData *data) const {
    double lowest = std::numeric_limits<double>::infinity();
    for (int g : gripper_geoms_) {
        const auto *r = data->geom_xmat + 9 * g;
        double extent = model_->geom_rbound[g];
        if (model_->geom_type[g] == mjGEOM_BOX) {
            extent = 0.;
            for (int c = 0; c < 3; ++c)
                extent += std::abs(r[6 + c]) * model_->geom_size[3 * g + c];
        }
        lowest = std::min(lowest, data->geom_xpos[3 * g + 2] - extent);
    }
    return lowest;
}
}  // namespace visual_grasp
