/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file bfm_reference_encoder.cpp
 * @brief Assemble BFM-Zero reference proprioception and heading-relative body features.
 */
#include "bfm_reference_encoder.h"

#include <cnpy.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

#include "reference_encoder.h"

namespace behavior_manager {
namespace policy_adapter {
namespace {
using Vec = Eigen::Vector3f;
using Quat = Eigen::Quaternionf;
using Trajectory = motion_planner::ReferenceTrajectory;

struct Link {
    int parent;
    Vec offset;
    Quat rotation;
    Vec axis;
};

struct Pose {
    Vec position;
    Quat rotation;
};

std::vector<Link> LoadLinks(const std::string &path, size_t joints) {
    const auto a = cnpy::npy_load(path);
    // A row is [parent, xyz, quaternion (wxyz), hinge axis]. The root is implicit.
    constexpr size_t kColumns = 11;
    if (a.shape.size() != 2 || a.shape[1] != kColumns || a.shape[0] < joints ||
        a.shape[0] > 1024 || a.word_size != sizeof(float) || a.fortran_order)
        throw std::invalid_argument("Invalid BFM skeleton dimensions");
    std::vector<Link> links;
    for (size_t i = 0; i < a.shape[0]; ++i) {
        const float *row = a.data<float>() + i * kColumns;
        if (!Eigen::Map<const Eigen::VectorXf>(row, kColumns).allFinite() ||
            row[0] < 0 || row[0] > i || std::floor(row[0]) != row[0])
            throw std::invalid_argument("Invalid BFM skeleton link");
        Link link{static_cast<int>(row[0]), Eigen::Map<const Vec>(row + 1),
            Quat(row[4], row[5], row[6], row[7]), Eigen::Map<const Vec>(row + 8)};
        if (std::abs(link.rotation.norm() - 1) > .001F ||
            std::abs(link.axis.norm() - (i < joints ? 1.F : 0.F)) > .001F)
            throw std::invalid_argument("Invalid BFM link rotation or axis");
        links.push_back(link);
    }
    return links;
}
}  // namespace

struct BfmReferenceEncoder::Impl {
    const std::vector<double> neutral;
    const float position_scale, velocity_scale, gyro_scale;
    const int frames;
    const double fps;
    const std::vector<Link> links;
    std::vector<Pose> last, next;
    std::vector<float> inputs;
    std::unique_ptr<ReferenceEncoder> encoder;

    Impl(const Config &cfg, const rl_policy::PolicyExecutorConfig &policy)
        : neutral(policy.rl_default_pos), position_scale(policy.dof_pos_scale),
            velocity_scale(policy.dof_vel_scale), gyro_scale(policy.ang_vel_scale),
            frames(cfg.bfm_zero.frames), fps(cfg.motion_fps),
            links(LoadLinks(cfg.bfm_zero.skeleton, neutral.size())), last(links.size() + 1), next(last.size()) {
        const int window = cfg.bfm_zero.window;
        auto model = cfg.encoder;
        if (frames < 1 || frames > 1024 || window < 1 || window > frames ||
            model.latent_dim <= 0 || model.latent_dim > 65536 || !policy.dof_pos_subtract_default ||
            model.latent_dim != policy.custom_array_dims.at(cfg.bfm_zero.latent_term))
            throw std::invalid_argument("Invalid BFM encoder configuration");
        // State: q, dq, gravity, angular velocity. Privileged: height, non-root
        // positions, two rotation columns per body, linear and angular velocity.
        const size_t width = 2 * neutral.size() + 6 + 1 + 3 * links.size() + 12 * last.size();
        inputs.resize(frames * width);
        model.latent_dim *= frames - window + 1;
        encoder = std::make_unique<ReferenceEncoder>(model, inputs.size(), "reference", "z", "BFM-Zero encoder");
    }

    void Forward(const Trajectory &traj, int frame) {
        const float *root = traj.root_quat.data() + frame * 4;
        next[0] = {Eigen::Map<const Vec>(traj.root_pos.data() + frame * 3),
            Quat(root[0], root[1], root[2], root[3]).normalized()};
        for (size_t i = 0; i < links.size(); ++i) {
            const auto &link = links[i];
            const auto &parent = next[link.parent];
            auto &pose = next[i + 1];
            pose.position = parent.position + parent.rotation * link.offset;
            pose.rotation = parent.rotation * link.rotation;
            if (i < neutral.size()) {
                pose.rotation = pose.rotation * Eigen::AngleAxisf(
                    traj.joint_pos[frame * neutral.size() + i], link.axis);
            }
        }
    }

    std::vector<float> Encode(const Trajectory &traj) {
        const size_t count = traj.FrameCount();
        if (traj.num_dof != static_cast<int>(neutral.size()) || count <= static_cast<size_t>(frames) ||
            traj.root_pos.size() != count * 3 || traj.root_quat.size() != count * 4 ||
            !std::isfinite(traj.fps) || traj.fps <= 0 || std::abs(traj.fps - fps) > 1e-5)
            throw std::invalid_argument("BFM reference rate, joint count or horizon mismatch");
        float *out = inputs.data();
        const auto append = [&out](const Vec &value) {
            std::copy_n(value.data(), 3, out);
            out += 3;
        };
        // The checkpoint predicts from the next pose. Frame zero supplies the
        // first velocity difference, even when the planner replaces a clip.
        Forward(traj, 0);
        for (int f = 1; f <= frames; ++f) {
            last.swap(next);
            Forward(traj, f);
            const auto &root = next.front();
            const Vec forward = root.rotation * Vec::UnitX();
            const Quat heading(Eigen::AngleAxisf(-std::atan2(forward.y(), forward.x()), Vec::UnitZ()));
            const auto angular = [&](size_t i) -> Vec {
                const Eigen::AngleAxisf delta(next[i].rotation * last[i].rotation.conjugate());
                return delta.axis() * (delta.angle() * fps);
            };
            const float *q = traj.joint_pos.data() + f * neutral.size();
            const float *previous = q - neutral.size();
            for (size_t i = 0; i < neutral.size(); ++i) *out++ = (q[i] - neutral[i]) * position_scale;
            for (size_t i = 0; i < neutral.size(); ++i) *out++ = (q[i] - previous[i]) * fps * velocity_scale;
            append(root.rotation.conjugate() * -Vec::UnitZ());
            append((root.rotation.conjugate() * angular(0)) * gyro_scale);
            *out++ = root.position.z();
            for (size_t i = 1; i < next.size(); ++i) append(heading * (next[i].position - root.position));
            for (const auto &pose : next) {
                const Quat rotation = heading * pose.rotation;
                append(rotation * Vec::UnitX());
                append(rotation * Vec::UnitZ());
            }
            for (size_t i = 0; i < next.size(); ++i)
                append((heading * (next[i].position - last[i].position)) * fps);
            for (size_t i = 0; i < next.size(); ++i) append(heading * angular(i));
        }
        encoder->Encode(inputs);
        return encoder->Latent();
    }
};

BfmReferenceEncoder::BfmReferenceEncoder(const Config &config, const rl_policy::PolicyExecutorConfig &policy)
    : impl_(std::make_unique<Impl>(config, policy)) {}

BfmReferenceEncoder::~BfmReferenceEncoder() = default;

std::vector<float> BfmReferenceEncoder::Encode(const motion_planner::ReferenceTrajectory &trajectory) {
    return impl_->Encode(trajectory);
}

}  // namespace policy_adapter
}  // namespace behavior_manager
