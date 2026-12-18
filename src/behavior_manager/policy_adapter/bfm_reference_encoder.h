/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file bfm_reference_encoder.h
 * @brief Convert a planned robot trajectory to a batch of BFM-Zero tracking latents.
 */
#ifndef BFM_REFERENCE_ENCODER_H
#define BFM_REFERENCE_ENCODER_H

#include <memory>
#include <vector>

#include "policy_adapter.h"

namespace behavior_manager {
namespace policy_adapter {

// Constructed and used only by the planner worker. The returned clip contains
// one smoothed latent per control step, starting at trajectory.start_time_s.
class BfmReferenceEncoder {
public:
    BfmReferenceEncoder(const Config &config, const rl_policy::PolicyExecutorConfig &policy);
    ~BfmReferenceEncoder();
    std::vector<float> Encode(const motion_planner::ReferenceTrajectory &trajectory);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace policy_adapter
}  // namespace behavior_manager
#endif  // BFM_REFERENCE_ENCODER_H
