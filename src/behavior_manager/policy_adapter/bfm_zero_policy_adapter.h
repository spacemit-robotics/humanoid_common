/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file bfm_zero_policy_adapter.h
 * @brief BFM-Zero state and latent protocol.
 */
#ifndef BFM_ZERO_POLICY_ADAPTER_H
#define BFM_ZERO_POLICY_ADAPTER_H
#include <memory>
#include "policy_adapter.h"

namespace behavior_manager {
namespace policy_adapter {
std::unique_ptr<PolicyAdapter> CreateBfmZeroAdapter(const Config &config,
    const rl_policy::PolicyExecutorConfig &policy);
}  // namespace policy_adapter
}  // namespace behavior_manager

#endif  // BFM_ZERO_POLICY_ADAPTER_H
