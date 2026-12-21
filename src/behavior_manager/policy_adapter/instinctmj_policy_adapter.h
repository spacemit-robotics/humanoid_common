/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file instinctmj_policy_adapter.h
 * @brief InstinctMJ perceptive policy factory.
 */

#ifndef INSTINCTMJ_POLICY_ADAPTER_H
#define INSTINCTMJ_POLICY_ADAPTER_H

#include "policy_adapter.h"
namespace behavior_manager::policy_adapter {
std::unique_ptr<PolicyAdapter> CreateInstinctMJPolicyAdapter(const Config &,
    const rl_policy::PolicyExecutorConfig &);
}

#endif // INSTINCTMJ_POLICY_ADAPTER_H
