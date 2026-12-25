/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file registry.cpp
 * @brief 按名称登记策略配置解析器和构造函数
 */

#include "policy_adapter.h"

#include <map>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace behavior_manager {
namespace policy_adapter {
namespace {

struct Registry {
    std::mutex mutex;
    std::map<std::string, AdapterType> adapters;
};

Registry &Adapters() {
    static Registry registry;
    return registry;
}

}  // namespace

void RegisterAdapter(const std::string &name, AdapterType type) {
    auto &registry = Adapters();
    std::lock_guard<std::mutex> lock(registry.mutex);
    if (!type.create || name.empty() || !registry.adapters.emplace(name, std::move(type)).second)
        throw std::invalid_argument("duplicate or invalid policy adapter: " + name);
}

const AdapterType *FindAdapter(const std::string &name) {
    auto &registry = Adapters();
    std::lock_guard<std::mutex> lock(registry.mutex);
    const auto found = registry.adapters.find(name);
    return found == registry.adapters.end() ? nullptr : &found->second;
}

}  // namespace policy_adapter
}  // namespace behavior_manager
