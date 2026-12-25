/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file registry.cpp
 * @brief 运动参考类型登记和公共时间约束
 */

#include "reference.h"

#include <cmath>
#include <map>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace motion_reference {
namespace {

struct Registry {
    std::mutex mutex;
    std::map<std::string, Schema> types;
    const Schema *legacy = nullptr;
};

Registry &Schemas() {
    static Registry registry;
    return registry;
}

}  // namespace

const Schema &RegisterSchema(Schema schema, bool legacy) {
    auto &registry = Schemas();
    std::lock_guard<std::mutex> lock(registry.mutex);
    const auto id = schema.id;
    if (id.empty() || !schema.validate || !schema.timing || !schema.encode || !schema.decode ||
        (legacy && registry.legacy)) throw std::invalid_argument("invalid reference schema: " + id);
    const auto result = registry.types.emplace(id, std::move(schema));
    if (!result.second) throw std::invalid_argument("duplicate reference schema: " + id);
    if (legacy) registry.legacy = &result.first->second;
    return result.first->second;
}

const Schema &Lookup(const std::string &id) {
    auto &registry = Schemas();
    std::lock_guard<std::mutex> lock(registry.mutex);
    const auto found = registry.types.find(id);
    if (found == registry.types.end()) throw std::invalid_argument("unknown reference schema: " + id);
    return found->second;
}

const Schema &LegacySchema() {
    auto &registry = Schemas();
    std::lock_guard<std::mutex> lock(registry.mutex);
    if (!registry.legacy) throw std::logic_error("missing legacy reference schema");
    return *registry.legacy;
}

std::string Reference::Validate() const {
    if (!schema_ || !payload_.has_value() || !std::isfinite(start_time_s)) return "invalid reference";
    const auto error = schema_->validate(payload_);
    if (!error.empty()) return error;
    const auto timing = Schedule();
    if (!(timing.duration >= 0) || !(timing.max_age > 0) || !timing.samples) return "invalid reference timing";
    return {};
}

}  // namespace motion_reference
