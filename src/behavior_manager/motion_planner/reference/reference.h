/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file reference.h
 * @brief 有版本的运动参考。只在后台线程注册、解析和编解码。
 */

#ifndef REFERENCE_H
#define REFERENCE_H

#include <nlohmann/json_fwd.hpp>

#include <any>
#include <cstddef>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <utility>
#include <vector>

namespace motion_reference {

// Optional, schema-specific constraints shared before the first prediction.
using Parameters = std::map<std::string, std::string>;

using Bytes = std::vector<unsigned char>;

// Times are relative to observation_time. Persistent targets have no final sample.
// Freshness at delivery is still bounded independently by the planner's max_latency.
struct Timing {
    double duration = std::numeric_limits<double>::infinity();
    double max_age = std::numeric_limits<double>::infinity();
    std::size_t samples = 1;
};

class Reference;
struct Schema {
    std::string id;
    std::type_index value_type;
    std::string (*validate)(const std::any &);
    Timing (*timing)(const std::any &);
    void (*encode)(const std::any &, nlohmann::json &, Bytes &);
    Reference (*decode)(const nlohmann::json &, const unsigned char *, std::size_t);
};

const Schema &RegisterSchema(Schema schema, bool legacy);
const Schema &Lookup(const std::string &id);
const Schema &LegacySchema();

template <class T>
const Schema &Lookup() {
    static const auto &schema = Lookup(T::kType);
    if (schema.value_type != typeid(T))
        throw std::invalid_argument("reference value type mismatch: " + schema.id);
    return schema;
}

// A schema and its C++ value are always constructed together. Only typed access
// is exposed to producers and receivers. No registry calls on the control thread.
class Reference {
public:
    template <class T>
    static Reference Make(T value) {
        Reference ref;
        ref.schema_ = &Lookup<T>();
        ref.payload_ = std::move(value);
        return ref;
    }

    bool Empty() const { return !schema_; }
    const Schema *Type() const { return schema_; }
    template <class T> const T &Get() const { return std::any_cast<const T &>(payload_); }
    template <class T> T &Get() { return std::any_cast<T &>(payload_); }

    std::string Validate() const;
    Timing Schedule() const { return schema_->timing(payload_); }
    void Encode(nlohmann::json &metadata, Bytes &payload) const {
        schema_->encode(payload_, metadata, payload);
    }

    double start_time_s = 0;  // Set locally by the planner in RL time.

private:
    const Schema *schema_ = nullptr;
    std::any payload_;
};

// T owns the payload format and validity semantics. The identifier includes its
// version. Only the original wire format may omit the identifier on receive.
template <class T>
const Schema &Register(bool legacy = false) {
    return RegisterSchema({
        T::kType, typeid(T),
        [](const std::any &v) { return std::any_cast<const T &>(v).Validate(); },
        [](const std::any &v) { return std::any_cast<const T &>(v).Schedule(); },
        [](const std::any &v, nlohmann::json &meta, Bytes &out) { std::any_cast<const T &>(v).Encode(meta, out); },
        [](const nlohmann::json &meta, const unsigned char *data, std::size_t size) {
            return Reference::Make(T::Decode(meta, data, size));
        },
    }, legacy);
}

}  // namespace motion_reference

#endif  // REFERENCE_H
