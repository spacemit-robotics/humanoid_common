/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file latent.cpp
 * @brief 隐变量参考的 v1 编解码，字段与原 action_chunk 兼容
 */

#include "latent.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

namespace motion_reference {
namespace {

const auto &schema = Register<Latent>(true);

int Count(const nlohmann::json &header, const char *key, int min, int max) {
    const auto &value = header.at(key);
    if (!value.is_number_integer() || value < min || value > max)
        throw std::runtime_error(std::string("invalid latent field: ") + key);
    return value.get<int>();
}

}  // namespace

std::string Latent::Validate() const {
    if (space.empty() || !std::isfinite(fps) || fps <= 0 || dim <= 0 ||
        !RowCount() || values.size() % dim || aux_dim < 0 ||
        (aux_dim == 0 ? !aux_target_pos.empty() :
            aux_target_pos.size() % aux_dim || aux_target_pos.size() / aux_dim != RowCount()) ||
        !std::isfinite(RowCount() / fps)) return "invalid latent shape, space or frame rate";
    auto finite = [](float x) { return std::isfinite(x); };
    if (!std::all_of(values.begin(), values.end(), finite) ||
        !std::all_of(aux_target_pos.begin(), aux_target_pos.end(), finite)) return "non-finite latent values";
    return {};
}

void Latent::Encode(nlohmann::json &metadata, Bytes &payload) const {
    // Wire limits do not constrain in-process planners. Each tracker checks its own buffer.
    if (dim > kMaxDim || aux_dim > kMaxAux || RowCount() > kMaxRows)
        throw std::runtime_error("latent exceeds wire limits");
    metadata = {{"fps", fps}, {"rows", RowCount()}, {"latent_dim", dim}, {"latent_space", space},
        {"aux_dim", aux_dim}};
    payload.resize((values.size() + aux_target_pos.size()) * sizeof(float));
    const auto n = values.size() * sizeof(float);
    std::memcpy(payload.data(), values.data(), n);
    if (aux_dim) std::memcpy(payload.data() + n, aux_target_pos.data(), aux_target_pos.size() * sizeof(float));
}

Latent Latent::Decode(const nlohmann::json &meta, const unsigned char *data, std::size_t size) {
    Latent result;
    result.space = meta.at("latent_space").get<std::string>();
    result.fps = meta.at("fps").get<double>();
    result.dim = Count(meta, "latent_dim", 1, kMaxDim);
    result.aux_dim = Count(meta, "aux_dim", 0, kMaxAux);
    const std::size_t rows = Count(meta, "rows", 1, kMaxRows);
    if (size != rows * (result.dim + result.aux_dim) * sizeof(float))
        throw std::runtime_error("latent payload size mismatch");
    result.values.resize(rows * result.dim);
    result.aux_target_pos.resize(rows * result.aux_dim);
    const auto n = result.values.size() * sizeof(float);
    std::memcpy(result.values.data(), data, n);
    if (result.aux_dim) std::memcpy(result.aux_target_pos.data(), data + n, size - n);
    return result;
}

}  // namespace motion_reference
