/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file latent.h
 * @brief 逐行隐变量和同步的附属关节指令
 */

#ifndef LATENT_H
#define LATENT_H

#include <cstddef>
#include <string>
#include <vector>

#include "reference.h"

namespace motion_reference {

struct Latent {
    static constexpr const char *kType = "latent/v1";
    static constexpr int kMaxRows = 1024;
    static constexpr int kMaxDim = 1024;
    static constexpr int kMaxAux = 32;
    std::string space;
    int dim = 0;
    double fps = 50.0;
    std::vector<float> values;
    int aux_dim = 0;
    std::vector<float> aux_target_pos;

    std::size_t RowCount() const { return dim > 0 ? values.size() / dim : 0; }
    Timing Schedule() const {
        const auto rows = RowCount();
        return {rows > 1 ? (rows - 1) / fps : 0, rows / fps, rows};
    }
    std::string Validate() const;
    void Encode(nlohmann::json &metadata, Bytes &payload) const;
    static Latent Decode(const nlohmann::json &metadata, const unsigned char *data, std::size_t size);
};

}  // namespace motion_reference

#endif  // LATENT_H
