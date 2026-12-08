/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file body_velocity.h
 * @brief XYZ linear velocity at the named frame's origin, expressed in its local axes.
 */
#ifndef BODY_VELOCITY_H
#define BODY_VELOCITY_H
#include "frame_stream.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace perception {
inline nlohmann::json BodyVelocityHeader(const std::string &body) {
    if (body.empty()) throw std::invalid_argument("empty velocity frame");
    return {{"version", 1}, {"profile", "body-linear-velocity-v1"}, {"frame", body},
        {"unit", "m/s"}, {"dtype", "float32le"}};
}
inline Frame DecodeBodyVelocity(const void *data, size_t size, const std::string &body) {
    const auto expected = BodyVelocityHeader(body);
    auto frame = DecodeFrame(data, size, 3, [&](const auto &header) {
        for (const auto &entry : expected.items())
            if (header.at(entry.key()) != entry.value()) throw std::runtime_error("body velocity frame mismatch");
    });
    if (!std::all_of(frame.values.begin(), frame.values.end(), [](float v) { return std::isfinite(v); }))
        throw std::runtime_error("non-finite body velocity");
    return frame;
}
}  // namespace perception
#endif  // BODY_VELOCITY_H
