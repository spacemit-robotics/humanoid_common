/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file height_map.cpp
 * @brief A sensor-independent float elevation grid, with explicit coordinates.
 */
#include "height_map.h"
#include <algorithm>
#include <zmq.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace perception::height_map {
RegionPublisher::RegionPublisher(const std::string &endpoint) : context_(zmq_ctx_new()) {
    socket_ = context_ ? zmq_socket(context_, ZMQ_PUSH) : nullptr;
    const int zero = 0, one = 1;
    if (!socket_ || zmq_setsockopt(socket_, ZMQ_LINGER, &zero, sizeof(zero)) ||
        zmq_setsockopt(socket_, ZMQ_SNDHWM, &one, sizeof(one)) || zmq_connect(socket_, endpoint.c_str())) {
        if (socket_) zmq_close(socket_);
        if (context_) zmq_ctx_term(context_);
        throw std::runtime_error("cannot open simulation region publisher");
    }
}
RegionPublisher::~RegionPublisher() {
    zmq_close(socket_);
    zmq_ctx_term(context_);
}
void RegionPublisher::Send(const FrameStamp &stamp, const std::vector<float> &bounds) const {
    if (stamp.session.empty() || bounds.size() != 8) return;
    const auto msg = EncodeFrame({stamp, bounds}, {{"profile", "grid-regions-v1"}}, 8);
    zmq_send(socket_, msg.data(), msg.size(), ZMQ_DONTWAIT);
}
size_t Cells(const Geometry &g) {
    if (!g.rows || !g.cols || g.cols > std::numeric_limits<size_t>::max() / sizeof(float) / g.rows ||
        g.frame_id.empty() || !std::isfinite(g.resolution_m) || g.resolution_m <= 0 ||
        !std::isfinite(g.origin_x_m) || !std::isfinite(g.origin_y_m))
        throw std::invalid_argument("invalid height map geometry");
    return g.rows * g.cols;
}

namespace {
nlohmann::json Header(const Geometry &g) {
    return {{"version", 1}, {"profile", "height-map-v1"}, {"dtype", "float32le"}, {"unit", "m"},
        {"frame", g.frame_id}, {"rows", g.rows}, {"cols", g.cols}, {"resolution_m", g.resolution_m},
        {"origin_x_m", g.origin_x_m}, {"origin_y_m", g.origin_y_m}};
}

void CheckValues(const Frame &f) {
    if (std::any_of(f.values.begin(), f.values.end(), [](float v) { return std::isinf(v); }))
        throw std::runtime_error("infinite height map elevation");
}
}  // namespace

Packet Encode(const Frame &f, const Geometry &g) {
    CheckValues(f);
    return EncodeFrame(f, Header(g), Cells(g));
}

Frame Decode(const void *data, size_t size, const Geometry &g) {
    auto frame = DecodeFrame(data, size, Cells(g), [&g](const nlohmann::json &h) {
        const auto expected = Header(g);
        for (const auto &field : expected.items()) {
            const auto &actual = h.at(field.key());
            // Grid metadata may originate in a float32 ROS message.
            if (field.value().is_number_float() && actual.is_number() &&
                std::abs(actual.get<double>() - field.value().get<double>()) <= 1e-7) continue;
            if (actual != field.value()) throw std::runtime_error("height map geometry/profile mismatch");
        }
    });
    CheckValues(frame);
    return frame;
}
}  // namespace perception::height_map
