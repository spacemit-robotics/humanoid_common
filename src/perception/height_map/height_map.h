/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file height_map.h
 * @brief Geometry and wire codec for a local elevation grid in metres.
 */
#ifndef HEIGHT_MAP_H
#define HEIGHT_MAP_H
#include "frame_stream.h"

namespace perception::height_map {
// Row-major grid: rows advance along +X, columns along +Y. Origin is the
// centre of cell (0,0) in frame_id. Values are +Z elevations in metres; NaN = unknown.
struct Geometry {
    std::string frame_id;
    size_t rows, cols;
    double resolution_m, origin_x_m, origin_y_m;
};
// Optional simulation viewer diagnostics: row/column bounds of two sampled patches.
class RegionPublisher {
public:
    explicit RegionPublisher(const std::string &endpoint);
    ~RegionPublisher();
    RegionPublisher(const RegionPublisher &) = delete;
    RegionPublisher &operator=(const RegionPublisher &) = delete;
    void Send(const FrameStamp &stamp, const std::vector<float> &bounds) const;
private:
    void *context_ = nullptr, *socket_ = nullptr;
};
size_t Cells(const Geometry &geometry);
Packet Encode(const Frame &frame, const Geometry &geometry);
Frame Decode(const void *data, size_t size, const Geometry &expected);
}  // namespace perception::height_map
#endif  // HEIGHT_MAP_H
