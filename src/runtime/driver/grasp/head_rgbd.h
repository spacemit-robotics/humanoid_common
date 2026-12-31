/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file head_rgbd.h
 * @brief 用头部 RGB-D 图像定位方块和托盘
 */

#ifndef HEAD_RGBD_H
#define HEAD_RGBD_H

#include "sorting_task.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <utility>
namespace visual_grasp {
// Encoder-derived world points only. Interpolate within measured brackets;
// do not extrapolate a moving tool into a camera's past or future.
class RgbdPointHistory {
public:
    bool Observe(double time, const std::array<double, 3> &point);
    bool At(double time, double max_gap_s, std::array<double, 3> *point) const;

private:
    std::deque<std::pair<double, std::array<double, 3>>> samples_;
};
// Aligned optical-Z metres, top-down, tightly packed depth. The adapter must
// preserve missing/occluded depth as 0/NaN, never interpolate across surfaces.
struct RgbdView {
    RgbView rgb;
    const float *depth = nullptr;
    std::size_t depth_size = 0;
    std::uint64_t rgb_sequence = 0, depth_sequence = 0;
    double rgb_time = 0., depth_time = 0.;
    double min_depth_m = .6, max_depth_m = 6.;
};
struct RgbdObservation {
    bool valid = false;
    bool partial = false;
    double yaw_rad = 0.;
    double mean_surface_residual_m = 0.;
    std::array<double, 3> top{}, center{};
    int valid_depth_pixels = 0;
    double fit_error_px = 0., top_spread_m = 0.;
};
// Known upright cube benchmark only. Top height comes from depth, not table
// truth. Reject clipped silhouettes, insufficient depth and mixed surfaces.
RgbdObservation ObserveRgbdCube(const RgbdView &, const CameraCalibration &,
    const PixelObservation &, Color, double edge, double now, double max_age);
// Current visible depth must agree with the predicted cube's frontmost
// surfaces. This corroborates (does not re-localize) a previously acquired
// pose; hidden axes remain prior-derived and are explicitly marked partial.
// Re-estimates only the square's nuisance yaw from current surface evidence;
// the prior center is immutable. Acquisition's box-fit yaw is not unique.
RgbdObservation CorroborateRgbdCube(const RgbdView &, const CameraCalibration &, Color, double edge,
    const std::array<double, 3> &center, double yaw, double now, double max_age);
bool ObserveRgbdRegion(const RgbdView &, const CameraCalibration &, const PixelObservation &, Color,
    double plane_z, double now, double max_age, std::array<double, 3> *center);
}  // namespace visual_grasp
#endif
