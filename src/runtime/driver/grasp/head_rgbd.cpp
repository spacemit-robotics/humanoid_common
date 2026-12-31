/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file head_rgbd.cpp
 * @brief 用头部 RGB-D 图像定位方块和托盘
 */

#include "head_rgbd.h"
#include <algorithm>
#include <cmath>
#include <limits>
namespace visual_grasp {
bool RgbdPointHistory::Observe(double time, const std::array<double, 3> &point) {
    if (!std::isfinite(time) || time < 0. ||
        !std::all_of(point.begin(), point.end(), [](double x) { return std::isfinite(x); }) ||
        (!samples_.empty() && time <= samples_.back().first))
        return false;
    samples_.push_back({time, point});
    if (samples_.size() > 64) samples_.pop_front();
    return true;
}
bool RgbdPointHistory::At(double time, double max_gap, std::array<double, 3> *point) const {
    if (!point || !std::isfinite(time) || !std::isfinite(max_gap) || max_gap <= 0. ||
        samples_.empty() || time < samples_.front().first || time > samples_.back().first)
        return false;
    for (std::size_t i = 0; i < samples_.size(); ++i) {
        if (time == samples_[i].first) {
            *point = samples_[i].second;
            return true;
        }
        if (samples_[i].first < time) continue;
        const auto &a = samples_[i - 1];
        const auto &b = samples_[i];
        if (b.first - a.first > max_gap) return false;
        const double alpha = (time - a.first) / (b.first - a.first);
        for (int axis = 0; axis < 3; ++axis)
            (*point)[axis] = a.second[axis] + alpha * (b.second[axis] - a.second[axis]);
        return true;
    }
    return false;
}
namespace {
bool Valid(const RgbdView &v, const CameraCalibration &c, const PixelObservation &p, double now,
    double age) {
    return v.rgb.data && v.depth && v.rgb.width > 0 && v.rgb.width <= 1920 && v.rgb.height > 0 &&
        v.rgb.height <= 1080 && v.rgb.stride >= 3 * v.rgb.width &&
        v.rgb.size >= static_cast<std::size_t>(v.rgb.stride) * v.rgb.height &&
        v.depth_size >= static_cast<std::size_t>(v.rgb.width) * v.rgb.height &&
        v.rgb_sequence > 0 && v.rgb_sequence == v.depth_sequence && std::isfinite(v.rgb_time) &&
        v.rgb_time >= 0. && v.rgb_time == v.depth_time && std::isfinite(now) && now >= v.rgb_time &&
        std::isfinite(age) && age > 0. && now - v.rgb_time <= age && std::isfinite(v.min_depth_m) &&
        std::isfinite(v.max_depth_m) && v.min_depth_m > 0. && v.max_depth_m > v.min_depth_m &&
        std::isfinite(c.fx) && c.fx > 0. && std::isfinite(c.fy) && c.fy > 0. &&
        std::isfinite(c.cx) && std::isfinite(c.cy) &&
        std::all_of(
            c.position.begin(), c.position.end(), [](double x) { return std::isfinite(x); }) &&
        std::all_of(
            c.rotation.begin(), c.rotation.end(), [](double x) { return std::isfinite(x); }) &&
        p.valid && p.bounds_valid && std::isfinite(p.area_px) && p.area_px >= 20. &&
        std::all_of(p.bounds.begin(), p.bounds.end(), [](double x) { return std::isfinite(x); }) &&
        p.bounds[0] > 0. && p.bounds[1] > 0. && p.bounds[2] < v.rgb.width - 1 &&
        p.bounds[3] < v.rgb.height - 1 && p.bounds[2] > p.bounds[0] && p.bounds[3] > p.bounds[1];
}
bool Points(const RgbdView &v, const CameraCalibration &c, const PixelObservation &p, Color color,
    double intensity, std::vector<std::array<double, 3>> *points) {
    int colored = 0;
    for (int y = int(p.bounds[1]); y <= int(p.bounds[3]); ++y)
        for (int x = int(p.bounds[0]); x <= int(p.bounds[2]); ++x) {
            if (!ColorMatches(v.rgb.data + static_cast<std::size_t>(y) * v.rgb.stride + 3 * x,
                    color, intensity))
                continue;
            ++colored;
            const double z = v.depth[y * v.rgb.width + x];
            // Explicit selected operating profile, never fill missing depth.
            if (!std::isfinite(z) || z < v.min_depth_m || z > v.max_depth_m) continue;
            points->push_back(OpticalToWorld(c, {(x - c.cx) * z / c.fx, (y - c.cy) * z / c.fy, z}));
        }
    return colored >= 20 && points->size() >= 20 && points->size() >= .8 * colored;
}
double Median(std::vector<double> &x) {
    const auto middle = x.begin() + x.size() / 2;
    std::nth_element(x.begin(), middle, x.end());
    return *middle;
}
bool Bounds(const CameraCalibration &c, const std::array<double, 3> &top, double edge, double yaw,
    std::array<double, 4> *b) {
    *b = {1e9, 1e9, -1e9, -1e9};
    for (int x : {-1, 1})
        for (int y : {-1, 1}) {
            const auto p = ProjectWorld(c,
                {top[0] + .5 * edge * (x * std::cos(yaw) - y * std::sin(yaw)),
                    top[1] + .5 * edge * (x * std::sin(yaw) + y * std::cos(yaw)), top[2]});
            if (!p.valid) return false;
            (*b)[0] = std::min((*b)[0], p.u);
            (*b)[1] = std::min((*b)[1], p.v);
            (*b)[2] = std::max((*b)[2], p.u);
            (*b)[3] = std::max((*b)[3], p.v);
        }
    return true;
}
}  // namespace
RgbdObservation ObserveRgbdCube(const RgbdView &v, const CameraCalibration &c,
    const PixelObservation &pixel, Color color, double edge, double now, double age) {
    RgbdObservation out;
    if (!Valid(v, c, pixel, now, age) || !std::isfinite(edge) || edge <= 0. || edge > .2)
        return out;
    std::vector<std::array<double, 3>> points;
    points.reserve(static_cast<std::size_t>(std::min(pixel.area_px, 1920. * 1080.)));
    if (!Points(v, c, pixel, color, 160., &points)) return out;
    std::vector<double> heights;
    heights.reserve(points.size());
    std::array<double, 3> mean{};
    for (const auto &p : points) {
        heights.push_back(p[2]);
        for (int i = 0; i < 3; ++i)
            mean[i] += p[i] / points.size();
    }
    const double top = Median(heights);
    for (auto &h : heights)
        h = std::abs(h - top);
    out.top_spread_m = *std::max_element(heights.begin(), heights.end());
    if (out.top_spread_m > .006) return out;
    const std::array<double, 4> observed = {
        pixel.bounds[0] - .5, pixel.bounds[1] - .5, pixel.bounds[2] + .5, pixel.bounds[3] + .5};
    double best = std::numeric_limits<double>::infinity();
    std::array<double, 3> result{};
    double best_yaw = 0.;
    // Bounded yaw search of an upright square; no simulator object pose input.
    for (int angle = 0; angle < 19; ++angle) {
        const double yaw = angle * std::acos(-1.) / 36.;
        auto p = mean;
        p[2] = top;
        bool valid = true;
        for (int it = 0; it < 10; ++it) {
            std::array<double, 4> b{}, bx{}, by{};
            auto px = p, py = p;
            px[0] += 1e-5;
            py[1] += 1e-5;
            if (!Bounds(c, p, edge, yaw, &b) || !Bounds(c, px, edge, yaw, &bx) ||
                !Bounds(c, py, edge, yaw, &by)) {
                valid = false;
                break;
            }
            double aa = 1e-6, ab = 0., bb = 1e-6, ex = 0., ey = 0.;
            for (int j = 0; j < 4; ++j) {
                const double x = (bx[j] - b[j]) / 1e-5, y = (by[j] - b[j]) / 1e-5,
                            e = observed[j] - b[j];
                aa += x * x;
                ab += x * y;
                bb += y * y;
                ex += x * e;
                ey += y * e;
            }
            const double det = aa * bb - ab * ab;
            if (!std::isfinite(det) || det < 1e-9) {
                valid = false;
                break;
            }
            const double dx = std::clamp((bb * ex - ab * ey) / det, -.02, .02);
            const double dy = std::clamp((aa * ey - ab * ex) / det, -.02, .02);
            p[0] += dx;
            p[1] += dy;
            if (std::hypot(dx, dy) < 1e-7) break;
        }
        std::array<double, 4> fit{};
        if (!valid || !Bounds(c, p, edge, yaw, &fit)) continue;
        double score = 0.;
        for (int j = 0; j < 4; ++j)
            score = std::max(score, std::abs(fit[j] - observed[j]));
        if (score < best) {
            best = score;
            result = p;
            best_yaw = yaw;
        }
    }
    if (best > 1.25 || std::hypot(result[0] - mean[0], result[1] - mean[1]) > edge * .4) return out;
    out.valid = true;
    out.top = result;
    out.center = result;
    out.center[2] -= .5 * edge;
    out.fit_error_px = best;
    out.yaw_rad = best_yaw;
    out.valid_depth_pixels = points.size();
    return out;
}
static RgbdObservation CorroborateAtYaw(const RgbdView &v, const CameraCalibration &c, Color color,
    double edge, const std::array<double, 3> &center, double yaw, double now, double age) {
    RgbdObservation out;
    if (!std::isfinite(edge) || edge <= 0. || edge > .2 || !std::isfinite(yaw) ||
        !std::all_of(center.begin(), center.end(), [](double x) { return std::isfinite(x); }))
        return out;
    // A hand may split the target into multiple RGB islands. Acquisition's
    // unique-component rule must remain strict, but corroboration is bounded
    // by the already acquired 3-D cube, not any component's biased centroid.
    PixelObservation pixel;
    pixel.bounds = {1e9, 1e9, -1e9, -1e9};
    for (int z : {-1, 1}) {
        auto face = center;
        face[2] += .5 * edge * z;
        std::array<double, 4> bounds{};
        if (!Bounds(c, face, edge, yaw, &bounds)) return out;
        for (int i = 0; i < 2; ++i)
            pixel.bounds[i] = std::min(pixel.bounds[i], bounds[i]);
        for (int i = 2; i < 4; ++i)
            pixel.bounds[i] = std::max(pixel.bounds[i], bounds[i]);
    }
    for (int i = 0; i < 2; ++i)
        pixel.bounds[i] = std::floor(pixel.bounds[i]) - 1.;
    for (int i = 2; i < 4; ++i)
        pixel.bounds[i] = std::ceil(pixel.bounds[i]) + 1.;
    pixel.valid = pixel.bounds_valid = true;
    pixel.area_px = (pixel.bounds[2] - pixel.bounds[0]) * (pixel.bounds[3] - pixel.bounds[1]);
    if (!Valid(v, c, pixel, now, age)) return out;
    std::vector<std::array<double, 3>> points;
    if (!Points(v, c, pixel, color, 80., &points)) return out;
    const auto local = [&](const std::array<double, 3> &world) {
        const double x = world[0] - center[0], y = world[1] - center[1];
        return std::array<double, 3>{std::cos(yaw) * x + std::sin(yaw) * y,
            -std::sin(yaw) * x + std::cos(yaw) * y, world[2] - center[2]};
    };
    const auto origin = local(c.position);
    int matches = 0, visible = 0;
    double total = 0.;
    for (const auto &world : points) {
        const auto point = local(world);
        double enter = 0., exit = 1e6, length = 0.;
        for (int axis = 0; axis < 3; ++axis) {
            const double ray = point[axis] - origin[axis];
            length += ray * ray;
            if (std::abs(ray) < 1e-12) {
                if (std::abs(origin[axis]) > .5 * edge) {
                    exit = -1.;
                    break;
                }
            } else {
                const double a = (-.5 * edge - origin[axis]) / ray,
                            b = (.5 * edge - origin[axis]) / ray;
                enter = std::max(enter, std::min(a, b));
                exit = std::min(exit, std::max(a, b));
            }
        }
        // Optical rays must hit the frontmost model surface, not just an
        // arbitrary point near any of its six planes (e.g. a rear surface).
        const double signed_residual = (1. - enter) * std::sqrt(length);
        ++visible;
        const double residual = std::abs(signed_residual);
        if (exit >= enter && residual <= .006) {
            ++matches;
            total += residual;
        }
    }
    if (matches < 20 || matches < .90 * visible || total / matches > .003) return out;
    out.valid = true;
    out.partial = true;
    out.center = center;
    out.top = center;
    out.top[2] += .5 * edge;
    out.yaw_rad = yaw;
    out.valid_depth_pixels = matches;
    out.mean_surface_residual_m = total / matches;
    return out;
}
RgbdObservation CorroborateRgbdCube(const RgbdView &v, const CameraCalibration &c, Color color,
    double edge, const std::array<double, 3> &center, double yaw, double now, double age) {
    // Bounded square-yaw hypotheses. Every accepted hypothesis must satisfy
    // the SAME depth fraction, frontmost-surface and residual gates. No
    // translation search, simulator object orientation, or cached image.
    RgbdObservation best;
    for (int angle = 0; angle < 19; ++angle) {
        const auto candidate = CorroborateAtYaw(
            v, c, color, edge, center, yaw + angle * std::acos(-1.) / 36., now, age);
        if (candidate.valid &&
            (!best.valid || candidate.valid_depth_pixels > best.valid_depth_pixels ||
                (candidate.valid_depth_pixels == best.valid_depth_pixels &&
                    candidate.mean_surface_residual_m < best.mean_surface_residual_m)))
            best = candidate;
    }
    return best;
}
bool ObserveRgbdRegion(const RgbdView &v, const CameraCalibration &c, const PixelObservation &pixel,
    Color color, double plane, double now, double age, std::array<double, 3> *center) {
    if (!center || !std::isfinite(plane) || !Valid(v, c, pixel, now, age)) return false;
    std::vector<std::array<double, 3>> points;
    if (!Points(v, c, pixel, color, 80., &points)) return false;
    std::array<double, 3> mean{};
    for (const auto &p : points) {
        if (std::abs(p[2] - plane) > .015) return false;
        for (int i = 0; i < 3; ++i)
            mean[i] += p[i] / points.size();
    }
    *center = mean;
    return true;
}
}  // namespace visual_grasp
