/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file sorting_task.cpp
 * @brief 按颜色识别物体并依次分拣到对应托盘
 */

#include "sorting_task.h"
#include <algorithm>
#include <cmath>

namespace visual_grasp {
namespace {
bool Fresh(double now, double time, double limit) {
    return std::isfinite(now) && std::isfinite(time) && time >= 0. && std::isfinite(limit) &&
        limit > 0. && now >= time && now - time <= limit;
}
}  // namespace
bool ColorMatches(const std::uint8_t *rgb, Color color, double threshold) {
    const double r = rgb[0], g = rgb[1], b = rgb[2];
    auto single = [&](double a, double c, double d) {
        return a >= threshold && c <= 80. && d <= 80. && a >= 1.5 * std::max(c, d);
    };
    auto pair = [&](double a, double c, double d) {
        return std::min(a, c) >= threshold && d <= 80. && std::min(a, c) >= 1.5 * d &&
            std::max(a, c) <= 1.25 * std::min(a, c);
    };
    switch (color) {
        case Color::RED:
            return single(r, g, b);
        case Color::BLUE:
            return single(b, r, g);
        case Color::GREEN:
            return single(g, r, b);
        case Color::CYAN:
            return pair(g, b, r);
        case Color::UNKNOWN:
            return false;
    }
    return false;
}
PixelObservation ColorDetector::Detect(RgbView image, Color color, double intensity) {
    PixelObservation result;
    // Bound dimensions before integer products/indexing or scratch allocation.
    if (!image.data || image.width <= 0 || image.width > 1920 || image.height <= 0 ||
        image.height > 1080 || image.stride < 3 * image.width ||
        static_cast<std::size_t>(image.stride) * image.height > image.size ||
        !std::isfinite(intensity) || intensity <= 0. || intensity > 255. || color == Color::UNKNOWN)
        return result;
    const int n = image.width * image.height;
    mask_.resize(n);
    pending_.clear();
    pending_.reserve(n);
    for (int y = 0; y < image.height; ++y)
        for (int x = 0; x < image.width; ++x)
            mask_[y * image.width + x] = ColorMatches(
                image.data + static_cast<std::size_t>(y) * image.stride + 3 * x, color, intensity);
    for (int start = 0; start < n; ++start) {
        if (!mask_[start]) continue;
        pending_.clear();
        pending_.push_back(start);
        mask_[start] = 0;
        double u = 0., v = 0.;
        std::array<double, 4> bounds = {double(image.width), double(image.height), 0., 0.};
        for (std::size_t at = 0; at < pending_.size(); ++at) {
            const int index = pending_[at], x = index % image.width, y = index / image.width;
            u += x;
            v += y;
            bounds[0] = std::min(bounds[0], double(x));
            bounds[1] = std::min(bounds[1], double(y));
            bounds[2] = std::max(bounds[2], double(x));
            bounds[3] = std::max(bounds[3], double(y));
            const auto visit = [&](int next) {
                if (mask_[next]) {
                    mask_[next] = 0;
                    pending_.push_back(next);
                }
            };
            if (x > 0) visit(index - 1);
            if (x + 1 < image.width) visit(index + 1);
            if (y > 0) visit(index - image.width);
            if (y + 1 < image.height) visit(index + image.width);
        }
        if (pending_.size() < 20) continue;
        if (result.valid) return {};  // duplicate identity/fragmentation -> hold
        const double area = pending_.size();
        result = {true, u / area, v / area, area, std::min(1., area / 80.),
            bounds[0] > 0. && bounds[1] > 0. && bounds[2] < image.width - 1 &&
                bounds[3] < image.height - 1,
            bounds};
    }
    return result;
}
const std::array<SortItem, 2> &SortingItems() {
    static const std::array<SortItem, 2> items = {
        {{"sort_object_red", "sort_object_red_geom", Color::RED, "sort_tray_red", "sort_slot_red",
            Color::GREEN},
            {"sort_object_blue", "sort_object_blue_geom", Color::BLUE, "sort_tray_blue",
                "sort_slot_blue", Color::CYAN}}};
    return items;
}
bool SortingTask::TrySelect(
    double now, const std::vector<SortObservation> &observations, double limit) {
    if (aborted_ || current_ >= 0 || Done()) return false;
    const auto expected = SortingItems()[completed_].color;
    const SortObservation *found = nullptr;
    for (const auto &observation : observations) {
        if (observation.color != expected) continue;
        if (found) return false;
        found = &observation;
    }
    if (!found || !found->valid || !found->sequence || !Fresh(now, found->capture_time, limit) ||
        !std::isfinite(found->confidence) || found->confidence < .5 || found->confidence > 1. ||
        !std::all_of(
            found->world.begin(), found->world.end(), [](double v) { return std::isfinite(v); }))
        return false;
    current_ = completed_;
    sequence_ = found->sequence;
    last_capture_ = found->capture_time;
    good_frames_ = 0;
    return true;
}
bool SortingTask::ObservePlacement(
    int item, bool eligible, std::uint64_t sequence, double capture, double now, double limit) {
    if (aborted_ || current_ < 0 || item != current_) {
        good_frames_ = 0;
        return false;
    }
    if (!eligible || !Fresh(now, capture, limit)) {
        good_frames_ = 0;
        sequence_ = std::max(sequence_, sequence);
        return false;
    }
    if (sequence <= sequence_ || capture <= last_capture_) return false;
    sequence_ = sequence;
    last_capture_ = capture;
    if (++good_frames_ < 5) return false;
    ++completed_;
    current_ = -1;
    good_frames_ = 0;
    return true;
}
void SortingTask::Abort(const std::string &reason) {
    if (aborted_) return;
    aborted_ = true;
    reason_ = reason;
    good_frames_ = 0;
}
}  // namespace visual_grasp
