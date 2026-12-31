/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file sorting_task.h
 * @brief 按颜色识别物体并依次分拣到对应托盘
 */

#ifndef SORTING_TASK_H
#define SORTING_TASK_H

#include "visual_grasp_core.h"
#include <cstddef>
#include <string>
#include <vector>

namespace visual_grasp {
enum class Color { RED, BLUE, GREEN, CYAN, UNKNOWN };
bool ColorMatches(const std::uint8_t *rgb, Color color, double min_intensity);
struct RgbView {
    int width = 0, height = 0, stride = 0;
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;
};
// A bounded connected-component detector for one known color per identity.
// Two qualifying components are ambiguous, not a license to pick the largest.
// Scratch buffers are reused across frames. No MuJoCo dependency or truth input.
class ColorDetector {
public:
    PixelObservation Detect(RgbView, Color, double min_intensity = 160.);

private:
    std::vector<std::uint8_t> mask_;
    std::vector<int> pending_;
};
struct SortItem {
    const char *id;
    const char *geom;
    Color color;
    const char *tray;
    const char *slot;
    Color marker;
};
const std::array<SortItem, 2> &SortingItems();
struct SortObservation {
    Color color = Color::UNKNOWN;
    bool valid = false;
    std::array<double, 3> world{};
    double confidence = 0., capture_time = 0.;
    std::uint64_t sequence = 0;
};
// Deterministic queue. Progress is recorded only after five distinct eligible
// placement images, never on gripper-open or on elapsed wall-clock time alone.
class SortingTask {
public:
    static constexpr int kCount = 2;
    // The red object in the left lane goes to the left arm, the blue one to the right.
    const char *AssignedArm() const { return completed_ == 0 ? "left" : "right"; }
    bool TrySelect(double now, const std::vector<SortObservation> &, double max_age);
    bool ObservePlacement(int item, bool eligible, std::uint64_t sequence, double capture_time,
        double now, double max_age);
    void Abort(const std::string &reason);
    int Current() const { return current_; }
    int Completed() const { return completed_; }
    bool Done() const { return completed_ == kCount && !aborted_; }
    bool Aborted() const { return aborted_; }
    const std::string &Reason() const { return reason_; }

private:
    int current_ = -1, completed_ = 0, good_frames_ = 0;
    std::uint64_t sequence_ = 0;
    double last_capture_ = -1.;
    bool aborted_ = false;
    std::string reason_;
};
}  // namespace visual_grasp
#endif
