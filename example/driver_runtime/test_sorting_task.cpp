/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_sorting_task.cpp
 * @brief 颜色识别与分拣队列测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "sorting_task.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace visual_grasp;  // NOLINT(build/namespaces)
namespace {
struct RgbImage {
    int width, height, stride;
    std::vector<std::uint8_t> data;
    operator RgbView() const { return {width, height, stride, data.data(), data.size()}; }
};
RgbImage Image() {
    return {60, 40, 180, std::vector<std::uint8_t>(7200, 30)};
}
void Box(RgbImage &image, int x, int y, const std::array<std::uint8_t, 3> &rgb) {
    for (int v = y; v < y + 8; ++v)
        for (int u = x; u < x + 8; ++u)
            for (int c = 0; c < 3; ++c)
                image.data[v * image.stride + 3 * u + c] = rgb[c];
}
SortObservation Observation(Color color, double time = 1., std::uint64_t seq = 1) {
    return {color, true, {.5, .2, .925}, .9, time, seq};
}
void TestDistinctComponentsAndAmbiguity() {
    ColorDetector detector;
    auto image = Image();
    Box(image, 5, 5, {220, 30, 20});
    Box(image, 25, 5, {20, 30, 220});
    const auto red = detector.Detect(image, Color::RED);
    const auto blue = detector.Detect(image, Color::BLUE);
    assert(red.valid && blue.valid);
    assert(red.u == 8.5 && blue.u == 28.5);
    assert(red.area_px == 64 && red.v == 8.5 && red.bounds_valid);
    assert(!detector.Detect(image, Color::GREEN).valid);
    Box(image, 5, 23, {220, 30, 20});
    assert(!detector.Detect(image, Color::RED).valid);  // never pick the largest same-color twin
    image.stride = 2;
    assert(!detector.Detect(image, Color::BLUE).valid);
    image = Image();
    Box(image, 0, 0, {220, 30, 20});
    assert(!detector.Detect(image, Color::RED).bounds_valid);
    assert(!detector.Detect(image, Color::UNKNOWN).valid);
}
void TestTrayMarkersAndDarkFaces() {
    ColorDetector detector;
    auto image = Image();
    Box(image, 5, 5, {20, 200, 20});
    Box(image, 25, 5, {20, 200, 200});
    for (auto color : {Color::GREEN, Color::CYAN})
        assert(detector.Detect(image, color, 80.).valid);
    for (auto color : {Color::RED, Color::BLUE})
        assert(!detector.Detect(image, color).valid);
    image = Image();
    Box(image, 5, 5, {110, 20, 10});
    assert(
        !detector.Detect(image, Color::RED).valid);  // unlit side must not contaminate top-face fit
    // Table wood and the unused marker colors match no identity.
    Box(image, 25, 5, {200, 170, 130});
    for (auto color : {Color::RED, Color::BLUE, Color::GREEN, Color::CYAN})
        assert(!detector.Detect(image, color).valid);
}
void TestQueueNeverSkipsMissingFirstOrStealsActiveTarget() {
    SortingTask task;
    assert(!task.TrySelect(1., {Observation(Color::BLUE)}, .2));
    assert(task.Current() == -1 && task.Completed() == 0);
    assert(task.TrySelect(1., {Observation(Color::RED), Observation(Color::BLUE)}, .2));
    assert(task.Current() == 0);
    assert(!task.TrySelect(1., {Observation(Color::BLUE)}, .2));
    assert(task.Current() == 0);
    assert(!task.ObservePlacement(1, true, 2, 1.01, 1.01, .2));
    assert(task.Completed() == 0);
}
void TestMalformedAndStaleObservationsFailClosed() {
    for (double time : {.7, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
        SortingTask task;
        assert(!task.TrySelect(1., {Observation(Color::RED, time)}, .2));
    }
    for (double confidence : {-.1, .49, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        auto o = Observation(Color::RED);
        o.confidence = confidence;
        SortingTask task;
        assert(!task.TrySelect(1., {o}, .2));
    }
    auto o = Observation(Color::RED);
    o.world[0] = std::numeric_limits<double>::quiet_NaN();
    SortingTask task;
    assert(!task.TrySelect(1., {o}, .2));
    assert(!task.TrySelect(1., {Observation(Color::RED), Observation(Color::RED)}, .2));
    assert(!task.TrySelect(1., {Observation(Color::RED, 1., 0)}, .2));
}
void TestPlacementRequiresNewConsecutiveFramesAndAllObjects() {
    SortingTask task;
    for (int index = 0; index < SortingTask::kCount; ++index) {
        assert(std::string(task.AssignedArm()) == (index == 0 ? "left" : "right"));
        const auto color = SortingItems()[index].color;
        const double start = 1. + index;
        assert(task.TrySelect(start, {Observation(color, start, 100 * index + 1)}, .2));
        assert(!task.ObservePlacement(index, true, 100 * index + 1, start, start, .2));
        for (int k = 2; k < 5; ++k)
            assert(!task.ObservePlacement(
                index, true, 100 * index + k, start + .01 * k, start + .01 * k, .2));
        // A failed frame clears accumulated evidence; duplicates cannot count.
        assert(!task.ObservePlacement(index, false, 100 * index + 5, start + .05, start + .05, .2));
        assert(!task.ObservePlacement(index, true, 100 * index + 5, start + .05, start + .05, .2));
        for (int k = 6; k < 10; ++k)
            assert(!task.ObservePlacement(
                index, true, 100 * index + k, start + .01 * k, start + .01 * k, .2));
        assert(task.ObservePlacement(index, true, 100 * index + 10, start + .1, start + .1, .2));
        assert(task.Completed() == index + 1 && task.Current() == -1);
        assert(task.Done() == (index == 1));
    }
    assert(!task.TrySelect(4., {Observation(Color::RED, 4., 400)}, .2));
}
void TestStalePlacementAndAbortCannotAdvance() {
    SortingTask task;
    assert(task.TrySelect(1., {Observation(Color::RED)}, .2));
    for (int k = 2; k < 20; ++k)
        assert(!task.ObservePlacement(0, true, k, 1., 2., .2));
    assert(task.Completed() == 0);
    task.Abort("unsafe sweep");
    assert(task.Aborted() && task.Reason() == "unsafe sweep");
    assert(!task.TrySelect(2., {Observation(Color::RED, 2., 20)}, .2));
    for (int k = 21; k < 30; ++k)
        assert(!task.ObservePlacement(0, true, k, 2., 2., .2));
    assert(!task.Done());
}
}  // namespace
int main() {
    TestDistinctComponentsAndAmbiguity();
    TestTrayMarkersAndDarkFaces();
    TestQueueNeverSkipsMissingFirstOrStealsActiveTarget();
    TestMalformedAndStaleObservationsFailClosed();
    TestPlacementRequiresNewConsecutiveFramesAndAllObjects();
    TestStalePlacementAndAbortCannotAdvance();
    std::cout << "sorting perception/queue: PASS\n";
}
