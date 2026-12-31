/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_head_rgbd.cpp
 * @brief 头部 RGB-D 方块定位、遮挡与时间戳测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "head_rgbd.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>
using namespace visual_grasp;  // NOLINT(build/namespaces)
int main() {
    // A moving tool must be compared with depth at exposure time, not at
    // delivery time. Hand-derived positions: 5 cm/s over 40 ms is 2 mm.
    RgbdPointHistory history;
    std::array<double, 3> captured{};
    assert(!history.At(1., .02, &captured));
    assert(history.Observe(1., {.4, -.36, 1.04}));
    assert(history.Observe(1.01, {.4005, -.36, 1.04}));
    assert(history.Observe(1.05, {.4025, -.36, 1.04}));
    assert(history.At(1.005, .02, &captured));
    assert(std::abs(captured[0] - .40025) < 1e-12);
    assert(!history.At(.99, .05, &captured));  // never extrapolate before capture
    assert(!history.At(1.06, .05, &captured));  // never extrapolate into the future
    assert(!history.At(1.03, .02, &captured));  // missing encoder interval
    assert(history.At(1.03, .05, &captured));
    assert(std::abs(captured[0] - .4015) < 1e-12);
    assert(!history.Observe(1.02, {0., 0., 0.}));  // out-of-order sample
    assert(!history.Observe(1.05, {0., 0., 0.}));  // duplicate cannot replace pose
    assert(!history.Observe(1.06, {NAN, 0., 0.}));
    assert(history.At(1.05, .02, &captured));
    assert(std::abs(captured[0] - .4025) < 1e-12);
    for (int i = 6; i < 90; ++i)
        assert(history.Observe(1. + .01 * i, {.4, 0., 1.}));
    assert(!history.At(1., .02, &captured));  // bounded history discards old poses
    assert(!history.At(1.89, 0., &captured));
    assert(!history.At(NAN, .02, &captured));
    assert(!history.At(1.89, .02, nullptr));
    constexpr int n = 80;
    std::vector<unsigned char> rgb(n * n * 3, 0);
    std::vector<float> depth(n * n, 0.f);
    // Overhead camera at 1.95 m, square top at .95 m; exact 5 cm edge.
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 45; ++x) {
            rgb[3 * (y * n + x)] = 220;
            depth[y * n + x] = 1.f;
        }
    CameraCalibration camera{200., 200., 39.5, 39.5, {0., 0., 1.95}, {1, 0, 0, 0, 1, 0, 0, 0, 1}};
    ColorDetector detector;
    const auto pixel = detector.Detect({n, n, n * 3, rgb.data(), rgb.size()}, Color::RED);
    RgbdView view{{n, n, n * 3, rgb.data(), rgb.size()}, depth.data(), depth.size(), 7, 7, 2., 2.};
    auto observe = [&] { return ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 2.05, .2); };
    auto p = observe();
    assert(p.valid && std::abs(p.center[0]) < 1e-5 && std::abs(p.center[1]) < 1e-5);
    assert(std::abs(p.center[2] - .925) < 1e-6 && p.valid_depth_pixels == 100);
    assert(std::abs(p.top[2] - .95) < 1e-6);
    view.depth_sequence = 6;
    assert(!observe().valid);
    view.depth_sequence = 7;
    view.depth_time = 1.9;
    assert(!observe().valid);
    view.depth_time = 2.;
    assert(!ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 1.9, .2).valid);
    assert(!ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 2.3, .2).valid);
    view.depth_size = 1;
    assert(!observe().valid);
    view.depth_size = depth.size();
    for (auto &z : depth)
        z = std::numeric_limits<float>::quiet_NaN();
    assert(!observe().valid);
    for (auto &z : depth)
        z = .1f;
    assert(!observe().valid);
    for (auto &z : depth)
        z = 9.f;
    assert(!observe().valid);
    for (auto &z : depth)
        z = 0.f;
    assert(!observe().valid);
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 45; ++x)
            depth[y * n + x] = 1.f;
    // Missing half a top cannot be promoted to an unoccluded 5 cm cube.
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 41; ++x)
            depth[y * n + x] = 0.f;
    assert(!observe().valid);
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 45; ++x)
            depth[y * n + x] = 1.f;
    camera.position[0] = .3;
    camera.position[1] = -.2;
    p = observe();
    assert(p.valid && std::abs(p.center[0] - .3) < 1e-6 && std::abs(p.center[1] + .2) < 1e-6);
    // Reject points from a different surface even if the RGB centroid survives.
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 40; ++x)
            depth[y * n + x] = 1.2f;
    assert(!observe().valid);
    // A partially hidden surface can corroborate a prior, never replace a
    // full acquisition or invent an unconstrained translation from a centroid.
    for (auto &z : depth)
        z = 0.f;
    std::fill(rgb.begin(), rgb.end(), 0);
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 41; ++x) {
            rgb[3 * (y * n + x)] = 120;
            depth[y * n + x] = 1.f;
        }
    const auto partial = detector.Detect({n, n, n * 3, rgb.data(), rgb.size()}, Color::RED, 80.);
    assert(partial.valid);
    const std::array<double, 3> prior = {.3, -.2, .925};
    auto corroborate = [&](auto center) {
        return CorroborateRgbdCube(view, camera, Color::RED, .05, center, 0., 2.05, .2);
    };
    const auto evidence = corroborate(prior);
    assert(evidence.valid && evidence.partial && evidence.center == prior);
    assert(evidence.valid_depth_pixels == 60);
    // Fresh image delivered after a moving tool has risen 1 cm: delivery-time
    // FK rejects real depth, exposure-time interpolation certifies that SAME
    // depth without relaxing any surface gate or searching the translation.
    RgbdPointHistory held;
    assert(held.Observe(1.99, prior));
    assert(held.Observe(2.01, prior));
    auto delivered = prior;
    delivered[2] += .01;
    assert(held.Observe(2.05, delivered));
    assert(!corroborate(delivered).valid);
    assert(held.At(view.rgb_time, .05, &captured));
    assert(corroborate(captured).valid);
    assert(!corroborate(std::array<double, 3>{.3, -.2, .95}).valid);  // wrong depth
    assert(!corroborate(std::array<double, 3>{.4, -.2, .925}).valid);  // wrong position
    for (auto &z : depth)
        z = 0.f;
    assert(!corroborate(prior).valid);  // no depth means no corroboration
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 41; ++x)
            depth[y * n + x] = 1.1f;
    assert(!corroborate(prior).valid);  // background cannot certify an occluded cube
    view.depth_sequence = 8;
    assert(!corroborate(prior).valid);
    view.depth_sequence = 7;
    // An opaque finger splits the same prior cube into two visible islands.
    // Acquisition rejects the ambiguous RGB components; prior-bounded current
    // depth can still corroborate them without treating either centroid as pose.
    std::fill(rgb.begin(), rgb.end(), 0);
    std::fill(depth.begin(), depth.end(), 0.f);
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 45; ++x)
            if (x < 38 || x >= 42) {
                rgb[3 * (y * n + x)] = 120;
                depth[y * n + x] = 1.f;
            }
    const auto fragmented = detector.Detect({n, n, n * 3, rgb.data(), rgb.size()}, Color::RED, 80.);
    assert(!fragmented.valid);
    auto split = CorroborateRgbdCube(view, camera, Color::RED, .05, prior, 0., 2.05, .2);
    assert(split.valid && split.partial && split.valid_depth_pixels == 60);
    std::fill(rgb.begin(), rgb.end(), 0);
    // A top-face bounding box has square-yaw ambiguities. Refit this nuisance
    // angle to CURRENT front-surface depth; never move the prior center to fit.
    for (int y = 35; y < 45; ++y)
        for (int x = 35; x < 45; ++x) {
            rgb[3 * (y * n + x)] = 220;
            depth[y * n + x] = 1.f;
        }
    auto wrong_yaw =
        CorroborateRgbdCube(view, camera, Color::RED, .05, prior, std::acos(-1.) / 4., 2.05, .2);
    assert(wrong_yaw.valid && wrong_yaw.partial && wrong_yaw.center == prior);
    assert(wrong_yaw.valid_depth_pixels == 100);
    // Explicit near-depth profile; don't hardcode a .6m ideal-range boundary
    // as the sensor's minimum usable distance for every acquisition mode.
    for (auto &z : depth)
        z = .5f;
    camera.position[2] = 1.45;
    camera.fx = camera.fy = 100.;
    view.min_depth_m = .37;
    assert(ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 2.05, .2).valid);
    view.min_depth_m = .6;
    assert(!ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 2.05, .2).valid);
    view.min_depth_m = std::numeric_limits<double>::quiet_NaN();
    assert(!ObserveRgbdCube(view, camera, pixel, Color::RED, .05, 2.05, .2).valid);
    std::cout << "PASS single head RGB-D depth, time, geometry and occlusion contract\n";
}
