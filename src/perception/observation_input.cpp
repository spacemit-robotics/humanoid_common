/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file observation_input.cpp
 * @brief Bind a typed sensor stream to a time-aligned policy observation.
 */
#include "observation_input.h"
#include "body_velocity.h"
#include "depth/depth_frame.h"
#include "depth/depth_input.h"
#include "depth/depth_input_loader.h"
#include "height_map/height_map.h"
#include "rgb/camera_stream.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace perception {
namespace {
constexpr size_t kHistoryBudget = 64 * 1024 * 1024;
size_t Capacity(const ObservationSpec &s) {
    if (!s.elements || s.elements > kHistoryBudget / sizeof(float))
        throw std::invalid_argument("invalid perception frame size");
    const size_t limit = std::min<size_t>(128, kHistoryBudget / sizeof(float) / s.elements);
    if (!s.window.count || s.window.count > limit || !std::isfinite(s.window.spacing_s) ||
        s.window.spacing_s < 0 || (s.window.count > 1 && s.window.spacing_s == 0))
        throw std::invalid_argument("invalid perception history size or interval");
    return limit;
}

template<class T>
T Required(const robot_base::YamlFile &yaml, const std::string &key) {
    const auto val = yaml.Read<T>(key);
    if (!val) throw std::invalid_argument("missing or invalid perception setting: " + key);
    return *val;
}
template<class T>
T Optional(const robot_base::YamlFile &yaml, const std::string &key, const T &fallback) {
    return yaml.Contains(key) ? Required<T>(yaml, key) : fallback;
}

ObservationSpec Depth(const robot_base::YamlFile &yaml, const std::string &source, const std::string &binding) {
    auto cfg = depth::LoadInput(yaml, source, binding + ".depth");
    return {static_cast<size_t>(cfg.FrameSize()), 4100 + sizeof(float) * cfg.profile.Pixels(),
        [cfg = std::move(cfg)](const void *data, size_t size) {
            auto frame = depth::Decode(data, size, cfg.profile);
            frame.values = depth::Preprocess(frame.values, cfg);
            return frame;
        }};
}

ObservationSpec HeightMap(const robot_base::YamlFile &yaml, const std::string &source, const std::string &binding) {
    const int rows = Required<int>(yaml, source + ".rows"), cols = Required<int>(yaml, source + ".cols");
    height_map::Geometry g{Required<std::string>(yaml, source + ".frame_id"), static_cast<size_t>(rows),
        static_cast<size_t>(cols), Required<double>(yaml, source + ".resolution_m"),
        Required<double>(yaml, source + ".origin_x_m"), Required<double>(yaml, source + ".origin_y_m")};
    const auto n = height_map::Cells(g);
    if (rows <= 0 || cols <= 0 || n > kHistoryBudget / sizeof(float))
        throw std::invalid_argument("invalid height map size");
    std::optional<float> fill;
    const std::string key = binding + ".height_map.unknown_fill_m";
    if (yaml.Contains(key)) {
        fill = static_cast<float>(Required<double>(yaml, key));
        if (!std::isfinite(*fill)) throw std::invalid_argument("invalid height map fill value");
    }
    return {n, 4100 + sizeof(float) * n, [g, fill](const void *data, size_t size) {
        auto frame = height_map::Decode(data, size, g);
        for (auto &v : frame.values) {
            if (!std::isnan(v)) continue;
            if (!fill) throw std::runtime_error("height map has an unknown cell and no configured fill");
            v = *fill;
        }
        return frame;
    }};
}

ObservationSpec Rgb(const robot_base::YamlFile &yaml, const std::string &source, const std::string &binding) {
    const int width = Required<int>(yaml, source + ".width"), height = Required<int>(yaml, source + ".height");
    const auto name = Required<std::string>(yaml, source + ".name");
    const auto layout = Optional<std::string>(yaml, binding + ".rgb.layout", "hwc");
    const float scale = Optional<double>(yaml, binding + ".rgb.scale", 1.);
    if (width < 1 || height < 1 || static_cast<size_t>(width) > kCameraMaxPixels / height || name.empty() ||
        (layout != "hwc" && layout != "chw") || !std::isfinite(255.f * scale))
        throw std::invalid_argument("invalid RGB source, scale or layout");
    const size_t pixels = static_cast<size_t>(width) * height;
    return {pixels * 3, CameraMessageMaxBytes() - kCameraMaxPixels * 3 + pixels * 3,
        [=](const void *data, size_t size) {
            auto image = DecodeCameraFrame(data, size);
            if (image.name != name || image.width != width || image.height != height)
                throw std::runtime_error("RGB camera or dimensions differ from configured source");
            Frame frame{{image.time, image.sequence, std::move(image.session), std::move(image.clock)}, {}};
            frame.values.resize(image.rgb.size());
            if (layout == "hwc") {
                std::transform(image.rgb.begin(), image.rgb.end(), frame.values.begin(),
                    [scale](uint8_t v) { return v * scale; });
            } else {
                for (size_t i = 0; i < pixels; ++i)
                    for (size_t ch = 0; ch < 3; ++ch) frame.values[ch * pixels + i] = image.rgb[i * 3 + ch] * scale;
            }
            return frame;
        }};
}
}  // namespace

ObservationSpec LoadObservationSpec(const robot_base::YamlFile &yaml, const std::string &source,
        const std::string &binding) {
    const auto type = Required<std::string>(yaml, source + ".type");
    for (const char *kind : {"depth", "height_map", "rgb"})
        if (type != kind && yaml.Contains(binding + "." + kind))
            throw std::invalid_argument(binding + ": settings for a different sensor: " + kind);
    ObservationSpec spec;
    if (type == "depth") spec = Depth(yaml, source, binding);
    else if (type == "height_map") spec = HeightMap(yaml, source, binding);
    else if (type == "body_linear_velocity") {
        const auto frame = Required<std::string>(yaml, source + ".frame_id");
        spec = {3, 4100 + 3 * sizeof(float), [frame](const void *data, size_t size) {
            return DecodeBodyVelocity(data, size, frame);
        }};
    } else if (type == "rgb") spec = Rgb(yaml, source, binding);
    else throw std::invalid_argument("unknown perception stream type: " + type);
    const int frames = Optional<int>(yaml, binding + ".frames", 1);
    spec.window = {static_cast<size_t>(frames), Optional<double>(yaml, binding + ".spacing_s", 0.)};
    Capacity(spec);
    return spec;
}

ObservationInput::ObservationInput(const std::string &endpoint, double timeout, ObservationSpec spec)
    : window_(spec.window), size_(0),
    receiver_(endpoint, std::move(spec.decode), timeout, spec.packet_bytes, Capacity(spec)) {
    size_ = static_cast<int>(spec.elements * window_.count);
}

std::string ObservationInput::Error(double time, const std::string &clock) const {
    return receiver_.Read(time, clock, window_).error;
}

std::string ObservationInput::PrimeHeldInput(double time, const std::string &clock) {
    std::lock_guard<std::mutex> lock(held_mutex_);
    auto reading = receiver_.Read(time, clock, window_, &held_, &held_stamp_);
    if (reading.error.empty()) last_frame_at_ = last_history_at_ = *reading.captured_at;
    return reading.error;
}

Observation ObservationInput::Observe(double time, const std::string &clock, bool hold, FrameStamp *stamp) {
    if (!hold) {
        Observation observation;
        auto reading = receiver_.Read(time, clock, window_, &observation.stack, stamp);
        if (!reading.error.empty()) throw std::runtime_error(reading.error);
        return observation;
    }
    std::lock_guard<std::mutex> lock(held_mutex_);
    const auto reading = receiver_.Read(time, clock, window_, &held_, &held_stamp_);
    const auto now = Clock::now();
    if (reading.captured_at) last_frame_at_ = std::max(last_frame_at_, *reading.captured_at);
    if (reading.error.empty()) last_history_at_ = *reading.captured_at;
    if (held_.empty()) throw std::runtime_error("perception stream has no valid observation to hold");
    if (stamp) *stamp = held_stamp_;
    return {held_, std::chrono::duration<float>(now - last_frame_at_).count(),
        reading.error.empty() ? 0.f : std::chrono::duration<float>(now - last_history_at_).count()};
}
}  // namespace perception
