/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file observation_input.h
 * @brief Time-aligned model observations from configured perception streams.
 */
#ifndef OBSERVATION_INPUT_H
#define OBSERVATION_INPUT_H
#include "frame_stream.h"

namespace robot_base { class YamlFile; }
namespace perception {
struct ObservationSpec {
    size_t elements;
    size_t packet_bytes;
    FrameReceiver::Decoder decode;
    Window window{1, 0};
};
ObservationSpec LoadObservationSpec(const robot_base::YamlFile &yaml, const std::string &source,
    const std::string &binding);

struct Observation {
    std::vector<float> stack;
    float frame_age_s = 0;
    float history_delay_s = 0;
};

class ObservationInput {
public:
    ObservationInput(const std::string &endpoint, double timeout_s, ObservationSpec spec);
    int Size() const { return size_; }
    std::string Error(double time, const std::string &clock) const;
    std::string PrimeHeldInput(double time, const std::string &clock);
    Observation Observe(double time, const std::string &clock, bool hold, FrameStamp *stamp = nullptr);
    nlohmann::json Status() const { return receiver_.Status(); }

private:
    using Clock = perception::FrameReceiver::Clock;
    Window window_;
    int size_;
    FrameReceiver receiver_;
    std::mutex held_mutex_;
    std::vector<float> held_;
    FrameStamp held_stamp_;
    Clock::time_point last_frame_at_{}, last_history_at_{};
};
}  // namespace perception
#endif  // OBSERVATION_INPUT_H
