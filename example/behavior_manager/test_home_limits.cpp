/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_home_limits.cpp
 * @brief Offline HOME entry regression for freely hanging out-of-range joints.
 */

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "behavior_fsm.h"
#include "state_factory.h"

namespace {

void Require(bool value) {
    if (!value) throw std::runtime_error("HOME limits regression failed");
}

void TestSeatPosture() {
    const std::vector<std::string> joints{"lh", "lk", "rh", "rk"};
    auto config = YAML::Load("hip_pitch_joints: [lh, rh]\nknee_joints: [lk, rk]");
    const auto posture = behavior_manager::LoadSeatPosture(config, joints);
    for (const char *knees : {"[lh, rk]", "[lk, lh]", "[rh, rk]", "[lk, rh]", "[lk, lk]"}) {
        auto invalid = YAML::Clone(config);
        invalid["knee_joints"] = YAML::Load(knees);
        bool rejected = false;
        try {
            behavior_manager::LoadSeatPosture(invalid, joints);
        } catch (const std::runtime_error &error) {
            rejected = std::string(error.what()).find("duplicate seat joint") != std::string::npos;
        }
        Require(rejected);
    }
    auto s = robot_base::RobotData::Create(4);
    // Hardware has joint and IMU feedback but no seat or world position measurement.
    for (double offset : {0.0, 2.5, -4.0}) {
        s.base_pos = {offset, offset, offset};
        s.base_vel[0] = offset;
        s.rpy[2] = offset;
        s.joint_pos = {-1.6, 2.0, -1.6, 2.0};
        Require(posture.Seated(s) && !posture.Standing(s));
        s.joint_pos = {-0.30, 0.52, -0.30, 0.52};
        Require(!posture.Seated(s) && posture.Standing(s) && posture.Still(s));
    }
    s.gyro[2] = 0.8;
    Require(!posture.Still(s));
    s.gyro[2] = 0;
    s.joint_vel[1] = 1.0;
    Require(!posture.Still(s));
    s.rpy[1] = 0.6;
    Require(!posture.Standing(s));

    s.joint_pos = {-0.75, 1.76, -0.76, 1.76};
    s.rpy[1] = -0.45;
    Require(!posture.CanRecover(s));  // Opt-in only.
    config["recovery_hip_margin"] = 0.1;
    const auto supported = behavior_manager::LoadSeatPosture(config, joints);
    Require(supported.CanRecover(s) && !supported.Seated(s));
    for (double pitch : {-0.65, -0.02, 0.0, 0.45}) {
        s.rpy[1] = pitch;
        Require(!supported.CanRecover(s));
    }
    s.rpy[1] = -0.45;
    s.joint_pos[0] = -0.69;
    Require(!supported.CanRecover(s));
    s.joint_pos[0] = -0.75;
    s.joint_pos[3] = 1.0;
    Require(!supported.CanRecover(s));
    config["recovery_hip_margin"] = 0.2;
    config["damp_max_rear_pitch"] = 1.0;
    config["recovery_tilt_limits"] = YAML::Load("[0.42, 0.67]");
    const auto adjustable = behavior_manager::LoadSeatPosture(config, joints);
    s.joint_pos = {-0.61, 1.76, -0.62, 1.76};
    s.rpy = {0.40, -0.66, 0};
    Require(adjustable.CanRecover(s) && !adjustable.Seated(s));
    s.rpy[0] = 0.42;
    Require(!adjustable.CanRecover(s));
    s.rpy = {0, -0.67, 0};
    Require(!adjustable.CanRecover(s));
    s.rpy[1] = -0.1;
    Require(!adjustable.CanRecover(s));
    for (const auto &invalid : {"recovery_hip_margin: -0.1", "recovery_hip_margin: 0.21",
            "recovery_hip_margin: .nan", "damp_max_rear_pitch: .nan", "damp_max_rear_pitch: 1.1",
            "damp_max_rear_pitch: 0", "recovery_tilt_limits: [.inf, 0.65]", "recovery_tilt_limits: [0.35, 0.7]"}) {
        auto bad = YAML::Clone(config);
        for (const auto &item : YAML::Load(invalid)) bad[item.first.as<std::string>()] = item.second;
        bool rejected = false;
        try {
            behavior_manager::LoadSeatPosture(bad, joints);
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        Require(rejected);
    }
}

void TestSeatTargets() {
    using Vector = std::vector<double>;
    const behavior_manager::SeatPosture posture{{0, 2}, {1, 3}};
    const Vector seated{-1.2, 1.7, -1.2, 1.7}, standing{-0.3, 0.5, -0.3, 0.5};
    auto profile = YAML::Load("rl_entry_duration: 0.1");
    for (const auto *key : {"kp", "kd", "hold_kp", "hold_kd"}) profile[key] = Vector(4, 1);
    profile["hold"] = seated;
    for (bool rise : {false, true}) {
        const char *key = rise ? "rise" : "sit";
        Vector start = rise ? seated : standing, end = rise ? standing : seated;
        start.insert(start.begin(), 0);
        end.insert(end.begin(), 1);
        profile[key] = std::vector<Vector>{start, end};
        auto load = [&] {
            return behavior_manager::CreateSeatState(profile, posture, rise, Vector(4, -2), Vector(4, 2));
        };
        Require(load() != nullptr);
        auto reject = [&](const std::string &field) {
            try {
                load();
            } catch (const std::runtime_error &error) {
                Require(std::string(error.what()).find(field) != std::string::npos);
                return;
            }
            Require(false);
        };
        profile[key][1][rise ? 4 : 1] = rise ? 1.0 : -0.8;  // In limits but at the wrong posture boundary.
        reject(key);
        profile[key][1] = end;
        profile["hold"] = standing;
        reject("hold");
        profile["hold"] = seated;
    }
}

void TestEntry(bool bounded) {
    auto sensor = robot_base::RobotData::Create(2);
    sensor.joint_pos = {0.269196, -0.266339};
    const auto original = sensor.joint_pos;
    robot_base::Command request;
    behavior_manager::ControlOutput output;
    behavior_manager::FSM fsm;
    fsm.AddState(behavior_manager::StateName::POWER_OFF, behavior_manager::CreateStatePowerOff());
    fsm.AddState(behavior_manager::StateName::HOME, behavior_manager::CreateStateHome(
        {0.0, 0.0}, 1.0, 3.0, {20.0, 20.0}, {1.0, 1.0},
        bounded ? std::vector<double>{-0.2618, -0.2618} : std::vector<double>{},
        bounded ? std::vector<double>{0.2618, 0.2618} : std::vector<double>{}));
    fsm.SetDataPointers(&sensor, &request, &output);
    fsm.Init();
    fsm.ForceSwitch(behavior_manager::StateName::HOME, "offline test");
    Require(output.kp == std::vector<double>({0.0, 0.0}));
    Require(output.target_pos == (bounded ? std::vector<double>{0.2618, -0.2618} : original));
    for (int step = 0; step < 2100; ++step) {
        fsm.Step(0.002f, 0.02f);
        Require(sensor.joint_pos == original);
        for (std::size_t i = 0; i < 2; ++i) {
            Require(std::isfinite(output.target_pos[i]));
            if (bounded) Require(std::abs(output.target_pos[i]) <= 0.2618);
        }
    }
    Require(output.target_pos == std::vector<double>({0.0, 0.0}));
}

}  // namespace

int main() {
    TestSeatPosture();
    TestSeatTargets();
    TestEntry(true);
    TestEntry(false);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const auto &lower : std::vector<std::vector<double>>{{-1.0}, {nan, -1.0}, {0.1, -1.0}, {2.0, -1.0}}) {
        bool rejected = false;
        try {
            behavior_manager::CreateStateHome({0.0, 0.0}, 1.0, 3.0, {20.0, 20.0}, {1.0, 1.0}, lower, {1.0, 1.0});
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        Require(rejected);
    }
}
