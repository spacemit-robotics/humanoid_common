/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_policy_adapter.cpp
 * @brief 验证通用 motion tracker 从上层策略配置获取动态维度
 */

#include "behavior_manager.h"
#include "fake_planners.h"
#include "policy_adapter/policy_adapter.h"
#include "policy_adapter/sonic_planner.h"
#include "rl_test_model.h"
#include "transport_packet.h"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <cnpy.h>

namespace {

namespace fs = std::filesystem;
using behavior_manager::policy_adapter::Config;
using behavior_manager::policy_adapter::Create;
using behavior_manager::policy_adapter::LoadConfig;

// ZIP64 local headers; deflate the leading Unicode metadata and joint_pos so
// selective loads must skip by compressed size and decode the target array.
const char kZip64UnicodeNpz[] =
    "UEsDBBQAAAAIAAAAIQBVhn5qTwAAAJAAAAAPAAAAam9pbnRfbmFtZXMubnB5m+wX6hsQychQxlCtnpJa"
    "nFykbqWgbhNqpK6joJ6WX1RSlJgXn1+UkgoSd0vMKU4FihdnJBakAvkaRjqaOgq1ChQAriwGBgYDIAbR"
    "hkAMAFBLAwQtAAAACAAAACEAWCUWI///////////DQAUAGpvaW50X3Bvcy5ucHkBABAAkAAAAAAAAABU"
    "AAAAAAAAAJvsF+obEMnIUMZQrZ6SWpxcpG6loG6TZqKuo6Cell9UUpSYF59flJIKEndLzClOBYoXZyQW"
    "pAL5GkY6CkaaOgq1CmQDrrNnztiePeOzD4jtgOy9AFBLAwQtAAAAAAAAACEAT6Q8Ev//////////DQAU"
    "AGpvaW50X3ZlbC5ucHkBABAAkAAAAAAAAACQAAAAAAAAAJNOVU1QWQEAdgB7J2Rlc2NyJzogJzxmNCcs"
    "ICdmb3J0cmFuX29yZGVyJzogRmFsc2UsICdzaGFwZSc6ICgyLCAyKSwgfSAgICAgICAgICAgICAgICAg"
    "ICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAKAAAAAAAAAAAAAAAAAAAAAFBL"
    "AwQtAAAAAAAAACEAWkR+ev//////////DgAUAGJvZHlfcG9zX3cubnB5AQAQAJgAAAAAAAAAmAAAAAAA"
    "AACTTlVNUFkBAHYAeydkZXNjcic6ICc8ZjQnLCAnZm9ydHJhbl9vcmRlcic6IEZhbHNlLCAnc2hhcGUn"
    "OiAoMiwgMSwgMyksIH0gICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAg"
    "ICAgICAgICAgCgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAFBLAwQtAAAAAAAAACEA59O6Y///////////"
    "DwAUAGJvZHlfcXVhdF93Lm5weQEAEACgAAAAAAAAAKAAAAAAAAAAk05VTVBZAQB2AHsnZGVzY3InOiAn"
    "PGY0JywgJ2ZvcnRyYW5fb3JkZXInOiBGYWxzZSwgJ3NoYXBlJzogKDIsIDEsIDQpLCB9ICAgICAgICAg"
    "ICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgIAoAAIA/AAAAAAAAAAAA"
    "AAAAAACAPwAAAAAAAAAAAAAAAFBLAQIUAxQAAAAIAAAAIQBVhn5qTwAAAJAAAAAPAAAAAAAAAAAAAACA"
    "AQAAAABqb2ludF9uYW1lcy5ucHlQSwECLQMtAAAACAAAACEAWCUWI1QAAACQAAAADQAAAAAAAAAAAAAA"
    "gAF8AAAAam9pbnRfcG9zLm5weVBLAQItAy0AAAAAAAAAIQBPpDwSkAAAAJAAAAANAAAAAAAAAAAAAACA"
    "AQ8BAABqb2ludF92ZWwubnB5UEsBAi0DLQAAAAAAAAAhAFpEfnqYAAAAmAAAAA4AAAAAAAAAAAAAAIAB"
    "3gEAAGJvZHlfcG9zX3cubnB5UEsBAi0DLQAAAAAAAAAhAOfTumOgAAAAoAAAAA8AAAAAAAAAAAAAAIAB"
    "tgIAAGJvZHlfcXVhdF93Lm5weVBLBQYAAAAABQAFACwBAACXAwAAAAA";

// 输入为 SONIC G1 的 1762 维 reference_obs；Gather 输出跨越 joint_pos、
// joint_vel、future orientation 和末尾 padding 的 29 个探针值。
const char kSonicReferenceProbeOnnx[] =
    "CAg66gEKNQoNcmVmZXJlbmNlX29icwoHaW5kaWNlcxIGYWN0aW9uIgZHYXRoZXIqCwoEYXhp"
    "cxgBoAECEhVzb25pY19yZWZlcmVuY2VfcHJvYmUqRwgdEAc6OCAhwgLDAtkE3AThDeEN4Q3h"
    "DeEN4Q3hDeEN4Q3hDeEN4Q3hDeEN4Q3hDeEN4Q3hDeEN4Q3hDeENQgdpbmRpY2VzWiAKDXJl"
    "ZmVyZW5jZV9vYnMSDwoNCAESCQoCCAEKAwjiDVoVCgNvYnMSDgoMCAESCAoCCAEKAggDYhgK"
    "BmFjdGlvbhIOCgwIARIICgIIAQoCCB1CBAoAEA0";

// 输入为 v1_1 排布的 1751 维 reference_obs；Gather 取关节位置、速度、多帧朝向、
// 当前帧朝向、其余模式的置零区域和首尾各两个值。
const char kSonicV11ReferenceProbeOnnx[] =
    "CAgSADrtAQo1Cg1yZWZlcmVuY2Vfb2JzCgdpbmRpY2VzEgZhY3Rpb24iBkdhdGhlcioLCgRheGlzGAGgAQISGnNv"
    "bmljX3YxXzFfcmVmZXJlbmNlX3Byb2JlKkUIHRAHOjYEBaYCpwLIBMkEygTLBMwEzQTOBP4EgwWEBYUFhgWHBYgF"
    "iQWKBfkGjwfeDN8Mmg2bDdYNAANCB2luZGljZXNaIAoNcmVmZXJlbmNlX29icxIPCg0IARIJCgIIAQoDCNcNWhUK"
    "A29icxIOCgwIARIICgIIAQoCCANiGAoGYWN0aW9uEg4KDAgBEggKAggBCgIIHUIECgAQDQ";

// Official split-model interfaces: reference -> 64 tokens; 64 + 930 -> 29 actions.
const char kSonicEncoderProbeOnnx[] =
    "CAg62QEKOAoIb2JzX2RpY3QKB2luZGljZXMSDmVuY29kZWRfdG9rZW5zIgZHYXRoZXIqCwoEYXhpcxgBoAECEg1l"
    "bmNvZGVyX3Byb2JlKk8IQBAHOkAAAQIDBAUGBwgJCgsMDQ4PEBESExQVFhcYGRobHB0eHyAhIiMkJSYnKCkqKywt"
    "Li8wMTIzNDU2Nzg5Ojs8PT4/QgdpbmRpY2VzWhsKCG9ic19kaWN0Eg8KDQgBEgkKAggBCgMI4g1iIAoOZW5jb2Rl"
    "ZF90b2tlbnMSDgoMCAESCAoCCAEKAghAQgQKABAN";
const char kSonicDecoderProbeOnnx[] =
    "CAg6qAEKMAoIb2JzX2RpY3QKB2luZGljZXMSBmFjdGlvbiIGR2F0aGVyKgsKBGF4aXMYAaABAhINZGVjb2Rlcl9w"
    "cm9iZSouCB0QBzofABwdP0BdhQfhBwAAAAAAAAAAAAAAAAAAAAAAAAAAAEIHaW5kaWNlc1obCghvYnNfZGljdBIPCg0I"
    "ARIJCgIIAQoDCOIHYhgKBmFjdGlvbhIOCgwIARIICgIIAQoCCB1CBAoAEA0";

// The 1762-value input again, with the SMPL mode's fields spelled out. Tokens: 0-3 the mode field; 4-9 human
// joint values 0, 1, 2, 71, 72 and 719; 10-27 root orientations of frames 0, 1 and 9; 28, 29 and 63 the same
// inputs as above; 30-31 the ends of the wrist field; 32-61 joint 0 of every block of 29 before frame 10;
// 62 the last value before the human pose.
const char kSonicSmplEncoderProbeOnnx[] =
    "CAg6kwIKOAoIb2JzX2RpY3QKB2luZGljZXMSDmVuY29kZWRfdG9rZW5zIgZHYXRoZXIqCwoEYXhpcxgBoAECEhJzbXBs"
    "X2VuY29kZXJfcHJvYmUqgwEIQBAHOnQAAQIDmgebB5wH4QfiB+kM6gzrDOwM7QzuDO8M8AzxDPIM8wz0DPUMoA2hDaIN"
    "ow2kDaUNHB2mDeENBCE+W3iVAbIBzwHsAYkCpgLDAuAC/QKaA7cD1APxA44EqwTIBOUEggWfBbwF2QX2BZMGsAbNBpkH"
    "P0IHaW5kaWNlc1obCghvYnNfZGljdBIPCg0IARIJCgIIAQoDCOINYiAKDmVuY29kZWRfdG9rZW5zEg4KDAgBEggKAggB"
    "CgIIQEIECgAQDQ";
// The first 64 values of a 1751-value v1_1 input.
const char kSonicV11EncoderProbeOnnx[] =
    "CAg63gEKOAoIb2JzX2RpY3QKB2luZGljZXMSDmVuY29kZWRfdG9rZW5zIgZHYXRoZXIqCwoEYXhpcxgBoAECEhJ2MV8x"
    "X2VuY29kZXJfcHJvYmUqTwhAEAc6QAABAgMEBQYHCAkKCwwNDg8QERITFBUWFxgZGhscHR4fICEiIyQlJicoKSorLC0u"
    "LzAxMjM0NTY3ODk6Ozw9Pj9CB2luZGljZXNaGwoIb2JzX2RpY3QSDwoNCAESCQoCCAEKAwjXDWIgCg5lbmNvZGVkX3Rv"
    "a2VucxIOCgwIARIICgIIAQoCCEBCBAoAEA0";

// Opset 13, IR 8: repeat the four context frames to produce 64 qpos frames.
// Declares the planner's named inputs without requiring deployment model assets.
const char kPlannerContextRepeatOnnx[] =
    "CAg67QQKLQoTY29udGV4dF9tdWpvY29fcXBvcwoFc2hhcGUSBmZyYW1lcyIHUmVzaGFwZQokCgZm"
    "cmFtZXMKB3JlcGVhdHMSC211am9jb19xcG9zIgRUaWxlCiIKBWNvdW50Eg9udW1fcHJlZF9mcmFt"
    "ZXMiCElkZW50aXR5EhZwbGFubmVyX2NvbnRleHRfcmVwZWF0KhAIAxAHOgMBBCRCBXNoYXBlKhII"
    "AxAHOgMBEAFCB3JlcGVhdHMqDggBEAYqAUBCBWNvdW50WiYKE2NvbnRleHRfbXVqb2NvX3Fwb3MS"
    "DwoNCAESCQoCCAEKAwiQAVoYCgp0YXJnZXRfdmVsEgoKCAgBEgQKAggBWhIKBG1vZGUSCgoICAcS"
    "BAoCCAFaIAoSbW92ZW1lbnRfZGlyZWN0aW9uEgoKCAgBEgQKAggDWh4KEGZhY2luZ19kaXJlY3Rp"
    "b24SCgoICAESBAoCCANaGQoLcmFuZG9tX3NlZWQSCgoICAcSBAoCCAFaIQoTaGFzX3NwZWNpZmlj"
    "X3RhcmdldBIKCggIBxIECgIIAVonChlzcGVjaWZpY190YXJnZXRfcG9zaXRpb25zEgoKCAgBEgQK"
    "AggMWiYKGHNwZWNpZmljX3RhcmdldF9oZWFkaW5ncxIKCggIARIECgIIBFolChdhbGxvd2VkX3By"
    "ZWRfbnVtX3Rva2VucxIKCggIBxIECgIIC1oUCgZoZWlnaHQSCgoICAESBAoCCAFiIQoLbXVqb2Nv"
    "X3Fwb3MSEgoQCAESDAoCCAEKAghACgIIJGIdCg9udW1fcHJlZF9mcmFtZXMSCgoICAYSBAoCCAFC"
    "BAoAEA0";

// NumPy float32 [[1.2, -0.6], [1.4, -0.4]], stored in column-major order.
const char kColumnMajorJointTrajectoryNpz[] =
    "UEsDBBQAAAAAAAAAIQDr+0TZkAAAAJAAAAANABQAam9pbnRfcG9zLm5weQEAEACQAAAAAAAA"
    "AJAAAAAAAAAAk05VTVBZAQB2AHsnZGVzY3InOiAnPGY0JywgJ2ZvcnRyYW5fb3JkZXInOiBU"
    "cnVlLCAnc2hhcGUnOiAoMiwgMiksIH0gICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgI"
    "CAgICAgICAgICAgICAgICAgICAgICAgICAgICAgIAqamZk/MzOzP5qZGb/NzMy+UEsBAhQDFA"
    "AAAAAAAAAhAOv7RNmQAAAAkAAAAA0AAAAAAAAAAAAAAIABAAAAAGpvaW50X3Bvcy5ucHlQSwUG"
    "AAAAAAEAAQA7AAAAzwAAAAAA";

std::vector<unsigned char> DecodeBase64(const std::string &encoded) {
    static const char kAlphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::vector<unsigned char> decoded;
    uint32_t accumulator = 0;
    int bits = -8;
    for (const char character : encoded) {
        const char *position = std::strchr(kAlphabet, character);
        if (!position) {
            throw std::runtime_error("测试 NPZ 的 base64 数据非法");
        }
        accumulator = (accumulator << 6) |
            static_cast<uint32_t>(position - kAlphabet);
        bits += 6;
        if (bits >= 0) {
            decoded.push_back(static_cast<unsigned char>(
                (accumulator >> bits) & 0xffU));
            bits -= 8;
        }
    }
    return decoded;
}

class TempReference {
public:
    TempReference(const std::string &name, const std::string &contents) {
        const auto nonce = std::chrono::steady_clock::now()
            .time_since_epoch().count();
        path_ = fs::temp_directory_path() /
            (name + "_" + std::to_string(nonce) + ".csv");
        std::ofstream output(path_);
        if (!output) {
            throw std::runtime_error("无法创建临时参考动作");
        }
        output << contents;
    }

    ~TempReference() {
        std::error_code error;
        fs::remove(path_, error);
    }

    const fs::path &Path() const { return path_; }

private:
    fs::path path_;
};

class TempNpzReference {
public:
    TempNpzReference() {
        const auto nonce = std::chrono::steady_clock::now()
            .time_since_epoch().count();
        path_ = fs::temp_directory_path() /
            ("mjlab_zip64_unicode_" + std::to_string(nonce) + ".npz");
        std::ofstream output(path_, std::ios::binary);
        if (!output) {
            throw std::runtime_error("无法创建临时 NPZ 参考动作");
        }
        const auto bytes = DecodeBase64(kZip64UnicodeNpz);
        output.write(reinterpret_cast<const char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
        if (!output) {
            throw std::runtime_error("无法写入临时 NPZ 参考动作");
        }
    }

    ~TempNpzReference() {
        std::error_code error;
        fs::remove(path_, error);
    }

    const fs::path &Path() const { return path_; }

private:
    fs::path path_;
};

class TempJointTrajectory {
public:
    explicit TempJointTrajectory(bool column_major = false) {
        const auto nonce = std::chrono::steady_clock::now()
            .time_since_epoch().count();
        path_ = fs::temp_directory_path() /
            ("joint_trajectory_" + std::to_string(nonce) + ".npz");
        if (column_major) {
            const auto bytes = DecodeBase64(kColumnMajorJointTrajectoryNpz);
            std::ofstream output(path_, std::ios::binary);
            output.write(reinterpret_cast<const char *>(bytes.data()),
                static_cast<std::streamsize>(bytes.size()));
            if (!output) {
                throw std::runtime_error("无法写入列优先 NPZ 参考动作");
            }
            return;
        }
        const std::vector<float> joint_pos = {
            1.2F, -0.6F,
            1.4F, -0.4F,
        };
        const std::vector<std::size_t> shape = {2, 2};
        cnpy::npz_save(path_.string(), "joint_pos",
            joint_pos.data(), shape, "w");
    }

    ~TempJointTrajectory() {
        std::error_code error;
        fs::remove(path_, error);
    }

    const fs::path &Path() const { return path_; }

private:
    fs::path path_;
};

class TempSonicReference {
public:
    explicit TempSonicReference(int joint_count,
        double position_scale = 0.01,
        double velocity_scale = 0.02)
        : joint_count_(joint_count) {
        const auto nonce = std::chrono::steady_clock::now()
            .time_since_epoch().count();
        path_ = fs::temp_directory_path() /
            ("sonic_reference_" + std::to_string(nonce));
        fs::create_directories(path_);
        WriteJointCsv(
            path_ / "joint_pos.csv", "joint_", position_scale);
        WriteJointCsv(
            path_ / "joint_vel.csv", "joint_vel_", velocity_scale);

        std::ofstream body_quat(path_ / "body_quat.csv");
        if (!body_quat) {
            throw std::runtime_error("无法创建 SONIC 四元数参考动作");
        }
        body_quat << "body_0_w,body_0_x,body_0_y,body_0_z\n"
                << "1,0,0,0\n"
                << "1,0,0,0\n";
    }

    ~TempSonicReference() {
        std::error_code error;
        fs::remove_all(path_, error);
    }

    const fs::path &Path() const { return path_; }

private:
    void WriteJointCsv(const fs::path &path,
        const std::string &prefix,
        double scale) {
        std::ofstream output(path);
        if (!output) {
            throw std::runtime_error("无法创建 SONIC 关节参考动作");
        }
        for (int joint = 0; joint < joint_count_; ++joint) {
            if (joint > 0) {
                output << ',';
            }
            output << prefix << joint;
        }
        output << '\n';
        for (int frame = 0; frame < 2; ++frame) {
            for (int joint = 0; joint < joint_count_; ++joint) {
                if (joint > 0) {
                    output << ',';
                }
                output << scale * (frame + joint);
            }
            output << '\n';
        }
    }

    int joint_count_ = 0;
    fs::path path_;
};

class TempSonicOnnx {
public:
    explicit TempSonicOnnx(const char *encoded = kSonicReferenceProbeOnnx) {
        const auto nonce = std::chrono::steady_clock::now()
            .time_since_epoch().count();
        path_ = fs::temp_directory_path() /
            ("sonic_reference_probe_" + std::to_string(nonce) + ".onnx");
        std::ofstream output(path_, std::ios::binary);
        if (!output) {
            throw std::runtime_error("无法创建 SONIC 测试 ONNX");
        }
        const auto bytes = DecodeBase64(encoded);
        output.write(reinterpret_cast<const char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
        if (!output) {
            throw std::runtime_error("无法写入 SONIC 测试 ONNX");
        }
    }

    ~TempSonicOnnx() {
        std::error_code error;
        fs::remove(path_, error);
    }

    const fs::path &Path() const { return path_; }

private:
    fs::path path_;
};

void Require(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

rl_policy::PolicyExecutorConfig MakeTwoDofPolicyConfig() {
    rl_policy::PolicyExecutorConfig config;
    config.rl_default_pos = {0.0, 0.0};
    config.action_joint_index = {1, 0};
    return config;
}

robot_base::RobotData MakeTwoDofRobot() {
    robot_base::RobotData robot;
    robot.num_dof = 2;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos = {0.1, -0.2};
    robot.joint_vel = {0.3, -0.4};
    return robot;
}

rl_policy::PolicyExecutorConfig MakeSonicPolicyConfig(int joint_count) {
    rl_policy::PolicyExecutorConfig config;
    // Synthetic probes check adapter semantics without requiring K3 accelerator cores.
    config.runtime.provider = "cpu";
    config.rl_default_pos.assign(joint_count, 0.0);
    for (int joint = 0; joint < joint_count; ++joint) {
        config.action_joint_index.push_back(joint);
    }
    return config;
}

rl_policy::PolicyExecutorConfig MakeSonicProbePolicyConfig(
    int joint_count,
    const fs::path &model_path) {
    auto config = MakeSonicPolicyConfig(joint_count);
    config.model_path = model_path.string();
    config.action_scale = {1.0};
    config.strict_obs_dim_check = true;
    config.obs_segments.emplace_back();
    config.obs_segments.back().terms = {"gravity"};

    rl_policy::ModelInputBindingConfig input;
    input.name = "reference_obs";
    input.source = rl_policy::ModelInputSource::EXTERNAL;
    config.model_io.inputs.push_back(input);
    input.name = "obs";
    input.source = rl_policy::ModelInputSource::OBSERVATION;
    config.model_io.inputs.push_back(input);

    rl_policy::ModelOutputBindingConfig output;
    output.name = "action";
    output.target = rl_policy::ModelOutputTarget::ACTION;
    config.model_io.outputs.push_back(output);
    return config;
}

void TestBfmVelocitySmoothing() {
    const TempReference latent("bfm_stand", std::string(sizeof(float), '\0'));
    Config config;
    config.type = "bfm_zero";
    config.reference_motion_catalog.default_action = "stand";
    auto &entry = config.reference_motion_catalog.actions.emplace_back();
    entry.name = "stand";
    entry.file = latent.Path().string();
    auto &bfm = config.bfm_zero;
    bfm.latent_term = "z";
    bfm.previous_action_term = "previous";
    bfm.action_multiplier = 1;
    bfm.handoff_max_tilt = bfm.handoff_max_gyro = bfm.handoff_settle_s = 0.5;
    rl_policy::PolicyExecutorConfig policy;
    policy.action_joint_index = {1, 0};
    policy.action_blend_ratio = 1;
    policy.clip_actions = {1};
    policy.custom_array_dims = {{"z", 1}, {"previous", 2}};
    auto adapter = Create(config, policy);
    const auto robot = robot_base::RobotData::Create(2);
    auto check = [&](double time, double raw, double expected) {
        std::vector<double> velocity{3, raw};
        adapter->FilterObservationVelocity(time, 0.02, velocity);
        Require(velocity[0] == 3 && velocity[1] == expected, "Incorrect BFM velocity observation");
    };
    adapter->Reset(robot);
    check(0, 4, 4);
    check(0.02, -4, -4);  // No opt-in.
    bfm.velocity_smoothing_joint = 1;
    adapter = Create(config, policy);
    adapter->Reset(robot);
    check(0, 4, 4);
    check(0.02, -4, 0);
    check(0.04, 4, 0);
    check(0.06, -4, 0);
    check(0.08, 0, -1);
    check(0.12, 6, 6);  // Missed a sample.
    check(0.14, 2, 4);
    check(0.16, 2, 3);
    check(0.18, 2, 2);
    adapter->Reset(robot);
    check(0.20, -8, -8);
    check(0.10, 1, 1);  // Device clock restarted.
}

void TestHistoryActorCommands() {
    const TempSonicOnnx gait_model(
        "CAg6cQoXCgNjbWQSBmFjdGlvbiIISWRlbnRpdHkSDWNvbW1hbmRfcHJvYmVaFQoDY21kEg4K"
        "DAgBEggKAggBCgIICFoWCgNvYnMSDwoNCAESCQoCCAEKAwiWAWIYCgZhY3Rpb24SDgoMCAESCAoCCAEKAggIQgQKABAN");
    auto policy_config = MakeSonicProbePolicyConfig(8, gait_model.Path());
    policy_config.model_io.inputs[0].name = "cmd";
    policy_config.obs_segments[0].terms = {"history"};
    policy_config.custom_array_dims = {{"history", 150}};
    Config config;
    config.type = "history_actor";
    auto &s = config.history_actor;
    s.command_type = "gait";
    s.observation_term = "history";
    s.command_input = "cmd";
    s.history_frames = 5;
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    auto adapter = Create(config, policy_config);
    auto robot = robot_base::RobotData::Create(8);
    robot.base_quat = {1, 0, 0, 0};
    adapter->Reset(robot);
    adapter->SelectExecutor({}, policy);
    adapter->PrepareInputs(robot, 0, policy);
    std::vector<double> action;
    policy.Infer(Eigen::VectorXf::Zero(150), action);
    Require(std::abs(action[0] - 1) < 1e-6 && std::abs(action[1] - 1) < 1e-6 &&
        std::abs(action[4] + 1) < 1e-6, "Standing must zero frequency before centering the gait command");
    adapter->SelectExecutor({0.5, 0, 0}, policy);
    adapter->PrepareInputs(robot, 0.02, policy);
    policy.Infer(Eigen::VectorXf::Zero(150), action);
    Require(std::abs(action[4]) < 1e-6 && std::abs(action[5] - 0.1) < 1e-6,
        "Walking gait frequency/velocity command mismatch");

    const TempSonicOnnx root_model(
        "CAg6bgoXCgNjbWQSBmFjdGlvbiIISWRlbnRpdHkSCnJvb3RfcHJvYmVaFQoDY21kEg4KDAgB"
        "EggKAggBCgIICloWCgNvYnMSDwoNCAESCQoCCAEKAwi0AWIYCgZhY3Rpb24SDgoMCAESCAoCCAEKAggKQgQKABAN");
    const TempReference default_latent("default_latent", "0,0,0,0,0,0,0,0,0,0\n");
    const TempReference root_latent("root_latent", "0,0,0,0.78,1,0,0,0\n");
    policy_config = MakeSonicProbePolicyConfig(10, root_model.Path());
    policy_config.model_io.inputs[0].name = "cmd";
    policy_config.obs_segments[0].terms = {"history"};
    policy_config.custom_array_dims = {{"history", 180}};
    policy_config.action_scale[0] = 0.0;
    policy.Init(policy_config);
    s.command_type = "latent";
    s.motions = {{"standby", "", default_latent.Path().string()},
        {"root", root_model.Path().string(), root_latent.Path().string(), true, root_latent.Path().string()}};
    adapter = Create(config, policy_config);
    robot = robot_base::RobotData::Create(10);
    robot.base_quat = {1, 0, 0, 0};
    adapter->Reset(robot);
    const auto require_status = [&]() {
        robot_base::ControlStatus status;
        status.mode = robot_base::ControlMode::RL;
        status.active_policy = "dance";
        status.interaction = adapter->GetInteractionStatus();
        Require(transport::CanEncodeStatus(status, {}), "Dance metadata must never block the status heartbeat");
    };
    // Exhibition failure: RT alone cancelled standby before any dance started.
    for (uint64_t sequence = 1; sequence < 4; ++sequence) {
        adapter->HandleInteractionRequest({sequence, robot_base::InteractionRequest::Operation::CANCEL, ""}, 0);
        for (int frame = 0; frame < 40; ++frame) {
            auto &selected = adapter->SelectExecutor({}, policy);
            adapter->PrepareInputs(robot, frame * s.dt, selected);
            require_status();
            Require(adapter->GetInteractionStatus().phase == robot_base::InteractionStatus::Phase::IDLE &&
                adapter->GetInteractionStatus().request_accepted && adapter->ReadyForPolicySwitch(),
                "Idle cancellation must stay ready and acknowledge the request");
        }
    }
    // A start cancelled before decoder selection must not leave a phantom dance.
    adapter->HandleInteractionRequest({4, robot_base::InteractionRequest::Operation::START, "root"}, 0);
    adapter->HandleInteractionRequest({5, robot_base::InteractionRequest::Operation::CANCEL, ""}, 0);
    adapter->SelectExecutor({}, policy);
    require_status();
    Require(adapter->ReadyForPolicySwitch(), "Pending start cancellation must stay in standby");
    adapter->Reset(robot);
    robot_base::InteractionRequest request;
    request.sequence = 1;
    request.action = "root";
    request.operation = robot_base::InteractionRequest::Operation::START;
    adapter->HandleInteractionRequest(request, 0);
    auto &root_executor = adapter->SelectExecutor({}, policy);
    adapter->PrepareInputs(robot, 0, root_executor);
    root_executor.Infer(Eigen::VectorXf::Zero(180), action);
    Require(action.size() == 10 && std::abs(action[4] - 1) < 1e-6 &&
        std::abs(action[7] - 1) < 1e-6, "Root command identity rotation/order mismatch");
    action.assign(10, 1.0);
    adapter->OnAction(action);
    Require(action[0] == 0, "Decoder switch must start from the last composed output");
    robot.base_pos[0] = 2;
    robot.base_quat = {std::cos(0.1), std::sin(0.1), 0, 0};
    adapter->PrepareInputs(robot, 0.02, root_executor);
    root_executor.Infer(Eigen::VectorXf::Zero(180), action);
    Require(std::abs(action[1] + 1) < 1e-6 && std::abs(action[3]) < 1e-6 &&
        std::abs(action[9] + std::sin(0.2)) < 1e-6, "Root XY clip/zero Z/orientation error mismatch");
    action.assign(10, 1.0);
    adapter->OnAction(action);
    const auto last_output = action;
    request.sequence = 2;
    request.operation = robot_base::InteractionRequest::Operation::CANCEL;
    adapter->HandleInteractionRequest(request, 0.02);
    auto &standby_executor = adapter->SelectExecutor({}, policy);
    adapter->PrepareInputs(robot, 0.04, standby_executor);
    action.assign(10, 2.0);
    adapter->OnAction(action);
    Require(action == last_output, "Cancellation during blending must preserve output continuity");
    // Repeated lease-clear cancellations must not perpetually restart BLEND_OUT.
    for (uint64_t sequence = 3; sequence < 43; ++sequence) {
        adapter->HandleInteractionRequest({sequence, robot_base::InteractionRequest::Operation::CANCEL, ""}, 0);
        auto &selected = adapter->SelectExecutor({}, policy);
        adapter->PrepareInputs(robot, sequence * s.dt, selected);
        require_status();
    }
    Require(adapter->ReadyForPolicySwitch(), "Repeated cancellation must finish returning to standby");

    s.motions.back().mask_root_position = true;
    adapter = Create(config, policy_config);
    robot.base_pos = {0, 0, 0};
    robot.base_quat = {1, 0, 0, 0};
    adapter->Reset(robot);
    request.sequence = 1;
    request.operation = robot_base::InteractionRequest::Operation::START;
    adapter->HandleInteractionRequest(request, 0);
    auto &masked_executor = adapter->SelectExecutor({}, policy);
    adapter->PrepareInputs(robot, 0, masked_executor);
    robot.base_pos[0] = 2;
    robot.base_quat = {std::cos(0.1), std::sin(0.1), 0, 0};
    adapter->PrepareInputs(robot, 0.02, masked_executor);
    masked_executor.Infer(Eigen::VectorXf::Zero(180), action);
    Require(action[1] == 0 && action[2] == 0 && action[3] == 0 &&
        std::abs(action[9] + std::sin(0.2)) < 1e-6,
        "Position mask must zero translation but preserve orientation feedback");

    const TempReference clip_latent("clip_latent",
        "9,0,0,0,0,0,0,0,0,0\n1,0,0,0,0,0,0,0,0,0\n"
        "2,0,0,0,0,0,0,0,0,0\n8,0,0,0,0,0,0,0,0,0\n");
    s.transition_duration = s.dt;
    s.motions = {{"standby", "", default_latent.Path().string()},
        {"clip", root_model.Path().string(), clip_latent.Path().string()}};
    s.motions.back().start_time = 0.02;
    s.motions.back().end_time = 0.06;
    adapter = Create(config, policy_config);
    adapter->Reset(robot);
    request.action = "clip";
    adapter->HandleInteractionRequest(request, 0);
    for (int step = 0; step < 3; ++step) {
        auto &selected = adapter->SelectExecutor({}, policy);
        adapter->PrepareInputs(robot, step * s.dt, selected);
        selected.Infer(Eigen::VectorXf::Zero(180), action);
        Require(std::abs(action[0] - step) < 1e-6,
            "Playback must blend into the cropped start and exclude frames outside the interval");
    }
    for (int step = 3; step < 5; ++step) {
        auto &selected = adapter->SelectExecutor({}, policy);
        adapter->PrepareInputs(robot, step * s.dt, selected);
    }
    Require(adapter->ReadyForPolicySwitch() && adapter->GetInteractionStatus().phase ==
        robot_base::InteractionStatus::Phase::FINISHED, "Clipped motion must return to standby");
    s.motions.back().end_time = 0.1;
    bool rejected = false;
    try {
        adapter = Create(config, policy_config);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    Require(rejected, "Playback interval outside the CSV must be rejected");
}

void TestProtomotionsDynamicDimensions() {
    const TempReference reference("protomotions_reference",
        "1,0,0,0,1,0,0,0,1,0.1,-0.2,0.3,-0.4\n");
    Config config;
    config.type = "protomotions";
    config.reference_file = reference.Path().string();
    config.future_steps = {1, 3};
    config.anchor_waist_joint_indices = {0, 1, 0};

    auto adapter = Create(config, MakeTwoDofPolicyConfig());
    Require(adapter && std::string(adapter->Type()) == "protomotions",
        "未创建 ProtoMotions adapter");
    adapter->Reset(MakeTwoDofRobot());
}

void TestMjlabZip64AndUnicodeMetadata() {
    const TempNpzReference reference;
    Config config;
    config.type = "mjlab";
    config.reference_file = reference.Path().string();
    config.anchor_body_index = 0;
    config.anchor_yaw_align = false;

    auto adapter = Create(config, MakeTwoDofPolicyConfig());
    Require(adapter && std::string(adapter->Type()) == "mjlab",
        "未创建兼容 ZIP64 的 MJLab adapter");
    adapter->Reset(MakeTwoDofRobot());
}

void TestMjlabReferenceResidualAction() {
    const TempNpzReference reference;
    Config config;
    config.type = "mjlab";
    config.reference_file = reference.Path().string();
    config.anchor_body_index = 0;
    config.anchor_yaw_align = false;
    config.reference_action.joint_indices = {0, 1};
    config.reference_action.residual_scale = 0.1;
    config.reference_action.residual_clip = 0.5;

    auto policy_config = MakeTwoDofPolicyConfig();
    policy_config.rl_default_pos = {0.5, -0.25};
    policy_config.action_scale = {0.5, 0.25};
    auto adapter = Create(config, policy_config);
    adapter->Reset(MakeTwoDofRobot());

    std::vector<double> action = {1.0, -1.0};
    bool rejected_missing_sample = false;
    try {
        adapter->OnAction(action);
    } catch (const std::runtime_error &) {
        rejected_missing_sample = true;
    }
    Require(rejected_missing_sample,
        "MJLab reference_action 未拒绝缺少参考采样的 action");

    rl_policy::PolicyExecutor policy;
    adapter->PrepareInputs(MakeTwoDofRobot(), 0.0, policy);
    action = {1.0, -1.0};
    adapter->OnAction(action);
    Require(std::abs(action[0] - 0.2) < 1.0e-6,
        "MJLab reference_action 未正确映射关节 1");
    Require(std::abs(action[1] + 1.8) < 1.0e-6,
        "MJLab reference_action 未正确映射关节 0");

    // 50 Hz 参考在 10 ms 时位于两帧中点，验证输出合成复用的正是
    // 当前 observation 所采样的插值参考，而不是上一帧或下一帧。
    adapter->PrepareInputs(MakeTwoDofRobot(), 0.01, policy);
    action = {0.0, 0.0};
    adapter->OnAction(action);
    Require(std::abs(action[0] - 0.2) < 1.0e-6,
        "MJLab reference_action 未使用当前插值参考映射关节 1");
    Require(std::abs(action[1] + 1.4) < 1.0e-6,
        "MJLab reference_action 未使用当前插值参考映射关节 0");

    Config passthrough_config = config;
    passthrough_config.reference_action.joint_indices.clear();
    auto passthrough = Create(passthrough_config, policy_config);
    std::vector<double> passthrough_action = {0.3, -0.4};
    passthrough->OnAction(passthrough_action);
    Require(passthrough_action == std::vector<double>({0.3, -0.4}),
        "未配置 reference_action 时不应改写 action");
}

void TestMjlabOriginAlignment() {
    const TempNpzReference reference;
    const auto &bytes = behavior_manager::testing::kIdentityModel;
    const TempReference model("position_probe", std::string(
        reinterpret_cast<const char *>(bytes), sizeof(bytes)));
    rl_policy::PolicyExecutorConfig policy_config;
    policy_config.runtime.provider = "cpu";
    policy_config.model_path = model.Path().string();
    policy_config.rl_default_pos = {0, 0, 0};
    policy_config.action_scale = {1};
    rl_policy::ModelInputBindingConfig input;
    input.name = "obs";
    input.source = rl_policy::ModelInputSource::OBSERVATION;
    policy_config.model_io.inputs.push_back(input);
    rl_policy::ModelOutputBindingConfig output;
    output.name = "action";
    output.target = rl_policy::ModelOutputTarget::ACTION;
    policy_config.model_io.outputs.push_back(output);
    policy_config.custom_array_dims = {{"motion_anchor_pos_b", 3}};
    policy_config.obs_segments.emplace_back();
    policy_config.obs_segments.back().terms = {"motion_anchor_pos_b"};
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    Config config;
    config.type = "mjlab";
    config.reference_file = reference.Path().string();
    config.anchor_body_index = 0;
    config.anchor_xy_align = true;
    auto adapter = Create(config, MakeTwoDofPolicyConfig());
    auto robot = MakeTwoDofRobot();
    robot.base_pos = {2.0, -3.0, 0.8};
    robot.base_quat = {std::cos(0.3), 0, 0, std::sin(0.3)};
    adapter->Reset(robot);
    Eigen::VectorXf observation;
    auto sample = [&]() {
        adapter->PrepareInputs(robot, 0, policy);
        policy.AssembleObs({}, {}, 0, 0, 0, {0, 0, 0}, {0, 0, 0},
            robot.base_quat, {}, 0.02, observation);
    };
    sample();
    Require(std::abs(observation[0]) < 1e-6 && std::abs(observation[1]) < 1e-6 &&
        std::abs(observation[2] + 0.8) < 1e-6,
        "entry alignment must remove XY translation while preserving reference height");
    robot.base_pos[0] += std::cos(0.6) * 0.1;
    robot.base_pos[1] += std::sin(0.6) * 0.1;
    sample();
    Require(std::abs(observation[0] + 0.1) < 1e-6 && std::abs(observation[1]) < 1e-6,
        "reference origin must remain fixed after entry, with errors in the current body frame");
    config.anchor_xy_align = false;
    adapter = Create(config, MakeTwoDofPolicyConfig());
    adapter->Reset(robot);
    sample();
    Require(observation.head<2>().norm() > 3,
        "disabled alignment must preserve the absolute-reference behavior");
}

void TestMjlabReferenceActionYaml() {
    const TempReference yaml("mjlab_reference_action_yaml",
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      reference_action_policy:\n"
        "        policy_adapter:\n"
        "          type: mjlab\n"
        "          reference_file: motion.npz\n"
        "          anchor_xy_align: true\n"
        "          reference_action:\n"
        "            joint_indices: [0, 1]\n"
        "            residual_scale: 0.0\n"
        "            residual_clip: 0.75\n");
    const auto config = LoadConfig(
        yaml.Path().string(), "reference_action_policy",
        fs::temp_directory_path().string());
    Require(config.anchor_xy_align, "MJLab anchor_xy_align was not loaded");
    Require(config.reference_action.joint_indices ==
            std::vector<int>({0, 1}),
        "未加载 reference_action.joint_indices");
    Require(std::abs(config.reference_action.residual_scale) < 1.0e-12,
        "未加载 reference_action.residual_scale");
    Require(std::abs(config.reference_action.residual_clip - 0.75) < 1.0e-12,
        "未加载 reference_action.residual_clip");
}

void TestManualReferencePlayback() {
    const TempNpzReference reference;
    Config config;
    config.type = "mjlab";
    config.reference_file = reference.Path().string();
    config.anchor_body_index = 0;
    config.manual_start = true;
    // 测试夹具借用 reference_action 读回当前采样位置。
    config.reference_action.joint_indices = {0, 1};
    auto policy_config = MakeTwoDofPolicyConfig();
    policy_config.action_scale = {1.0};
    auto adapter = Create(config, policy_config);
    const auto robot = MakeTwoDofRobot();
    rl_policy::PolicyExecutor policy;
    auto check_position = [&](double elapsed, double position) {
        adapter->PrepareInputs(robot, elapsed, policy);
        std::vector<double> action(2, 0.0);
        adapter->OnAction(action);
        Require(std::abs(action[1] - position) < 1.0e-6,
            "手动参考播放位置不符");
    };

    adapter->Reset(robot);
    check_position(0.0, 0.1);
    check_position(100.0, 0.1);
    Require(adapter->GetInteractionStatus().progress == 0.0F, "standby advanced playback progress");
    Require(adapter->ReadyForPolicySwitch() && !adapter->PlaybackFinished(),
        "manual standby must permit handoff without reporting motion completion");
    Require(!adapter->StartPlayback(-1.0), "接受了负开始时间");
    Require(adapter->StartPlayback(100.0), "首次开始失败");
    Require(!adapter->StartPlayback(101.0), "重复开始重置了参考时钟");
    check_position(100.01, 0.15);
    Require(std::abs(adapter->GetInteractionStatus().progress - 0.5F) < 1.0e-5F,
        "reference playback progress did not follow the sampled frames");
    Require(!adapter->ReadyForPolicySwitch(), "active reference handed off before completion");
    check_position(101.0, 0.2);
    Require(adapter->GetInteractionStatus().progress == 1.0F, "completed reference progress is not one");
    Require(adapter->ReadyForPolicySwitch() && adapter->PlaybackFinished(),
        "finished manual reference did not permit handoff");
    adapter->Reset(robot);
    check_position(200.0, 0.1);
    Require(adapter->GetInteractionStatus().progress == 0.0F, "reset retained old playback progress");

    config.manual_start = false;
    adapter = Create(config, policy_config);
    adapter->Reset(robot);
    Require(!adapter->StartPlayback(10.0), "自动策略接受了手动开始");
    check_position(0.01, 0.15);

    config.loop = true;
    adapter = Create(config, policy_config);
    adapter->Reset(robot);
    adapter->PreparePolicySwitch(true, 0.01);
    check_position(0.01, 0.15);
    Require(!adapter->ReadyForPolicySwitch(), "loop handoff interrupted the current cycle");
    adapter->PreparePolicySwitch(true, 0.05);
    check_position(0.05, 0.2);
    Require(adapter->ReadyForPolicySwitch() && !adapter->PlaybackFinished(),
        "loop did not hold its end frame for the requested handoff");
    adapter->PreparePolicySwitch(false, 0.05);
    check_position(0.05, 0.2);
    Require(adapter->ReadyForPolicySwitch(), "cancelled handoff jumped away from the held end frame");

    for (const std::string mode : {"auto", "manual", "invalid"}) {
        const TempReference yaml("manual_start_config",
            "rl_policy:\n  onnx_infer:\n    policies:\n      probe:\n"
            "        policy_adapter:\n          type: mjlab\n"
            "          reference_file: motion.npz\n          start_mode: " + mode + "\n");
        bool rejected = false;
        try {
            const auto parsed = LoadConfig(
                yaml.Path().string(), "probe", "/tmp");
            Require(parsed.manual_start == (mode == "manual"),
                "start_mode 解析错误");
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        Require(rejected == (mode == "invalid"),
            "start_mode 非法值校验错误");
    }

    config.type = "sonic";
    config.manual_start = true;
    bool rejected = false;
    try {
        (void)Create(config, policy_config);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    Require(rejected, "未拒绝不支持手动开始的适配器");
    std::cout << "manual reference playback: PASS" << std::endl;
}

void TestSonicReferenceAndConfig() {
    constexpr int kTestJointCount = 7;
    const TempSonicReference reference(kTestJointCount);
    const TempSonicReference second_reference(kTestJointCount, 0.1, 0.2);
    Config config;
    config.type = "sonic";
    config.reference_file = reference.Path().string();
    config.future_frames = 3;
    config.future_step = 2;

    auto adapter = Create(config, MakeSonicPolicyConfig(kTestJointCount));
    Require(adapter && std::string(adapter->Type()) == "sonic",
        "未创建 SONIC adapter");

    robot_base::RobotData robot;
    robot.num_dof = kTestJointCount;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos.assign(kTestJointCount, 0.0);
    robot.joint_vel.assign(kTestJointCount, 0.0);
    adapter->Reset(robot);

    Config invalid = config;
    invalid.future_step = 0;
    bool rejected_wrong_window = false;
    try {
        static_cast<void>(Create(
            invalid, MakeSonicPolicyConfig(kTestJointCount)));
    } catch (const std::runtime_error &) {
        rejected_wrong_window = true;
    }
    Require(rejected_wrong_window,
        "SONIC 未拒绝非法的未来窗口");

    const TempReference yaml("sonic_adapter_yaml",
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      sonic:\n"
        "        policy_adapter:\n"
        "          type: sonic\n"
        "          reference_file: " + reference.Path().string() + "\n"
        "          future_frames: 10\n"
        "          future_step: 5\n");
    const auto loaded = LoadConfig(yaml.Path().string(), "sonic",
        fs::temp_directory_path().string());
    Require(loaded.future_frames == 10 && loaded.future_step == 5,
        "未加载 SONIC future window 配置");

    const TempReference catalog_yaml("sonic_catalog_yaml",
        "sonic_actions:\n"
        "  action_names: [idle, gesture]\n"
        "  default_action: idle\n"
        "  transition_duration: 0.4\n"
        "  actions:\n"
        "    idle:\n"
        "      file: " + reference.Path().string() + "\n"
        "    gesture:\n"
        "      file: " + second_reference.Path().string() + "\n"
        "      playback_speed: 0.5\n"
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      sonic:\n"
        "        policy_adapter:\n"
        "          type: sonic\n"
        "          catalog: sonic_actions\n"
        "          future_frames: 10\n"
        "          future_step: 5\n");
    const auto catalog = LoadConfig(catalog_yaml.Path().string(), "sonic",
        fs::temp_directory_path().string());
    Require(catalog.reference_motion_catalog.actions.size() == 2 &&
            catalog.reference_motion_catalog.default_action == "idle" &&
            std::abs(catalog.reference_motion_catalog.transition_duration -
                0.4) < 1.0e-12 &&
            std::abs(catalog.reference_motion_catalog.actions[1]
                .playback_speed - 0.5) < 1.0e-12 &&
            catalog.reference_file == reference.Path().string(),
        "未正确加载 SONIC 多动作目录");
}

// YAML for a SONIC tracker with a standby catalog; `planners` is appended to motion_planners
// and `adapter` to the tracker's policy_adapter node.
std::string SonicPlannerYaml(const fs::path &reference,
    const std::string &planners, const std::string &adapter, const std::string &threads = "") {
    return "robot_base:\n"
        "  num_dof: 29\n" + threads +
        "motion_planners:\n" + planners +
        "sonic_actions:\n"
        "  action_names: [idle]\n"
        "  default_action: idle\n"
        "  actions:\n"
        "    idle: {file: " + reference.string() + "}\n"
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      tracker:\n"
        "        policy_adapter:\n"
        "          type: sonic\n"
        "          catalog: sonic_actions\n"
        "          future_frames: 10\n"
        "          future_step: 5\n" + adapter;
}

bool LoadConfigRejected(const std::string &name, const std::string &yaml, const std::string &policy = "tracker") {
    const TempReference file(name, yaml);
    try {
        static_cast<void>(LoadConfig(file.Path().string(), policy, fs::temp_directory_path().string()));
    } catch (const std::runtime_error &) {
        return true;
    }
    return false;
}

void TestActionReferencePaths() {
    using behavior_manager::policy_adapter::ResolveActionReference;
    const TempSonicReference robot(2);
    const TempNpzReference outside;
    const auto root = robot.Path().string();
    const auto file = fs::canonical(robot.Path() / "joint_pos.csv").string();
    Require(ResolveActionReference(root, "./joint_pos.csv") == file &&
            ResolveActionReference(root, file) == file,
        "menu references must resolve relative and absolute paths inside the robot directory");
    fs::create_symlink(outside.Path(), robot.Path() / "external.npz");
    auto rejected = [&](const std::string &path) {
        try {
            ResolveActionReference(root, path);
            return false;
        } catch (const std::runtime_error &) {
            return true;
        }
    };
    Require(rejected("") && rejected(".") && rejected("../outside.npz") &&
            rejected(outside.Path().string()) && rejected("external.npz"),
        "invalid or out-of-tree menu references must be rejected");
}

void TestInstinctMJReferenceConfig() {
    const std::string yaml =
        "depth: {endpoint: \"tcp://127.0.0.1:5564\", clock: sim, timeout_s: 0.2}\n"
        "rl_policy:\n"
        "  rl_dt: 0.02\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      tracker:\n"
        "        perception_input: {stream: depth, frequency_hz: 50}\n"
        "        policy_adapter:\n"
        "          type: instinctmj\n"
        "          joint_signs: [-1, -1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1]\n"
        "          waist_yaw_roll_pitch: [12, 13, 14]\n"
        "          handoff: {knees: [3, 9], max_tilt: 0.55, max_knee: 1.5, min_height: 0.52,\n"
        "                    max_gyro: 1.0, settle_s: 0.2, timeout_s: 2.0}\n";
    const auto robot_dir = fs::temp_directory_path();
    const TempReference direct("instinct_direct", yaml + "          reference_file: policy/vault.npz\n");
    Require(LoadConfig(direct.Path().string(), "tracker", robot_dir.string()).reference_file ==
            (robot_dir / "policy/vault.npz").string(),
        "InstinctMJ must resolve a standalone reference relative to the robot directory");
    const TempReference deferred("instinct_deferred", yaml);
    Require(LoadConfig(deferred.Path().string(), "tracker", robot_dir.string()).reference_file.empty(),
        "InstinctMJ must allow a menu action to supply its reference at switch time");
    Require(LoadConfigRejected("instinct_empty", yaml + "          reference_file: ''\n"),
        "InstinctMJ must reject an explicitly empty reference");
}

void TestSonicPlannerConfig() {
    using behavior_manager::motion_planner::Category;
    using behavior_manager::policy_adapter::LoadSonicPlannerConfig;
    const TempSonicReference reference(29);
    const std::string robot_dir = fs::temp_directory_path().string();
    auto restricted = SonicPlannerYaml(reference.Path(), "", "");
    const auto idle = restricted.find("idle: {file:");
    restricted.insert(idle + 7, "enabled_in: [sim], ");
    Require(LoadConfigRejected("restricted_standby", restricted), "a real tracker cannot enter a sim-only standby");
    restricted.insert(restricted.find("        policy_adapter:"), "        enabled_in: [sim]\n");
    Require(!LoadConfigRejected("simulation_standby", restricted), "a sim-only tracker may use that standby");
    const std::string walker =
        "  walker:\n"
        "    display_name: Walker\n"
        "    type: sonic_planner\n"
        "    command: {limits: {min_vx: -0.3, max_vx: 0.8, max_vy: 0.5, max_wz: 0.8}}\n"
        "    model_path: planner.onnx\n"
        "    check_interval: 0.2\n"
        "    lookahead: 0.8\n"
        "    replan_interval: 0.5\n"
        "    runtime: {provider: cpu, threads: 4, ort_spinning: false, "
        "worker_sched: other, worker_priority: 0, ep_options: {SPACEMIT_EP_DISABLE_OP_TYPE_FILTER: Softmax}}\n";
    const std::string encoder =
        "          encoder:\n"
        "            model_path: encoder.onnx\n"
        "            runtime: {provider: cpu, threads: 2, ort_spinning: false, "
        "worker_sched: fifo, worker_priority: 55, ep_options: {SPACEMIT_EP_DENSE_ACCURACY_LEVEL: '2'}}\n";
    const std::string threads =
        "  threads:\n"
        "    motion_planner:\n"
        "      cpu_affinity: [0, 3]\n"
        "      sched: fifo\n"
        "      priority: 40\n"
        "      lock_memory: true\n";
    const TempReference yaml("sonic_planner_yaml", SonicPlannerYaml(reference.Path(), walker,
        "          planners: [walker]\n" + encoder, threads));
    const auto config = LoadConfig(yaml.Path().string(), "tracker", robot_dir);
    Require(config.planners.Enabled() && config.planners.planners.size() == 1 &&
        config.planners.auto_start.empty(), "tracker must list its registered planner");
    const auto &planner = config.planners.planners.front();
    Require(planner.name == "walker" && planner.type == "sonic_planner" &&
        planner.category == Category::REALTIME && !planner.preload && planner.keep_loaded &&
        planner.stop_timeout_s == 10.0 && planner.environments.simulation && planner.environments.real,
        "planner entry defaults: on-demand load, kept after stop, every environment");
    Require(planner.context.name == "walker" && planner.context.config_base == "motion_planners.walker" &&
        planner.context.num_dof == 29 && planner.context.reference_fps == config.motion_fps &&
        planner.context.robot_dir == robot_dir && planner.context.yaml_path == yaml.Path().string(),
        "planner context must locate its own YAML node and the robot");
    const auto &thread = planner.context.thread;
    Require(thread.name == "motion_planner" && thread.cpu_id == -1 &&
        thread.cpu_affinity == std::vector<int>({0, 3}) && thread.sched == "fifo" &&
        thread.priority == 40 && thread.lock_memory,
        "planner must use the shared YAML thread configuration");
    Require(config.encoder.Enabled() && config.encoder.latent_dim == 64 &&
        config.encoder.runtime.provider == "cpu" && config.encoder.runtime.threads == 2 &&
        config.encoder.runtime.worker_sched == "fifo" &&
        config.encoder.runtime.worker_priority == 55 &&
        !config.encoder.runtime.ort_spinning &&
        config.encoder.runtime.ep_options.at("SPACEMIT_EP_DENSE_ACCURACY_LEVEL") == "2",
        "encoder runtime must come from YAML");

    // Type-specific parameters are read by the planner type from its own node.
    const auto file = robot_base::YamlFile::Load(yaml.Path().string());
    const auto sonic = LoadSonicPlannerConfig(file, planner.context.config_base, robot_dir, 50.0);
    Require(sonic.runtime.threads == 4 && !sonic.runtime.ort_spinning &&
        sonic.runtime.worker_sched == "other" && sonic.runtime.worker_priority == 0 &&
        sonic.lookahead == 0.8 && sonic.check_interval == 0.2 && sonic.replan_interval == 0.5 &&
        sonic.runtime.ep_options.at("SPACEMIT_EP_DISABLE_OP_TYPE_FILTER") == "Softmax",
        "planner runtime and timing must come from YAML");

    const std::string bare = "  walker: {type: sonic_planner, model_path: planner.onnx}\n";
    const TempReference default_yaml("planner_default_thread",
        SonicPlannerYaml(reference.Path(), bare, "          planners: [walker]\n"));
    const auto defaults = LoadConfig(default_yaml.Path().string(), "tracker", robot_dir);
    const auto default_sonic = LoadSonicPlannerConfig(robot_base::YamlFile::Load(default_yaml.Path().string()),
        "motion_planners.walker", robot_dir, 50.0);
    Require(!defaults.encoder.Enabled() && default_sonic.lookahead == 0.04 &&
        default_sonic.check_interval == 0.1 && default_sonic.replan_interval == 1.0 &&
        default_sonic.running_replan_interval == 0.1 && default_sonic.crawling_replan_interval == 0.2 &&
        default_sonic.allowed_pred_num_tokens == std::vector<int>({0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0}),
        "planner defaults must preserve the deployment timing and 9-11 token range");
    const auto &default_thread = defaults.planners.planners.front().context.thread;
    Require(default_thread.sched == "other" && default_thread.priority == 0 &&
        default_thread.cpu_affinity == robot_base::ThreadLoop::Background("probe").cpu_affinity,
        "planner defaults must restore background scheduling and launch affinity");
    const TempReference single_yaml("planner_single_cpu", SonicPlannerYaml(reference.Path(), bare,
        "          planners: [walker]\n", "  threads:\n    motion_planner: {cpu_id: 1}\n"));
    const auto single = LoadConfig(single_yaml.Path().string(), "tracker", robot_dir);
    Require(single.planners.planners.front().context.thread.cpu_id == 1 &&
        single.planners.planners.front().context.thread.cpu_affinity.empty(),
        "planner single-CPU configuration must not be overridden by defaults");

    const TempReference options_yaml("planner_options", SonicPlannerYaml(reference.Path(),
        "  walker: {type: sonic_planner, model_path: planner.onnx, preload: true, keep_loaded: false, "
        "stop_timeout: 0, prepare_time: 20.5, enabled_in: [sim], thread: rl_infer}\n"
        "  spare: {type: sonic_planner, model_path: planner.onnx}\n",
        "          planners: [walker, spare]\n          auto_planner: spare\n",
        "  threads:\n    rl_infer: {cpu_id: 2}\n"));
    const auto options = LoadConfig(options_yaml.Path().string(), "tracker", robot_dir);
    Require(options.planners.planners.size() == 2 && options.planners.auto_start == "spare" &&
        options.planners.planners[0].preload && !options.planners.planners[0].keep_loaded &&
        options.planners.planners[0].stop_timeout_s == 0.0 &&
        options.planners.planners[0].prepare_time_s == 20.5 &&
        options.planners.planners[1].prepare_time_s == 0.0 &&
        options.planners.planners[0].environments.simulation && !options.planners.planners[0].environments.real &&
        options.planners.planners[0].context.thread.cpu_id == 2 &&
        options.planners.planners[1].name == "spare",
        "planner options and the policy's auto_planner must come from YAML");

    const auto rejected = [&](const std::string &name, const std::string &planners,
            const std::string &adapter) {
        return LoadConfigRejected(name, SonicPlannerYaml(reference.Path(), planners, adapter));
    };
    Require(rejected("planner_unregistered", bare, "          planners: [absent]\n"),
        "a planner missing from motion_planners must be rejected");
    Require(rejected("planner_unknown_type", "  walker: {type: unknown_type}\n",
        "          planners: [walker]\n"), "an unregistered planner type must be rejected");
    Require(rejected("planner_category", "  walker: {type: sonic_planner, category: offline, "
        "model_path: planner.onnx}\n", "          planners: [walker]\n"),
        "a category that differs from the registered type must be rejected");
    Require(rejected("planner_duplicate", bare, "          planners: [walker, walker]\n"),
        "a planner listed twice must be rejected");
    Require(rejected("planner_two_preloads",
        "  walker: {type: sonic_planner, model_path: planner.onnx, preload: true}\n"
        "  spare: {type: sonic_planner, model_path: planner.onnx, preload: true}\n",
        "          planners: [walker, spare]\n"), "only one planner may preload");
    Require(rejected("planner_auto_unlisted", bare,
        "          planners: [walker]\n          auto_planner: spare\n"),
        "auto_planner must be one of the listed planners");
    Require(rejected("planner_auto_alone", bare, "          auto_planner: walker\n"),
        "auto_planner requires the planners list");
    Require(rejected("planner_stop_timeout", "  walker: {type: sonic_planner, model_path: planner.onnx, "
        "stop_timeout: -1}\n", "          planners: [walker]\n"), "a negative stop_timeout must be rejected");
    Require(rejected("planner_prepare_time", "  walker: {type: sonic_planner, model_path: planner.onnx, "
        "prepare_time: -1}\n", "          planners: [walker]\n"), "a negative prepare_time must be rejected");
    Require(rejected("planner_legacy", bare,
        "          planners: [walker]\n          planner: {model_path: planner.onnx}\n"),
        "the removed policy_adapter.planner node must be rejected with a migration hint");
    Require(LoadConfigRejected("planner_without_catalog",
        "robot_base: {num_dof: 29}\n"
        "motion_planners:\n" + bare +
        "rl_policy:\n  onnx_infer:\n    policies:\n      tracker:\n        policy_adapter:\n"
        "          type: sonic\n          reference_file: " + reference.Path().string() + "\n"
        "          planners: [walker]\n"), "planners need a catalog that provides the standby reference");
    Require(LoadConfigRejected("planner_other_adapter",
        "robot_base: {num_dof: 29}\n"
        "motion_planners:\n" + bare +
        "rl_policy:\n  onnx_infer:\n    policies:\n      tracker:\n        policy_adapter:\n"
        "          type: mjlab\n          planners: [walker]\n"),
        "planners on an adapter that does not embed the host must be rejected");
    Require(LoadConfigRejected("planner_without_dof",
        "motion_planners:\n" + bare +
        "sonic_actions:\n  action_names: [idle]\n  default_action: idle\n"
        "  actions:\n    idle: {file: " + reference.Path().string() + "}\n"
        "rl_policy:\n  onnx_infer:\n    policies:\n      tracker:\n        policy_adapter:\n"
        "          type: sonic\n          catalog: sonic_actions\n          planners: [walker]\n"),
        "planners need robot_base.num_dof");

    // preload loads during policy preparation, so a missing model fails there.
    auto preloaded = defaults;
    preloaded.planners.planners.front().preload = true;
    auto policy = MakeSonicPolicyConfig(29);
    bool missing_rejected = false;
    try {
        static_cast<void>(Create(preloaded, policy));
    } catch (const std::runtime_error &) {
        missing_rejected = true;
    }
    Require(missing_rejected, "a missing preloaded planner model must fail policy preparation");
    // Loaded on demand, the same planner leaves policy preparation unaffected.
    auto adapter = Create(defaults, policy);
    Require(adapter && adapter->PlannerStatus() &&
        adapter->PlannerStatus()->phase == robot_base::PlannerStatus::Phase::IDLE,
        "an on-demand planner must not load during policy preparation");
    policy.action_joint_index[1] = 29;
    bool rejected_mapping = false;
    try {
        static_cast<void>(Create(defaults, policy));
    } catch (const std::runtime_error &) {
        rejected_mapping = true;
    }
    Require(rejected_mapping, "planners must reject a model joint outside the robot");
}

// Threads of this process, excluding background log formatters.
std::set<int> NativeThreadIds() {
    std::set<int> threads;
    for (const auto &entry : fs::directory_iterator("/proc/self/task")) {
        std::ifstream comm(entry.path() / "comm");
        std::string name;
        std::getline(comm, name);
        if (name == "log_format") continue;
        threads.insert(std::stoi(entry.path().filename().string()));
    }
    return threads;
}

enum class PlannerPlacement { kInherit, kThreadAffinity, kWorkerAffinity, kIdle };

// The operator service carries out an action that names a planner; the tracker only knows the motion files.
void TestPlannerActionCatalog() {
    const TempSonicReference reference(29);
    const auto load = [&](const std::string &standby, const std::string &follow) {
        auto yaml = SonicPlannerYaml(reference.Path(),
            "  walker: {type: sonic_planner, model_path: planner.onnx}\n", "          planners: [walker]\n");
        const auto replace = [&](const std::string &from, const std::string &to) {
            yaml.replace(yaml.find(from), from.size(), to);
        };
        replace("action_names: [idle]", "action_names: [follow, idle]");
        replace("default_action: idle", "default_action: " + standby);
        replace("  actions:\n", "  actions:\n    follow: " + follow + "\n");
        const TempReference file("planner_action", yaml);
        return LoadConfig(file.Path().string(), "tracker", fs::temp_directory_path().string());
    };
    const auto rejected = [&](const std::string &standby, const std::string &follow, const std::string &reason) {
        try {
            static_cast<void>(load(standby, follow));
        } catch (const std::runtime_error &error) {
            return std::string(error.what()).find(reason) != std::string::npos;
        }
        return false;
    };
    const auto catalog = load("idle", "{display_name: Follow, planner: walker}").reference_motion_catalog;
    Require(catalog.default_action == "idle" && catalog.actions.size() == 1 && catalog.actions[0].name == "idle",
        "a planner action must not reach the tracker's catalog");
    Require(rejected("follow", "{planner: walker}", "待命动作必须使用动作文件"),
        "the standby reference must come from a motion file");
    Require(rejected("idle", "{planner: runner}", "未在 motion_planners 下登记"),
        "an action must name a registered planner");
    Require(rejected("idle", "{planner: walker, file: " + reference.Path().string() + "}", "不能同时配置"),
        "an action is either a motion file or a planner");
    Require(rejected("idle", "{display_name: Follow}", "follow.file"),
        "an action without a planner still needs its motion file");
}

void TestSonicPlannerCheckCadence() {
    using behavior_manager::policy_adapter::SonicPlanner;
    using behavior_manager::policy_adapter::SonicPlannerConfig;
    const TempSonicOnnx model(kPlannerContextRepeatOnnx);
    SonicPlannerConfig config;
    config.enabled = true;
    config.model_path = model.Path().string();
    config.runtime.provider = "cpu";
    config.runtime.threads = 1;
    config.replan_interval = 10.0;
    SonicPlanner planner(config, MakeSonicPolicyConfig(29));
    auto robot = robot_base::RobotData::Create(29);
    planner.Reset(robot);
    auto previous = planner.Motion();
    const auto ready_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (previous->frames.size() == 100 && std::chrono::steady_clock::now() < ready_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        previous = planner.Motion();
    }
    Require(previous->frames.size() != 100, "planner did not publish its initial plan");

    const auto start = std::chrono::steady_clock::now();
    int updates = 0;
    int plans = 0;
    while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(550)) {
        robot_base::Command command;
        command.vx = (++updates % 2) ? 0.1F : 0.2F;
        const double elapsed_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        planner.Update(robot, command, elapsed_s);
        const auto motion = planner.Motion();
        if (motion != previous) {
            ++plans;
            previous = motion;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    Require(updates > 20 && plans > 0 && plans <= 6,
        "command changes bypassed the 100 ms planner check cadence: " + std::to_string(plans));

    // A burst must not queue old commands: the next plan uses the final snapshot.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    do {
        planner.Update(robot, {}, 1.0);
        previous = planner.Motion();
        if (previous->start_time_s >= 1.0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    Require(previous->start_time_s >= 1.0,
        "planner did not coalesce commands into the latest snapshot");
    planner.Update(robot, {}, previous->start_time_s +
        previous->frames.size() / config.output_fps + 0.1);
    Require(planner.Idle(), "planner did not handle the latest stop command");
    planner.RequestStop();
}

void TestSonicPlannerScheduling(PlannerPlacement placement) {
    // Alter a disposable creator thread, never the test runner's scheduling.
    std::async(std::launch::async, [placement] {
        using behavior_manager::policy_adapter::SonicPlanner;
        using behavior_manager::policy_adapter::SonicPlannerConfig;
        const TempSonicOnnx model(kPlannerContextRepeatOnnx);
        SonicPlannerConfig config;
        config.enabled = true;
        config.model_path = model.Path().string();
        config.runtime.provider = "cpu";
        config.runtime.threads = 3;
        config.runtime.ort_spinning = false;
        const auto launch_cpus = config.thread.cpu_affinity;
        Require(!launch_cpus.empty(), "cannot read launch affinity");
        std::vector<int> worker_cpus;
        if (placement == PlannerPlacement::kThreadAffinity) {
            config.thread.cpu_affinity = {launch_cpus.back()};
            if (launch_cpus.size() > 2) config.thread.cpu_affinity.push_back(launch_cpus[1]);
        } else if (placement == PlannerPlacement::kWorkerAffinity) {
            // Workers get their own CPU, away from the planner thread's CPU set.
            Require(launch_cpus.size() >= 2, "worker affinity test needs two CPUs");
            config.thread.cpu_affinity = {launch_cpus.front()};
            worker_cpus = {launch_cpus.back()};
            config.runtime.affinity = std::to_string(launch_cpus.back());
        } else if (placement == PlannerPlacement::kIdle) {
            config.thread.sched = "idle";
        }
        if (worker_cpus.empty()) worker_cpus = config.thread.cpu_affinity;
        const int expected_policy = placement == PlannerPlacement::kIdle ? SCHED_IDLE : SCHED_OTHER;
        robot_base::ThreadLoop creator;
        creator.name = "planner_creator";
        creator.cpu_id = launch_cpus.front();
        creator.Apply();
        sched_param batch{};
        Require(pthread_setschedparam(pthread_self(), SCHED_BATCH, &batch) == 0,
            "cannot select unprivileged creator scheduling");

        // The model is loaded and warmed up during construction, before Reset.
        const auto before = NativeThreadIds();
        SonicPlanner planner(config, MakeSonicPolicyConfig(29));
        auto robot = robot_base::RobotData::Create(29);
        robot.joint_pos[0] = 0.125;
        planner.Reset(robot);
        const auto wait_for_plan = [&](const auto &previous) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (std::chrono::steady_clock::now() < deadline) {
                auto motion = planner.Motion();
                if (motion != previous && motion->frames.size() != 100) return motion;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            throw std::runtime_error("planner did not publish the test trajectory");
        };
        const auto first = wait_for_plan(nullptr);
        const auto cpu_set_of = [](const std::vector<int> &cpus) {
            cpu_set_t set;
            CPU_ZERO(&set);
            for (const int cpu : cpus) CPU_SET(cpu, &set);
            return set;
        };
        const cpu_set_t planner_set = cpu_set_of(config.thread.cpu_affinity);
        const cpu_set_t worker_set = cpu_set_of(worker_cpus);
        int on_planner_cpus = 0, on_worker_cpus = 0;
        for (const int tid : NativeThreadIds()) {
            if (before.count(tid)) continue;
            sched_param param{};
            Require(sched_getscheduler(tid) == expected_policy &&
                sched_getparam(tid, &param) == 0 && param.sched_priority == 0,
                "planner or inference worker retained the creator's scheduling");
            cpu_set_t actual;
            CPU_ZERO(&actual);
            Require(sched_getaffinity(tid, sizeof(actual), &actual) == 0, "cannot read affinity");
            if (CPU_EQUAL(&actual, &planner_set)) {
                ++on_planner_cpus;
            } else {
                Require(CPU_EQUAL(&actual, &worker_set), "planner thread or worker left its CPU set");
                ++on_worker_cpus;
            }
        }
        // ORT leaves the calling thread alone, so only workers follow runtime.affinity.
        const bool separate = !CPU_EQUAL(&planner_set, &worker_set);
        Require(on_planner_cpus + on_worker_cpus == config.runtime.threads &&
            (!separate || (on_planner_cpus == 1 && on_worker_cpus == config.runtime.threads - 1)),
            "expected one planner thread plus its two CPU inference workers");

        const auto old_size = first->frames.size();
        const auto old_start = first->start_time_s;
        robot_base::Command moving;
        moving.vx = 0.1F;
        planner.Update(robot, moving, 0.1);
        const auto second = wait_for_plan(first);
        Require(second->start_time_s >= 0.1 && first->frames.size() == old_size &&
            first->start_time_s == old_start && first->frames[0].dof_pos[0] == 0.125F,
            "publishing a new plan must not mutate the previous reference snapshot");
        Require(!planner.Idle(), "a moving plan must not report an idle handoff");
        planner.Update(robot, {}, 0.2);
        const auto stopped = wait_for_plan(second);
        planner.Update(robot, {}, stopped->start_time_s +
            stopped->frames.size() / config.output_fps + 0.1);
        Require(planner.Idle(), "a completed stop plan must allow policy handoff");

        // Re-entry reuses the loaded session: a stopped planner plans again
        // without starting new inference workers.
        planner.RequestStop();
        const auto before_reentry = NativeThreadIds();
        planner.Reset(robot);
        static_cast<void>(wait_for_plan(nullptr));
        int new_threads = 0;
        for (const int tid : NativeThreadIds()) new_threads += before_reentry.count(tid) ? 0 : 1;
        Require(new_threads == 1, "re-entry must reuse the loaded planner session");
        planner.RequestStop();
    }).get();
}

// The tracker thread must not wait for a planner that is busy or starved:
// readers retain their previous snapshot and Update skips while the planner
// holds its state lock.
void TestSonicPlannerTrackerDoesNotBlock() {
    using behavior_manager::policy_adapter::SonicPlanner;
    using behavior_manager::policy_adapter::SonicPlannerConfig;
    const TempSonicOnnx model(kPlannerContextRepeatOnnx);
    SonicPlannerConfig config;
    config.enabled = true;
    config.model_path = model.Path().string();
    config.runtime.provider = "cpu";
    config.runtime.threads = 1;
    SonicPlanner planner(config, MakeSonicPolicyConfig(29));
    auto robot = robot_base::RobotData::Create(29);
    planner.Reset(robot);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (planner.Motion()->frames.size() == 100 && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // Hammer the tracker-facing calls while commands keep the planner busy.
    double worst_ms = 0.0;
    for (int i = 0; i < 2000; ++i) {
        robot_base::Command command;
        command.vx = (i % 2) ? 0.2F : 0.0F;
        const auto start = std::chrono::steady_clock::now();
        planner.Update(robot, command, 0.002 * i);
        const auto motion = planner.Motion();
        static_cast<void>(planner.Idle());
        worst_ms = std::max(worst_ms, std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count());
        Require(motion && !motion->frames.empty(), "tracker read an empty plan");
    }
    // RequestStop runs on the control thread when the policy exits.
    const auto stop_start = std::chrono::steady_clock::now();
    planner.RequestStop();
    const double stop_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - stop_start).count();
    Require(worst_ms < 5.0, "tracker-facing planner calls blocked for " +
        std::to_string(worst_ms) + " ms");
    Require(stop_ms < 5.0, "RequestStop blocked for " + std::to_string(stop_ms) + " ms");
}

// One joint, 50 fps; position follows `value` so blends are easy to read back.
behavior_manager::policy_adapter::SonicPlannerMotion ConstantMotion(
    double start_s, int frames, float value) {
    behavior_manager::policy_adapter::SonicPlannerMotion motion;
    motion.start_time_s = start_s;
    behavior_manager::policy_adapter::SonicMotionFrame frame;
    frame.dof_pos = {value};
    frame.dof_vel = {0.0F};
    motion.frames.assign(frames, frame);
    return motion;
}

void TestSonicPlannerLateBlend() {
    using behavior_manager::policy_adapter::BlendSonicPlannerMotion;
    constexpr double kFps = 50.0;
    constexpr int kBlend = 8;
    // A plan requested at t=0 with 0.8 s lookahead starts at t=0.8 and
    // covers 1.2 s; the reference being tracked holds 0.0 until t=2.0.
    const auto current = ConstantMotion(0.0, 101, 0.0F);
    const auto generated = ConstantMotion(0.8, 61, 1.0F);

    // On time: the crossfade starts at the plan start and keeps eight steps.
    const auto on_time = BlendSonicPlannerMotion(current, generated, 0.5, kFps, kBlend);
    Require(!on_time.expired && on_time.late_s == 0.0 && on_time.blend_frames == kBlend,
        "on-time plan must keep the full crossfade");
    Require(std::abs(on_time.blend_start_s - 0.8) < 1.0e-9, "on-time crossfade must start at the plan");

    // The plan is published 0.307 s after its own start.
    // The first published frame must still equal the
    // tracked reference and the new pose must arrive over eight frames.
    const auto late = BlendSonicPlannerMotion(current, generated, 1.107, kFps, kBlend);
    Require(!late.expired && std::abs(late.late_s - 0.307) < 1.0e-9, "late plan was not measured");
    Require(late.blend_frames == kBlend, "late plan lost part of its crossfade");
    Require(late.motion.frames.front().dof_pos[0] == 0.0F,
        "late plan must not jump at publication");
    for (std::size_t i = 1; i < late.motion.frames.size(); ++i) {
        const float step = late.motion.frames[i].dof_pos[0] - late.motion.frames[i - 1].dof_pos[0];
        Require(step >= 0.0F && step <= 1.0F / kBlend + 1.0e-6F,
            "late crossfade advanced faster than one blend step per frame");
    }
    Require(late.motion.frames.back().dof_pos[0] == 1.0F, "late plan never reached the new pose");

    // A short remaining horizon must not truncate the crossfade.
    const auto near_end = BlendSonicPlannerMotion(current, generated, 1.96, kFps, kBlend);
    Require(!near_end.expired && near_end.motion.frames.size() >= kBlend + 1,
        "near-expired plan truncated its crossfade");
    Require(near_end.motion.frames.front().dof_pos[0] == 0.0F &&
        near_end.motion.frames.back().dof_pos[0] == 1.0F,
        "near-expired plan did not complete the handoff");
    for (std::size_t i = 1; i < near_end.motion.frames.size(); ++i) {
        const float step = near_end.motion.frames[i].dof_pos[0] -
            near_end.motion.frames[i - 1].dof_pos[0];
        Require(step >= 0.0F && step <= 1.0F / kBlend + 1.0e-6F,
            "extended crossfade advanced faster than one blend step per frame");
    }

    // Inference longer than the whole new plan: the plan has expired and the
    // tracked reference has already stalled; both are reported.
    const auto stale_reference = ConstantMotion(0.0, 51, 0.0F);
    const auto expired = BlendSonicPlannerMotion(stale_reference, generated, 2.5, kFps, kBlend);
    Require(expired.expired && expired.stale_s > 1.4 && expired.motion.frames.empty(),
        "expired plan must be discarded instead of replacing the current reference");
    const auto at_end = BlendSonicPlannerMotion(current, generated, 2.0, kFps, kBlend);
    Require(at_end.expired && at_end.motion.frames.empty(),
        "a plan with no remaining horizon must not be published");
}

void TestSonicPrepareInputs() {
    constexpr int kG1JointCount = 29;
    const TempSonicReference reference(kG1JointCount);
    const TempSonicOnnx model;

    Config config;
    config.type = "sonic";
    config.reference_file = reference.Path().string();
    config.future_frames = 10;
    config.future_step = 5;

    auto policy_config = MakeSonicProbePolicyConfig(
        kG1JointCount, model.Path());

    auto adapter = Create(config, policy_config);
    robot_base::RobotData robot;
    robot.num_dof = kG1JointCount;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos.assign(kG1JointCount, 0.0);
    robot.joint_vel.assign(kG1JointCount, 0.0);
    adapter->Reset(robot);

    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    adapter->PrepareInputs(robot, 0.0, policy);

    Eigen::VectorXf observation = Eigen::VectorXf::Zero(policy.ObsDim());
    std::vector<double> action;
    policy.Infer(observation, action);
    const std::vector<double> expected = {
        0.28, 0.01, 0.56, 0.02, 1.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    };
    Require(action.size() == expected.size(),
        "SONIC PrepareInputs 未生成 1762 维模型所需输入");
    for (std::size_t index = 0; index < expected.size(); ++index) {
        Require(std::abs(action[index] - expected[index]) < 1.0e-6,
            "SONIC reference_obs 字段拼接顺序错误: index=" +
            std::to_string(index));
    }
}

// 上肢被外部接管：参考换成实际下发的目标。
void TestSonicExternalTakeover() {
    constexpr int kJointCount = 29;
    constexpr int kArm = 14;
    const TempSonicReference reference(kJointCount);
    const TempSonicOnnx probe;
    std::string names;
    for (int joint = 0; joint < kJointCount; ++joint) {
        const std::string name = joint == kArm ? "left_shoulder_pitch_joint" : "joint_" + std::to_string(joint);
        names += (joint > 0 ? ", " : "") + name;
    }
    const std::string yaml = "robot_base:\n  joint_names: [" + names + "]\n"
        "rl_policy:\n  onnx_infer:\n    policies:\n      sonic:\n        policy_adapter:\n"
        "          type: sonic\n          reference_file: " + reference.Path().string() + "\n"
        "          future_frames: 10\n          future_step: 5\n"
        "          applied_reference:\n            enabled: true\n"
        "            allowed_joints: [left_shoulder_pitch_joint]\n";
    const TempReference simulation("sonic_takeover", "driver:\n  backend: mujoco\n" + yaml);
    const TempReference hardware("sonic_takeover_real", "driver:\n  backend: whole_body\n" + yaml);
    bool rejected = false;
    try {
        static_cast<void>(LoadConfig(hardware.Path().string(), "sonic", "/"));
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    Require(rejected, "SONIC external takeover options accepted a hardware backend");

    auto config = LoadConfig(simulation.Path().string(), "sonic", "/");
    Require(config.applied_reference.enabled, "SONIC applied_reference was not loaded");
    // A catalog holds the first frame of its standby action, so only the takeover changes the input.
    config.reference_motion_catalog.default_action = "stand";
    auto &stand = config.reference_motion_catalog.actions.emplace_back();
    stand.name = "stand";
    stand.file = reference.Path().string();
    auto policy_config = MakeSonicProbePolicyConfig(kJointCount, probe.Path());
    std::swap(policy_config.action_joint_index[kArm], policy_config.action_joint_index[28]);
    policy_config.action_scale.assign(kJointCount, 0.5);
    policy_config.action_scale[28] = 0.0;  // drives robot joint 14
    policy_config.rl_default_pos[kArm] = 0.3;
    rejected = false;
    try {
        static_cast<void>(Create(config, policy_config));
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    Require(rejected, "SONIC accepted fixed joints without the applied_action term");
    policy_config.custom_array_dims["applied_action"] = kJointCount;
    auto adapter = Create(config, policy_config);
    std::vector<double> position(kJointCount, 0.9), velocity(kJointCount, 1.2);
    adapter->MaskObservation(position, velocity);
    for (int joint = 0; joint < kJointCount; ++joint) {
        Require(position[joint] == (joint == kArm ? 0.3 : 0.9) && velocity[joint] == (joint == kArm ? 0.0 : 1.2),
            "SONIC must hide exactly the joints that it holds fixed");
    }

    robot_base::RobotData robot;
    robot.num_dof = kJointCount;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos.assign(kJointCount, 0.0);
    robot.joint_vel.assign(kJointCount, 1.2);
    adapter->Reset(robot);
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    const auto observe = [&](double elapsed_s) {
        adapter->PrepareInputs(robot, elapsed_s, policy);
        std::vector<double> action;
        policy.Infer(Eigen::VectorXf::Zero(policy.ObsDim()), action);
        return action;
    };

    // The probe model reports the last joint of the first frame as outputs 0 (position) and 2 (velocity).
    const auto standby = observe(0.0);
    robot.external_joint_mask = (uint64_t{1} << kArm) | 1;  // Joint 0 is not allowed.
    robot.applied_target_pos.assign(kJointCount, 0.7);
    static_cast<void>(observe(0.02));
    const auto held = observe(0.32);
    Require(std::abs(held[0] - 0.7) < 1.0e-6 && held[2] == 0.0,
        "SONIC reference must follow the applied target in model joint order");
    for (std::size_t index = 0; index < held.size(); ++index) {
        Require(index == 0 || index == 2 || held[index] == standby[index],
            "SONIC takeover changed another reference field");
    }
    std::vector<double> output(kJointCount, 0.23);
    adapter->OnAction(output);
    Require(output == std::vector<double>(kJointCount, 0.23), "SONIC takeover changed the policy action");

    robot.external_joint_mask = 0;
    robot.applied_target_pos.clear();
    static_cast<void>(observe(0.34));
    Require(observe(0.64) == standby, "SONIC reference did not return to standby after release");
    robot.external_joint_mask = uint64_t{1} << kArm;
    robot.applied_target_pos.assign(kJointCount, 0.7);
    static_cast<void>(observe(0.66));
    robot.external_joint_mask = 0;
    adapter->Reset(robot);
    Require(observe(0.0) == standby, "SONIC reset kept takeover state");

    // The previous action reaches the observation without the fixed joint, and a reset clears it.
    const TempSonicOnnx encoder(kSonicEncoderProbeOnnx);
    const TempSonicOnnx decoder(kSonicDecoderProbeOnnx);  // Its observation has room for the action.
    config.encoder.model_path = encoder.Path().string();
    config.encoder.runtime.provider = "cpu";
    policy_config.model_path = decoder.Path().string();
    policy_config.custom_array_dims["sonic_latent"] = 64;
    policy_config.obs_segments[0].terms = {"applied_action"};
    policy_config.strict_obs_dim_check = false;
    policy_config.model_io.inputs.erase(policy_config.model_io.inputs.begin());  // reference_obs
    policy_config.model_io.inputs[0].name = "obs_dict";
    rl_policy::PolicyExecutor observed;
    observed.Init(policy_config);
    adapter = Create(config, policy_config);
    adapter->Reset(robot);
    adapter->OnAction(output);
    const auto require_action = [&](float expected, double elapsed_s) {
        adapter->PrepareInputs(robot, elapsed_s, observed);
        Eigen::VectorXf obs;
        observed.AssembleObs({}, {}, 0.0, 0.0, 0.0, robot.joint_pos, robot.joint_vel, robot.base_quat, {}, 0.02F, obs);
        Require(obs.size() >= kJointCount, "applied_action has the wrong size");
        for (int index = 0; index < kJointCount; ++index)
            Require(obs[index] == (index == 28 ? 0.0F : expected), "unexpected previous action in the observation");
    };
    require_action(0.23F, 0.34);
    adapter->Reset(robot);
    require_action(0.0F, 0.0);
}

// v1_1 排布：1751 维，朝向相对机器人航向，当前帧朝向块重复多帧块的第 0 帧。
void TestSonicV11Layout() {
    constexpr int kG1JointCount = 29;
    const TempSonicReference reference(kG1JointCount);
    const TempSonicOnnx model(kSonicV11ReferenceProbeOnnx);

    Config config;
    config.type = "sonic";
    config.reference_file = reference.Path().string();
    config.future_frames = 10;
    config.future_step = 5;
    config.encoder.layout = "v1_1";
    auto policy_config = MakeSonicProbePolicyConfig(kG1JointCount, model.Path());
    auto adapter = Create(config, policy_config);

    // Facing 0.5 rad to the left and pitched forward by 0.3 rad.
    const Eigen::Quaternionf attitude =
        Eigen::Quaternionf(Eigen::AngleAxisf(0.5F, Eigen::Vector3f::UnitZ())) *
        Eigen::Quaternionf(Eigen::AngleAxisf(0.3F, Eigen::Vector3f::UnitY()));
    robot_base::RobotData robot;
    robot.num_dof = kG1JointCount;
    robot.base_quat = {attitude.w(), attitude.x(), attitude.y(), attitude.z()};
    robot.joint_pos.assign(kG1JointCount, 0.0);
    robot.joint_vel.assign(kG1JointCount, 0.0);
    adapter->Reset(robot);

    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    adapter->PrepareInputs(robot, 0.0, policy);
    Eigen::VectorXf observation = Eigen::VectorXf::Zero(policy.ObsDim());
    std::vector<double> action;
    policy.Infer(observation, action);
    // The reference keeps the robot's heading and stays upright, so relative to the heading
    // frame every orientation is the identity; relative to the pitched body it would not be.
    const std::vector<double> expected = {
        0.0, 0.01,                       // joint positions of frame 0
        0.0, 0.02,                       // joint velocities of frame 0
        1.0, 0.0, 0.0, 1.0, 0.0, 0.0,    // orientation of frame 0
        1.0,                             // first value of frame 1
        1.0, 0.0,                        // first and last value of frame 9
        1.0, 0.0, 0.0, 1.0, 0.0, 0.0,    // current-frame orientation
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,  // blocks of the other encoder modes
        0.0, 0.0,                        // encoder mode
    };
    Require(action.size() == expected.size(), "SONIC v1_1 layout did not produce the 1751-value input");
    for (std::size_t index = 0; index < expected.size(); ++index) {
        Require(std::abs(action[index] - expected[index]) < 1.0e-5,
            "SONIC v1_1 reference_obs layout is wrong at probe " + std::to_string(index));
    }

    // The same model rejects the 1762-value release layout.
    config.encoder.layout = "release";
    auto release = Create(config, policy_config);
    release->Reset(robot);
    bool rejected = false;
    try {
        release->PrepareInputs(robot, 0.0, policy);
        policy.Infer(observation, action);
    } catch (const std::exception &) {
        rejected = true;
    }
    Require(rejected, "a 1751-value model must not accept the release layout");

    const std::string encoder = "          encoder: {model_path: encoder.onnx, layout: v1_1, "
        "latent_space: sonic_v1_1}\n";
    const TempReference yaml("sonic_v11_yaml", SonicPlannerYaml(reference.Path(), "", encoder));
    const auto loaded = LoadConfig(yaml.Path().string(), "tracker", fs::temp_directory_path().string());
    Require(loaded.encoder.layout == "v1_1" && loaded.encoder.latent_space == "sonic_v1_1" &&
        loaded.auxiliary_joints.Empty(), "encoder layout and latent space must come from the policy YAML");
    const TempReference defaults("sonic_layout_default", SonicPlannerYaml(reference.Path(), "",
        "          encoder: {model_path: encoder.onnx}\n"));
    const auto default_config = LoadConfig(defaults.Path().string(), "tracker",
        fs::temp_directory_path().string());
    Require(default_config.encoder.layout == "release" && default_config.encoder.latent_space.empty(),
        "the release layout without a latent space is the default");
    Require(LoadConfigRejected("sonic_layout_unknown", SonicPlannerYaml(reference.Path(), "",
        "          encoder: {model_path: encoder.onnx, layout: low_latency}\n")),
        "an unknown encoder layout must be rejected");
}

void TestSonicSplitInference() {
    const TempSonicReference reference(29);
    const TempSonicOnnx encoder(kSonicEncoderProbeOnnx);
    const TempSonicOnnx decoder(kSonicDecoderProbeOnnx);
    Config config;
    config.type = "sonic";
    config.reference_file = reference.Path().string();
    config.future_frames = 10;
    config.future_step = 5;
    config.encoder.model_path = encoder.Path().string();
    config.encoder.runtime.provider = "cpu";

    auto policy_config = MakeSonicPolicyConfig(29);
    policy_config.model_path = decoder.Path().string();
    policy_config.action_scale = {1.0};
    policy_config.strict_obs_dim_check = true;
    policy_config.custom_array_dims = {{"sonic_latent", 64}, {"probe_history", 93}};
    rl_policy::ModelInputBindingConfig input;
    input.name = "obs_dict";
    input.source = rl_policy::ModelInputSource::OBSERVATION;
    policy_config.model_io.inputs.push_back(input);
    rl_policy::ModelOutputBindingConfig output;
    output.name = "action";
    output.target = rl_policy::ModelOutputTarget::ACTION;
    policy_config.model_io.outputs.push_back(output);
    policy_config.obs_segments.push_back({{"sonic_latent"}, "", 0, "oldest_first", true});
    policy_config.obs_segments.push_back({{"probe_history"}, "flat_history", 10, "oldest_first", true});
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    auto adapter = Create(config, policy_config);
    robot_base::RobotData robot;
    robot.num_dof = 29;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos.assign(29, 0.0);
    robot.joint_vel.assign(29, 0.0);
    adapter->Reset(robot);
    const std::array<double, 3> zeros = {};
    Eigen::VectorXf observation;
    std::vector<double> action;
    for (int sample = 1; sample <= 2; ++sample) {
        const std::vector<float> history(93, static_cast<float>(sample));
        policy.SetCustomArray("probe_history", history.data(), 93);
        adapter->PrepareInputs(robot, 0.0, policy);
        policy.AssembleObs(zeros, zeros, 0.0, 0.0, 0.0, robot.joint_pos, robot.joint_vel,
            robot.base_quat, zeros, 0.02F, observation);
        policy.Infer(observation, action);
        Require(observation.size() == 994 && action.size() == 29,
            "split SONIC interface dimensions changed");
        Require(std::abs(action[0]) < 1e-6 && std::abs(action[1] - 0.24) < 1e-6 &&
            std::abs(action[2] - 0.25) < 1e-6 && std::abs(action[3] - 0.02) < 1e-6,
            "decoder did not receive current encoder tokens at its input prefix");
        Require(action[6] == sample && action[7] == sample,
            "decoder history tail was overwritten by tokens or failed to advance");
    }
    adapter->RequestInferenceTermination();
    adapter->Reset(robot);
    adapter->PrepareInputs(robot, 0.0, policy);
}

void TestSonicMotionCatalogPlayback() {
    constexpr int kJointCount = 29;
    const TempSonicReference idle_reference(kJointCount);
    const TempSonicReference gesture_reference(kJointCount, 0.1, 0.2);
    const TempSonicOnnx model;

    Config config;
    config.type = "sonic";
    config.reference_file = idle_reference.Path().string();
    config.future_frames = 10;
    config.future_step = 5;
    config.reference_motion_catalog.default_action = "idle";
    config.reference_motion_catalog.transition_duration = 0.2;

    behavior_manager::policy_adapter::ReferenceMotionConfig idle;
    idle.name = "idle";
    idle.file = idle_reference.Path().string();
    config.reference_motion_catalog.actions.push_back(idle);
    behavior_manager::policy_adapter::ReferenceMotionConfig gesture;
    gesture.name = "gesture";
    gesture.file = gesture_reference.Path().string();
    config.reference_motion_catalog.actions.push_back(gesture);

    auto policy_config = MakeSonicProbePolicyConfig(
        kJointCount, model.Path());
    auto adapter = Create(config, policy_config);
    robot_base::RobotData robot;
    robot.num_dof = kJointCount;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos.assign(kJointCount, 0.0);
    robot.joint_vel.assign(kJointCount, 0.0);
    adapter->Reset(robot);
    Require(adapter->GetInteractionStatus().phase ==
            robot_base::InteractionStatus::Phase::IDLE,
        "SONIC 多动作模式进入 RL 后未等待动作选择");

    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);
    robot_base::InteractionRequest request;
    request.sequence = 1;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "gesture";
    adapter->HandleInteractionRequest(request, 1.0);
    Require(adapter->GetInteractionStatus().request_accepted &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::BLEND_IN,
        "SONIC 未接受目录中的动作");

    adapter->PrepareInputs(robot, 1.0, policy);
    Eigen::VectorXf observation = Eigen::VectorXf::Zero(policy.ObsDim());
    std::vector<double> action;
    policy.Infer(observation, action);
    Require(action.size() > 1 && std::abs(action[1]) < 1.0e-6,
        "SONIC 动作切换起点未保持原参考序列: " +
        (action.size() > 1 ? std::to_string(action[1]) : "missing"));

    adapter->PrepareInputs(robot, 1.1, policy);
    policy.Infer(observation, action);
    Require(std::abs(action[1] - 0.05) < 1.0e-6,
        "SONIC 动作切换中点未平滑插值: " +
        std::to_string(action[1]));

    adapter->PrepareInputs(robot, 1.2, policy);
    policy.Infer(observation, action);
    Require(std::abs(action[1] - 0.1) < 1.0e-6 &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::PLAYING,
        "SONIC 动作切换后仍在使用默认参考序列");

    adapter->PrepareInputs(robot, 1.25, policy);
    Require(adapter->GetInteractionStatus().phase ==
            robot_base::InteractionStatus::Phase::FINISHED &&
            std::abs(adapter->GetInteractionStatus().progress - 1.0F) <
                1.0e-6F,
        "SONIC 动作结束状态错误");

    request.sequence = 2;
    request.action = "missing";
    adapter->HandleInteractionRequest(request, 1.3);
    Require(!adapter->GetInteractionStatus().request_accepted &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::REJECTED,
        "SONIC 未拒绝目录外动作");

    request.sequence = 3;
    request.action = "gesture";
    adapter->HandleInteractionRequest(request, 1.4);
    request.sequence = 4;
    request.operation = robot_base::InteractionRequest::Operation::CANCEL;
    request.action.clear();
    adapter->HandleInteractionRequest(request, 1.41);
    adapter->PrepareInputs(robot, 1.61, policy);
    Require(adapter->GetInteractionStatus().request_accepted &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::FINISHED,
        "SONIC 取消动作后未回到默认参考");
    request.sequence = 5;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "gesture";
    adapter->HandleInteractionRequest(request, 2.0);
    adapter->PrepareInputs(robot, 2.01, policy);
    Require(!adapter->ReadyForPolicySwitch(), "SONIC switched during reference transition");
    adapter->PreparePolicySwitch(true, 2.01);
    adapter->PrepareInputs(robot, 2.22, policy);
    Require(adapter->ReadyForPolicySwitch(), "SONIC handoff did not return to its idle reference");
}

// A SONIC tracker with a standby and a gesture action, stepped like the inference thread.
// The probe model returns joint 0 of the second future frame as action[1]: 0 while the
// standby holds its first frame and 0.1 while the gesture plays.
class SonicPlannerTracker {
public:
    static constexpr int kJointCount = 29;
    static constexpr double kStandby = 0.0;
    static constexpr double kGesture = 0.1;

    explicit SonicPlannerTracker(behavior_manager::motion_planner::HostConfig planners,
        std::vector<int> joint_index = {})
        : gesture_reference_(kJointCount, 0.1, 0.2) {
        Config config;
        config.type = "sonic";
        config.reference_file = idle_reference_.Path().string();
        config.future_frames = 10;
        config.future_step = 5;
        config.reference_motion_catalog.default_action = "idle";
        config.reference_motion_catalog.transition_duration = 0.2;
        behavior_manager::policy_adapter::ReferenceMotionConfig idle;
        idle.name = "idle";
        idle.file = idle_reference_.Path().string();
        config.reference_motion_catalog.actions.push_back(idle);
        behavior_manager::policy_adapter::ReferenceMotionConfig gesture;
        gesture.name = "gesture";
        gesture.file = gesture_reference_.Path().string();
        config.reference_motion_catalog.actions.push_back(gesture);
        for (auto &planner : planners.planners) planner.context.num_dof = kJointCount;
        config.planners = std::move(planners);

        auto policy_config = MakeSonicProbePolicyConfig(kJointCount, model_.Path());
        if (!joint_index.empty()) policy_config.action_joint_index = std::move(joint_index);
        adapter = Create(config, policy_config);
        robot = robot_base::RobotData::Create(kJointCount);
        robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
        adapter->Reset(robot);
        policy_.Init(policy_config);
    }

    // One inference step at 50 Hz; returns the reference position the model receives for joint 0.
    double Step() {
        static_cast<void>(adapter->SelectExecutor(command, policy_));
        if (!switching) adapter->HandleInteractionRequest(interaction, time_s);
        adapter->HandlePlannerRequest(request);
        adapter->PreparePolicySwitch(switching, time_s);
        adapter->PrepareInputs(robot, time_s, policy_);
        Eigen::VectorXf observation = Eigen::VectorXf::Zero(policy_.ObsDim());
        std::vector<double> action;
        policy_.Infer(observation, action);
        for (const double value : action) Require(std::isfinite(value), "the reference is not finite");
        time_s += 0.02;
        reference = action[1];
        return reference;
    }

    bool Until(const std::function<bool()> &done, int timeout_ms = 5000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (true) {
            Step();
            if (done()) return true;
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    bool UntilPhase(robot_base::PlannerStatus::Phase phase, int timeout_ms = 5000) {
        return Until([&] { return planner().phase == phase; }, timeout_ms);
    }

    // Steps through a reference change and checks that it is a crossfade, not a jump.
    bool Settles(double target, double max_step = 0.12, int steps = 40) {
        double previous = reference;
        for (int index = 0; index < steps; ++index) {
            const double value = Step();
            if (std::abs(value - previous) > max_step) return false;
            previous = value;
        }
        return std::abs(reference - target) < 1.0e-5;
    }

    void StartPlanner(const std::string &name, const std::string &argument = "") {
        ++request.sequence;
        request.operation = robot_base::PlannerRequest::Operation::START;
        request.planner = name;
        request.argument = argument;
    }

    void StopPlanner() {
        ++request.sequence;
        request.operation = robot_base::PlannerRequest::Operation::STOP;
        request.planner.clear();
        request.argument.clear();
    }

    void StartAction(const std::string &name) {
        ++interaction.sequence;
        interaction.operation = robot_base::InteractionRequest::Operation::START;
        interaction.action = name;
    }

    const robot_base::PlannerStatus &planner() const { return *adapter->PlannerStatus(); }
    robot_base::InteractionStatus action() const { return adapter->GetInteractionStatus(); }

    std::unique_ptr<behavior_manager::policy_adapter::PolicyAdapter> adapter;
    robot_base::RobotData robot;
    std::array<double, 3> command{};
    robot_base::PlannerRequest request;
    robot_base::InteractionRequest interaction;
    bool switching = false;
    double time_s = 0.0;
    double reference = 0.0;

private:
    TempSonicReference idle_reference_{kJointCount};
    TempSonicReference gesture_reference_;
    TempSonicOnnx model_;
    rl_policy::PolicyExecutor policy_;
};

behavior_manager::motion_planner::HostConfig FakePlannerHost(const std::string &auto_start = "") {
    using behavior_manager::motion_planner::Category;
    behavior_manager::motion_planner::HostConfig host;
    const auto add = [&](const std::string &name, const std::string &type, Category category) {
        behavior_manager::motion_planner::PlannerConfig planner;
        planner.name = name;
        planner.type = type;
        planner.category = category;
        planner.minimum_command = {-1.0F, -1.0F, -1.0F};
        planner.maximum_command = {1.0F, 1.0F, 1.0F};
        planner.context.name = name;
        host.planners.push_back(std::move(planner));
    };
    add("walker", "fake_trajectory", Category::REALTIME);
    add("chooser", "fake_choice", Category::REALTIME);
    add("generator", "fake_generator", Category::OFFLINE);
    host.auto_start = auto_start;
    return host;
}

// A latent planner bypasses the reference encoder: each step the decoder receives the row
// of the latent that belongs to the current RL time, and the same row's auxiliary targets
// leave through AuxiliaryTargets().
void TestSonicLatentPlanner() {
    using Phase = robot_base::PlannerStatus::Phase;
    constexpr int kJoints = 29;
    auto &script = fake_planners::GetScript();
    script.Reset();
    script.latent_dim = 64;
    const TempSonicReference idle(kJoints);
    const TempSonicOnnx encoder(kSonicEncoderProbeOnnx);
    const TempSonicOnnx decoder(kSonicDecoderProbeOnnx);

    Config config;
    config.type = "sonic";
    config.reference_file = idle.Path().string();
    config.future_frames = 10;
    config.future_step = 5;
    config.reference_motion_catalog.default_action = "idle";
    config.reference_motion_catalog.transition_duration = 0.2;
    behavior_manager::policy_adapter::ReferenceMotionConfig standby;
    standby.name = "idle";
    standby.file = idle.Path().string();
    config.reference_motion_catalog.actions.push_back(standby);
    config.encoder.model_path = encoder.Path().string();
    config.encoder.latent_space = "space_a";
    config.auxiliary_joints.names = {"finger_a", "finger_b"};
    config.auxiliary_joints.default_pos = {0.1, -0.1};
    config.auxiliary_joints.kp = {1.0, 1.0};
    config.auxiliary_joints.kd = {0.1, 0.1};
    config.auxiliary_joints.lower = {-0.6, -0.6};
    config.auxiliary_joints.upper = {0.6, 0.6};
    behavior_manager::motion_planner::PlannerConfig brain;
    brain.name = "brain";
    brain.type = "fake_latent";
    brain.minimum_command = {-1.0F, -1.0F, -1.0F};
    brain.maximum_command = {1.0F, 1.0F, 1.0F};
    brain.context.name = "brain";
    brain.context.num_dof = kJoints;
    config.planners.planners.push_back(brain);

    auto policy_config = MakeSonicPolicyConfig(kJoints);
    policy_config.model_path = decoder.Path().string();
    policy_config.action_scale = {1.0};
    policy_config.strict_obs_dim_check = true;
    policy_config.custom_array_dims = {{"sonic_latent", 64}, {"probe_history", 93}};
    rl_policy::ModelInputBindingConfig input;
    input.name = "obs_dict";
    input.source = rl_policy::ModelInputSource::OBSERVATION;
    policy_config.model_io.inputs.push_back(input);
    rl_policy::ModelOutputBindingConfig output;
    output.name = "action";
    output.target = rl_policy::ModelOutputTarget::ACTION;
    policy_config.model_io.outputs.push_back(output);
    policy_config.obs_segments.push_back({{"sonic_latent"}, "", 0, "oldest_first", true});
    policy_config.obs_segments.push_back({{"probe_history"}, "flat_history", 10, "oldest_first", true});
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);

    robot_base::RobotData robot = robot_base::RobotData::Create(kJoints);
    robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
    robot.joint_pos.assign(kJoints, 0.3);

    // The decoder probe returns values 0, 28, 29 and 63 of its latent input.
    struct Session {
        std::unique_ptr<behavior_manager::policy_adapter::PolicyAdapter> adapter;
        robot_base::PlannerRequest request;
        std::array<double, 3> command{};
        std::vector<double> action;
        double time_s = 0.0;
    };
    const auto step = [&](Session &session) {
        static_cast<void>(session.adapter->SelectExecutor(session.command, policy));
        session.adapter->HandlePlannerRequest(session.request);
        session.adapter->PreparePolicySwitch(false, session.time_s);
        const std::vector<float> history(93, 0.0F);
        policy.SetCustomArray("probe_history", history.data(), 93);
        session.adapter->PrepareInputs(robot, session.time_s, policy);
        const std::array<double, 3> zeros = {};
        Eigen::VectorXf observation;
        policy.AssembleObs(zeros, zeros, 0.0, 0.0, 0.0, robot.joint_pos, robot.joint_vel,
            robot.base_quat, zeros, 0.02F, observation);
        policy.Infer(observation, session.action);
        session.time_s += 0.02;
    };
    const auto until = [&](Session &session, const std::function<bool()> &done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (true) {
            step(session);
            if (done()) return true;
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    const auto start = [](Session &session) {
        ++session.request.sequence;
        session.request.operation = robot_base::PlannerRequest::Operation::START;
        session.request.planner = "brain";
    };
    const auto stop = [](Session &session) {
        ++session.request.sequence;
        session.request.operation = robot_base::PlannerRequest::Operation::STOP;
    };
    const auto phase = [](const Session &session) { return session.adapter->PlannerStatus()->phase; };
    const auto near = [](double value, double expected) { return std::abs(value - expected) < 1.0e-5; };
    // Standby: the encoder's tokens of the idle clip, joint 24 at 0.24 and frame 2 joint 1 at 0.01.
    const auto in_standby = [&](const Session &session) {
        return near(session.action[0], 0.0) && near(session.action[1], 0.24) &&
            near(session.action[2], 0.25) && near(session.action[3], 0.01);
    };

    Session session;
    session.adapter = Create(config, policy_config);
    session.adapter->Reset(robot);
    step(session);
    Require(in_standby(session) && session.adapter->AuxiliaryTargets() == nullptr,
        "before a planner starts the decoder follows the encoded standby and no auxiliary target is sent");

    start(session);
    Require(until(session, [&] { return phase(session) == Phase::RUNNING; }), "the latent planner did not run");
    const std::vector<double> *auxiliary = session.adapter->AuxiliaryTargets();
    Require(session.action[0] >= 0.5 - 1.0e-5 && session.action[0] <= 0.59 + 1.0e-5 &&
        near(session.action[1] - session.action[0], 0.028) && near(session.action[3] - session.action[0], 0.063),
        "the decoder must receive a row of the latent instead of the encoder output");
    Require(auxiliary && auxiliary->size() == 2 && near((*auxiliary)[0], -0.5) && near((*auxiliary)[1], -0.5),
        "the row's auxiliary targets must be handed out");

    // A new segment replaces the old one at once; rows advance with RL time and the last is held.
    session.command[0] = 0.2;
    for (int index = 0; index < 13; ++index) {
        step(session);
        const double row_value = 0.7 + 0.01 * std::min(index, 9);
        Require(near(session.action[0], row_value) && near(session.action[1], row_value + 0.028),
            "latent rows must follow the RL time axis: step " + std::to_string(index));
    }
    auxiliary = session.adapter->AuxiliaryTargets();
    Require(auxiliary && near((*auxiliary)[0], -0.6) && near((*auxiliary)[1], -0.6),
        "auxiliary targets must be limited to the configured range");
    Require(!session.adapter->ReadyForPolicySwitch(), "a policy cannot leave while a planner holds the reference");

    // Handing back: the body crossfades from the measured pose (0.3) to the standby clip,
    // auxiliary joints return to their default positions.
    session.command[0] = 0.0;
    stop(session);
    Require(until(session, [&] { return phase(session) != Phase::RUNNING && phase(session) != Phase::STOPPING; }),
        "the latent planner did not stop");
    Require(near(session.action[0], 0.0) && std::abs(session.action[1] - 0.3) < 0.01,
        "the return to standby must start from the measured pose");
    double previous_joint = session.action[1];
    const auto finger_target = [&] {
        const auto *targets = session.adapter->AuxiliaryTargets();
        Require(targets && targets->size() == 2, "fixed hands must stay attached during and after release");
        return targets->front();
    };
    double previous_finger = finger_target();
    Require(std::abs(previous_finger + 0.6) < 0.05, "auxiliary joints must start their return where they were");
    for (int index = 0; index < 15; ++index) {
        step(session);
        const double finger = finger_target();
        Require(session.action[1] <= previous_joint + 1.0e-6 && previous_joint - session.action[1] < 0.02 &&
            finger >= previous_finger - 1.0e-6 && finger - previous_finger < 0.2,
            "the return to standby must be a crossfade");
        previous_joint = session.action[1];
        previous_finger = finger;
    }
    auxiliary = session.adapter->AuxiliaryTargets();
    Require(in_standby(session) && auxiliary && near((*auxiliary)[0], 0.1) && near((*auxiliary)[1], -0.1),
        "after the crossfade the tracker is in standby with auxiliary joints at their defaults");
    Require(session.adapter->ReadyForPolicySwitch(), "a released tracker can hand over to another policy");

    // Segments the policy cannot use fail the planner and leave the standby in place.
    const auto rejected = [&](Session &target, const std::string &reason, const std::string &message) {
        start(target);
        Require(until(target, [&] { return phase(target) == Phase::FAILED; }) &&
            target.adapter->PlannerStatus()->detail.find(reason) != std::string::npos && in_standby(target),
            message);
    };
    script.latent_other_space = true;
    rejected(session, "differs from the policy's", "a latent of another space must be refused");
    script.latent_other_space = false;
    script.latent_aux_dim = 3;
    rejected(session, "auxiliary", "auxiliary targets for another joint count must be refused");
    script.latent_aux_dim = 2;
    script.latent_rows = 1025;
    rejected(session, "rows", "a latent longer than the tracker's buffer must be refused");
    script.latent_rows = 10;
    script.latent_dim = 32;
    rejected(session, "rows of 32", "a latent of another dimension must be refused");
    script.latent_dim = 64;

    // Entering RL again clears the auxiliary targets.
    session.adapter->OnInferenceStopped();
    session.adapter->Reset(robot);
    Require(session.adapter->AuxiliaryTargets() == nullptr, "a reset must stop commanding auxiliary joints");

    // Without a declared latent space the policy does not take latents at all.
    config.encoder.latent_space.clear();
    Session undeclared;
    undeclared.adapter = Create(config, policy_config);
    undeclared.adapter->Reset(robot);
    step(undeclared);
    rejected(undeclared, "does not accept latent/v1", "a policy without a latent space must refuse latents");

    // A planner declaring the type up front must be rejected before the first control cycle.
    config.planners.planners.front().reference_type = &motion_reference::Lookup<motion_reference::Latent>();
    bool refused = false;
    try {
        Create(config, policy_config);
    } catch (const std::invalid_argument &error) {
        refused = std::string(error.what()).find("cannot consume latent/v1") != std::string::npos;
    }
    Require(refused, "unbound reference type must fail when constructing the tracker");
    script.Reset();
}

// A human pose window goes through the encoder's SMPL mode: joint positions as published, root orientations
// relative to the body measured in this step, every other field masked.
void TestSonicSmplWindowPlanner() {
    using Phase = robot_base::PlannerStatus::Phase;
    constexpr int kJoints = 29;
    auto &script = fake_planners::GetScript();
    script.Reset();
    const TempSonicReference idle(kJoints);
    const TempSonicOnnx encoder(kSonicSmplEncoderProbeOnnx);
    const TempSonicOnnx decoder(kSonicDecoderProbeOnnx);

    Config config;
    config.type = "sonic";
    config.reference_file = idle.Path().string();
    config.future_frames = 10;
    config.future_step = 5;
    config.reference_motion_catalog.default_action = "idle";
    config.reference_motion_catalog.transition_duration = 0.2;
    behavior_manager::policy_adapter::ReferenceMotionConfig standby;
    standby.name = "idle";
    standby.file = idle.Path().string();
    config.reference_motion_catalog.actions.push_back(standby);
    config.encoder.model_path = encoder.Path().string();
    behavior_manager::motion_planner::PlannerConfig teleop;
    teleop.name = "teleop";
    teleop.type = "fake_smpl_window";
    teleop.reference_type = &motion_reference::Lookup<motion_reference::SmplWindow>();
    teleop.minimum_command = {-1.0F, -1.0F, -1.0F};
    teleop.maximum_command = {1.0F, 1.0F, 1.0F};
    teleop.context.name = "teleop";
    teleop.context.num_dof = kJoints;
    config.planners.planners.push_back(teleop);

    auto policy_config = MakeSonicPolicyConfig(kJoints);
    policy_config.model_path = decoder.Path().string();
    policy_config.action_scale = {1.0};
    policy_config.strict_obs_dim_check = true;
    policy_config.custom_array_dims = {{"sonic_latent", 64}, {"probe_history", 93}};
    rl_policy::ModelInputBindingConfig input;
    input.name = "obs_dict";
    input.source = rl_policy::ModelInputSource::OBSERVATION;
    policy_config.model_io.inputs.push_back(input);
    rl_policy::ModelOutputBindingConfig output;
    output.name = "action";
    output.target = rl_policy::ModelOutputTarget::ACTION;
    policy_config.model_io.outputs.push_back(output);
    policy_config.obs_segments.push_back({{"sonic_latent"}, "", 0, "oldest_first", true});
    policy_config.obs_segments.push_back({{"probe_history"}, "flat_history", 10, "oldest_first", true});
    rl_policy::PolicyExecutor policy;
    policy.Init(policy_config);

    robot_base::RobotData robot = robot_base::RobotData::Create(kJoints);
    robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
    robot.joint_pos.assign(kJoints, 0.3);

    auto adapter = Create(config, policy_config);
    adapter->Reset(robot);
    robot_base::PlannerRequest request;
    std::array<double, 3> command{};
    Eigen::VectorXf observation;  // Starts with the 64 tokens.
    std::vector<double> action;
    double time_s = 0.0;
    const auto step = [&] {
        static_cast<void>(adapter->SelectExecutor(command, policy));
        adapter->HandlePlannerRequest(request);
        adapter->PreparePolicySwitch(false, time_s);
        const std::vector<float> history(93, 0.0F);
        policy.SetCustomArray("probe_history", history.data(), 93);
        adapter->PrepareInputs(robot, time_s, policy);
        const std::array<double, 3> zeros = {};
        policy.AssembleObs(zeros, zeros, 0.0, 0.0, 0.0, robot.joint_pos, robot.joint_vel,
            robot.base_quat, zeros, 0.02F, observation);
        policy.Infer(observation, action);
        time_s += 0.02;
    };
    const auto until = [&](const std::function<bool(Phase)> &done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (true) {
            step();
            if (done(adapter->PlannerStatus()->phase)) return true;
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    const auto start = [&] {
        ++request.sequence;
        request.operation = robot_base::PlannerRequest::Operation::START;
        request.planner = "teleop";
    };
    // The idle clip in the encoder's robot mode: joint 24 at 0.24 and frame 2 joint 1 at 0.01.
    const auto in_standby = [&] {
        return observation.segment(0, 28).isZero(1.0e-6F) && std::abs(action[1] - 0.24) < 1.0e-5 &&
            std::abs(action[2] - 0.25) < 1.0e-5 && std::abs(action[3] - 0.01) < 1.0e-5;
    };
    // The fake window: joint value i is `value` + 0.001 i, the root faces +y and frame k pitches by 0.1 k rad.
    const auto require_window = [&](float value, bool robot_faces_y, const std::string &message) {
        Eigen::VectorXf expected = Eigen::VectorXf::Zero(64);
        expected[0] = 2.0F;
        int token = 4;
        for (const int joint : {0, 1, 2, 71, 72, 719}) {
            expected[token++] = value + 0.001F * static_cast<float>(joint);
        }
        for (const int frame : {0, 1, 9}) {
            const float c = std::cos(0.1F * static_cast<float>(frame));
            const float s = std::sin(0.1F * static_cast<float>(frame));
            // The first two columns of the rotation, row by row.
            if (robot_faces_y) {
                expected.segment(token, 6) << c, 0.0F, 0.0F, 1.0F, -s, 0.0F;
            } else {
                expected.segment(token, 6) << 0.0F, -1.0F, c, 0.0F, -s, 0.0F;
            }
            token += 6;
        }
        for (int index = 0; index < 64; ++index) {
            Require(std::abs(observation[index] - expected[index]) < 1.0e-5F,
                message + ": token " + std::to_string(index) + " is " + std::to_string(observation[index]) +
                ", expected " + std::to_string(expected[index]));
        }
    };

    step();
    Require(in_standby(), "before a planner starts the decoder follows the encoded standby");
    start();
    Require(until([](Phase phase) { return phase == Phase::RUNNING; }), "the human pose planner did not run");
    require_window(0.5F, false, "the first window must take over at once");
    Require(!adapter->ReadyForPolicySwitch(), "a policy cannot leave while a planner holds the reference");

    // A held window is encoded again in every step, relative to the current body.
    robot.base_quat = {std::sqrt(0.5), 0.0, 0.0, std::sqrt(0.5)};
    step();
    require_window(0.5F, true, "a held window must follow the measured orientation");
    command[0] = 0.2;
    step();
    require_window(0.7F, true, "a new window must replace the old one at once");

    // Handing back: the body crossfades from the measured pose (0.3) to the standby clip. The phase
    // waits for the planner thread, so the encoder mode tells when the window was released.
    command[0] = 0.0;
    ++request.sequence;
    request.operation = robot_base::PlannerRequest::Operation::STOP;
    Require(until([&](Phase) { return observation[0] == 0.0F; }), "the human pose window was not released");
    Require(observation.segment(0, 28).isZero(1.0e-6F) && std::abs(action[1] - 0.3) < 0.01,
        "releasing a human pose window must start from the measured pose");
    double previous = action[1];
    for (int index = 0; index < 15; ++index) {
        step();
        Require(action[1] <= previous + 1.0e-6 && previous - action[1] < 0.02,
            "releasing a human pose window must be a crossfade");
        previous = action[1];
    }
    Require(until([](Phase phase) { return phase != Phase::RUNNING && phase != Phase::STOPPING; }),
        "the human pose planner did not stop");
    Require(in_standby() && adapter->ReadyForPolicySwitch(), "after the crossfade the tracker is in standby");

    // The planner ends its run by itself: handed back in the same way, READY with the reason, and it can run again.
    start();
    Require(until([](Phase phase) { return phase == Phase::RUNNING; }), "the human pose planner did not run again");
    script.finish = true;
    Require(until([&](Phase) { return observation[0] == 0.0F; }) && std::abs(action[1] - 0.3) < 0.01,
        "a finished run must hand back from the measured pose");
    Require(until([](Phase phase) { return phase != Phase::RUNNING && phase != Phase::STOPPING; }) &&
        adapter->PlannerStatus()->phase == Phase::READY && adapter->PlannerStatus()->detail == "finished by itself",
        "a finished run is not a failure and leaves its reason: " + adapter->PlannerStatus()->detail);
    for (int index = 0; index < 20; ++index) step();
    Require(in_standby() && adapter->ReadyForPolicySwitch(), "after a finished run the tracker is in standby");
    script.finish = false;
    start();
    Require(until([](Phase phase) { return phase == Phase::RUNNING; }) && adapter->PlannerStatus()->detail.empty(),
        "the next run must start without the old reason");
    require_window(0.5F, true, "the next run must follow its window");
    ++request.sequence;
    request.operation = robot_base::PlannerRequest::Operation::STOP;
    Require(until([&](Phase phase) { return phase == Phase::READY && in_standby(); }), "the next run did not stop");

    script.invalid_output = true;
    start();
    Require(until([](Phase phase) { return phase == Phase::FAILED; }) && in_standby() &&
        adapter->PlannerStatus()->detail.find("non-finite SMPL window values") != std::string::npos,
        "an invalid window must fail the planner and leave the standby in place");
    script.Reset();

    // Only a separate encoder with the release layout has this input.
    const auto refused = [&](const Config &target) {
        try {
            Create(target, policy_config);
        } catch (const std::invalid_argument &error) {
            return std::string(error.what()).find("cannot consume smpl_window/v1") != std::string::npos;
        }
        return false;
    };
    const TempSonicOnnx heading_encoder(kSonicV11EncoderProbeOnnx);
    Config heading = config;
    heading.encoder.model_path = heading_encoder.Path().string();
    heading.encoder.layout = "v1_1";
    Require(refused(heading), "a v1_1 encoder must refuse human pose windows");
    Config single_model = config;
    single_model.encoder.model_path.clear();
    Require(refused(single_model), "a policy without a separate encoder must refuse human pose windows");
}

void TestSonicPlannerTrajectory() {
    using Phase = robot_base::PlannerStatus::Phase;
    using ActionPhase = robot_base::InteractionStatus::Phase;
    fake_planners::GetScript().Reset();
    SonicPlannerTracker tracker(FakePlannerHost());
    Require(tracker.adapter->PlannerStatus() && tracker.planner().phase == Phase::IDLE,
        "a tracker with planners must report their status");
    Require(std::abs(tracker.Step() - SonicPlannerTracker::kStandby) < 1.0e-6,
        "the tracker must hold its standby before a planner starts");

    tracker.StartPlanner("walker");
    Require(tracker.Until([&] {
        Require(tracker.planner().phase == Phase::RUNNING ||
            std::abs(tracker.reference - SonicPlannerTracker::kStandby) < 1.0e-6,
            "the standby reference must be held while the planner loads");
        return tracker.planner().phase == Phase::RUNNING;
    }), "the planner did not start");
    // Joint 0 of the planner trajectory holds 0.5; the tracker crossfades to it.
    Require(tracker.Settles(0.5), "the tracker did not crossfade to the planner trajectory: " +
        std::to_string(tracker.reference));
    Require(!tracker.adapter->ReadyForPolicySwitch(), "a planner reference must block a policy switch");
    Require(tracker.action().phase == ActionPhase::IDLE && tracker.action().action.empty(),
        "a planner reference is not a catalog action");

    // New plans replace the followed trajectory in place.
    tracker.command = {0.2, 0.0, 0.0};
    Require(tracker.Until([&] { return std::abs(tracker.reference - 0.7) < 1.0e-5; }) && fake_planners::GetScript().last_vx == 0.2F,
        "the velocity command must reach the planner and its plan the tracker: " +
        std::to_string(tracker.reference));

    // Actions wait until the planner has returned the reference.
    tracker.StartAction("gesture");
    tracker.Step();
    Require(!tracker.action().request_accepted && tracker.action().phase == ActionPhase::REJECTED &&
        tracker.action().action == "gesture" && std::abs(tracker.reference - 0.7) < 1.0e-5,
        "an action must be refused while a planner holds the reference");

    tracker.StopPlanner();
    Require(tracker.UntilPhase(Phase::READY), "the planner did not stop");
    Require(tracker.Settles(SonicPlannerTracker::kStandby),
        "the tracker did not crossfade back to its standby: " + std::to_string(tracker.reference));
    Require(tracker.adapter->ReadyForPolicySwitch(), "the standby reference must allow a policy switch");
    tracker.command = {0.0, 0.0, 0.0};
    tracker.StartAction("gesture");
    tracker.Step();
    Require(tracker.action().request_accepted && tracker.action().phase == ActionPhase::BLEND_IN,
        "actions must work again once the planner has stopped");

    // A planner cannot take the reference from a running action.
    tracker.StartPlanner("walker");
    tracker.Step();
    Require(!tracker.planner().request_accepted && tracker.planner().phase == Phase::READY &&
        tracker.planner().detail.find("tracker") != std::string::npos,
        "a planner start must be refused while an action plays");

    // The model joint order is mapped from the robot joint order of the trajectory.
    fake_planners::GetScript().Reset();
    std::vector<int> swapped(SonicPlannerTracker::kJointCount);
    for (int joint = 0; joint < SonicPlannerTracker::kJointCount; ++joint) swapped[joint] = joint;
    std::swap(swapped[0], swapped[5]);
    SonicPlannerTracker mapped(FakePlannerHost(), swapped);
    mapped.StartPlanner("walker");
    Require(mapped.UntilPhase(Phase::RUNNING) && mapped.Settles(0.505),
        "model joint 0 must read robot joint 5 of the planner trajectory: " +
        std::to_string(mapped.reference));
    std::cout << "SONIC planner trajectory: PASS" << std::endl;
}

void TestSonicPlannerActions() {
    using Phase = robot_base::PlannerStatus::Phase;
    using ActionPhase = robot_base::InteractionStatus::Phase;
    fake_planners::GetScript().Reset();
    SonicPlannerTracker tracker(FakePlannerHost());
    tracker.StartPlanner("chooser");
    Require(tracker.UntilPhase(Phase::RUNNING), "the decision planner did not start");
    // The planner first selects "idle": played as an action, it ends on its last frame (0.01).
    Require(tracker.Settles(0.01), "the tracker did not play the action the planner selected first: " +
        std::to_string(tracker.reference));

    // A velocity command makes the planner select the gesture from the tracker's catalog.
    tracker.command = {0.3, 0.0, 0.0};
    double peak = 0.0;
    for (int step = 0; step < 30; ++step) peak = std::max(peak, tracker.Step());
    Require(peak >= SonicPlannerTracker::kGesture - 1.0e-6,
        "the tracker did not play the selected catalog action: " + std::to_string(peak));
    Require(tracker.planner().phase == Phase::RUNNING && tracker.action().phase == ActionPhase::IDLE,
        "an action selected by the planner is reported by the planner status only");
    tracker.StartAction("gesture");
    tracker.Step();
    Require(tracker.action().phase == ActionPhase::REJECTED,
        "operator actions must be refused while the planner chooses them");

    // On a zero command the planner finishes the gesture and returns to the standby action.
    tracker.command = {0.0, 0.0, 0.0};
    tracker.StopPlanner();
    Require(tracker.UntilPhase(Phase::READY), "the decision planner did not stop");
    Require(tracker.Settles(SonicPlannerTracker::kStandby), "the tracker did not return to its standby");
    Require(tracker.adapter->ReadyForPolicySwitch(), "the released tracker must allow a policy switch");

    // An action that the catalog does not contain is a planner failure, not a tracker fault.
    tracker.StartPlanner("chooser", "moonwalk");
    Require(tracker.UntilPhase(Phase::FAILED) &&
        tracker.planner().detail.find("moonwalk") != std::string::npos,
        "an unknown action name must fail the planner");
    Require(tracker.Settles(SonicPlannerTracker::kStandby), "a failed planner must leave the standby reference");
    std::cout << "SONIC planner action selection: PASS" << std::endl;
}

void TestSonicPlannerOffline() {
    using Phase = robot_base::PlannerStatus::Phase;
    fake_planners::GetScript().Reset();
    fake_planners::GetScript().generate_delay_ms = 60;
    SonicPlannerTracker tracker(FakePlannerHost());
    tracker.Step();
    tracker.StartPlanner("generator", "raise both arms");
    bool generating = false;
    Require(tracker.Until([&] {
        generating = generating || tracker.planner().phase == Phase::GENERATING;
        return tracker.planner().phase == Phase::RUNNING;
    }) && generating, "the offline planner did not generate a motion");
    // The generated motion (0.5 s holding 0.7 on joint 0) plays once, then standby returns.
    double peak = 0.0;
    float progress = 0.0F;
    Require(tracker.Until([&] {
        peak = std::max(peak, tracker.reference);
        progress = std::max(progress, tracker.planner().progress);
        return tracker.planner().phase == Phase::READY;
    }), "the generated motion did not finish");
    Require(std::abs(peak - 0.7) < 1.0e-5 && progress > 0.5F,
        "the generated motion was not played to its end: peak=" + std::to_string(peak));
    Require(tracker.Settles(SonicPlannerTracker::kStandby), "the tracker did not return to its standby");

    // An offline planner may also answer with a catalog action.
    tracker.StartPlanner("generator", "action:gesture");
    peak = 0.0;
    Require(tracker.UntilPhase(Phase::RUNNING), "the offline planner did not select an action");
    Require(tracker.Until([&] {
        peak = std::max(peak, tracker.reference);
        return tracker.planner().phase == Phase::READY;
    }) && peak >= SonicPlannerTracker::kGesture - 1.0e-6,
        "the selected action was not played once: " + std::to_string(peak));
    Require(tracker.Settles(SonicPlannerTracker::kStandby), "the tracker did not return after the action");
    std::cout << "SONIC offline planner playback: PASS" << std::endl;
}

void TestSonicPlannerPolicySwitch() {
    using Phase = robot_base::PlannerStatus::Phase;
    fake_planners::GetScript().Reset();
    SonicPlannerTracker tracker(FakePlannerHost("walker"));
    // The policy's auto planner starts without an operator request.
    Require(tracker.UntilPhase(Phase::RUNNING) && tracker.Settles(0.5),
        "the auto planner did not take the reference");
    tracker.command = {0.3, 0.0, 0.0};
    tracker.Step();

    // A policy switch first returns the reference to standby, then reports ready.
    fake_planners::GetScript().settled = false;
    tracker.switching = true;
    tracker.Step();
    Require(tracker.planner().phase == Phase::STOPPING && !tracker.adapter->ReadyForPolicySwitch(),
        "the switch must wait for the planner to settle");
    tracker.StartPlanner("walker");
    tracker.Step();
    Require(tracker.planner().phase == Phase::STOPPING, "a start during the switch must not keep the planner");
    fake_planners::GetScript().settled = true;
    Require(tracker.Until([&] { return tracker.adapter->ReadyForPolicySwitch(); }),
        "the tracker never became ready for the switch");
    Require(std::abs(tracker.reference - SonicPlannerTracker::kStandby) < 1.0e-5 &&
        !tracker.planner().request_accepted,
        "the tracker must be back on its standby before another policy takes over");

    // Leaving RL stops the inference thread first; the adapter then suspends the planner.
    fake_planners::GetScript().Reset();
    SonicPlannerTracker leaving(FakePlannerHost());
    leaving.StartPlanner("walker");
    Require(leaving.UntilPhase(Phase::RUNNING), "the planner did not start");
    leaving.adapter->OnInferenceStopped();
    Require(leaving.planner().phase != Phase::RUNNING, "leaving RL must release the planner");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (fake_planners::GetScript().destroyed == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    Require(fake_planners::GetScript().destroyed == 1, "leaving RL must unload the planner");
    // Entering RL again resets the adapter and accepts a fresh request sequence.
    leaving.adapter->Reset(leaving.robot);
    leaving.request = {};
    leaving.time_s = 0.0;
    Require(std::abs(leaving.Step() - SonicPlannerTracker::kStandby) < 1.0e-6 &&
        leaving.planner().phase == Phase::IDLE, "a new RL session must start on the standby reference");
    leaving.StartPlanner("walker");
    Require(leaving.UntilPhase(Phase::RUNNING) && leaving.Settles(0.5),
        "the planner must be usable in the next RL session");
    std::cout << "SONIC planner policy switch: PASS" << std::endl;
}

// The registered SONIC planner type end to end: YAML, background load, plans in the tracker.
void TestSonicPlannerPlugin() {
    using Phase = robot_base::PlannerStatus::Phase;
    const TempSonicReference reference(29);
    const TempSonicOnnx planner_model(kPlannerContextRepeatOnnx);
    const TempReference yaml("sonic_planner_plugin", SonicPlannerYaml(reference.Path(),
        "  walker:\n"
        "    type: sonic_planner\n"
        "    command: {limits: {max_vx: 1, max_vy: 1, max_wz: 1}}\n"
        "    model_path: " + planner_model.Path().string() + "\n"
        "    replan_interval: 0.2\n"
        "    runtime: {provider: cpu, threads: 1}\n",
        "          planners: [walker]\n"));
    const auto config = LoadConfig(yaml.Path().string(), "tracker", fs::temp_directory_path().string());
    SonicPlannerTracker tracker(config.planners);
    tracker.StartPlanner("walker");
    Require(tracker.UntilPhase(Phase::RUNNING, 20000), "the SONIC planner did not start: " +
        tracker.planner().detail);
    Require(tracker.Until([&] { return tracker.planner().plan_count >= 1; }, 10000),
        "the SONIC planner did not publish a plan");
    const uint32_t plans = tracker.planner().plan_count;
    tracker.command = {0.3, 0.0, 0.0};
    Require(tracker.Until([&] { return tracker.planner().plan_count > plans; }, 10000),
        "a velocity command did not trigger a new plan");
    Require(tracker.planner().last_plan_ms > 0.0F && tracker.planner().phase == Phase::RUNNING,
        "plan statistics must be reported");
    tracker.command = {0.0, 0.0, 0.0};
    tracker.StopPlanner();
    Require(tracker.UntilPhase(Phase::READY, 15000), "the SONIC planner did not stop: " +
        tracker.planner().detail);
    // The model stays loaded, so the next start only reseeds it.
    tracker.StartPlanner("walker");
    Require(tracker.UntilPhase(Phase::RUNNING, 10000), "the SONIC planner did not restart");
    tracker.adapter->OnInferenceStopped();
    std::cout << "SONIC planner type: PASS" << std::endl;
}

// The planner path through the behavior manager: requests arrive in the command, the RL
// state hands them to the tracker policy, and the manager reports the planner status.
void TestPlannerRuntime() {
    using Phase = robot_base::PlannerStatus::Phase;
    using Operation = robot_base::PlannerRequest::Operation;
    using State = behavior_manager::StateName;
    auto &script = fake_planners::GetScript();
    script.Reset();
    const TempSonicReference reference(29);
    const TempSonicOnnx model;
    const auto row = [](const std::string &value) {
        std::string text = "[" + value;
        for (int joint = 1; joint < 29; ++joint) text += ", " + value;
        return text + "]";
    };
    const TempReference yaml("planner_runtime",
        "robot_base:\n"
        "  name: planner_runtime_test\n"
        "  robot_dir: .\n"
        "  num_dof: 29\n"
        "  default_joint_pos: " + row("0") + "\n"
        "  kp: " + row("1") + "\n"
        "  kd: " + row("0.1") + "\n"
        "behavior_manager:\n"
        "  damp_kd: " + row("0.1") + "\n"
        "  home: {gain_ramp_duration: 0.01, move_duration: 0.01}\n"
        "  zero: {move_duration: 0.01, settle_duration: 0.01}\n"
        "motion_planners:\n"
        "  walker: {type: fake_trajectory, command: {limits: {max_vx: 1, max_vy: 1, max_wz: 1}}}\n"
        "  generator: {type: fake_generator, category: offline}\n"
        "sonic_actions:\n"
        "  action_names: [idle]\n"
        "  default_action: idle\n"
        "  actions:\n"
        "    idle: {file: " + reference.Path().string() + "}\n"
        "rl_policy:\n"
        "  type: onnx_infer\n"
        "  rl_dt: 0.02\n"
        "  onnx_infer:\n"
        "    default_policy: tracker\n"
        "    policy_names: [tracker]\n"
        "    policies:\n"
        "      tracker:\n"
        "        model_path: " + model.Path().string() + "\n"
        "        runtime: {provider: cpu}\n"
        "        model_io:\n"
        "          inputs: [{name: reference_obs, source: external}, {name: obs, source: observation}]\n"
        "          outputs: [{name: action, target: action}]\n"
        "        action_scale: [1.0]\n"
        "        rl_default_pos: " + row("0") + "\n"
        "        kp: " + row("1") + "\n"
        "        kd: " + row("0.1") + "\n"
        "        observation:\n"
        "          segment_0_terms: [gravity]\n"
        "        policy_adapter:\n"
        "          type: sonic\n"
        "          catalog: sonic_actions\n"
        "          future_frames: 10\n"
        "          future_step: 5\n"
        "          planners: [walker, generator]\n");
    behavior_manager::BehaviorManagerClass manager(yaml.Path().string());
    manager.Init();
    auto sensor = robot_base::RobotData::FromYaml(yaml.Path().string());
    robot_base::Command command;
    const auto step = [&] {
        sensor.time += 0.001;
        manager.SetSensorData(sensor);
        manager.SetCommand(command);
        manager.Step(0.001F, 0.02F);
        Require(!manager.CurrentFault().latched, "unexpected fault: " + manager.CurrentFault().detail);
        Require(transport::CanEncodePlannerStatus(manager.CurrentPlannerStatus()),
            "the planner status cannot be transmitted");
    };
    const auto tick = [&](int count) {
        for (int index = 0; index < count; ++index) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            step();
        }
    };
    const auto until = [&](const std::function<bool()> &done, int timeout_ms = 5000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (!done()) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            tick(1);
        }
        return true;
    };
    // Holds a state key until the state is entered: HOME and RL wait for the policy of
    // the next RL session, which is prepared in the background.
    const auto key = [&](int value, State expected) {
        command.key = value;
        const bool entered = until([&] { return manager.CurrentState() == expected; });
        command.key = 0;
        Require(entered, "the state request was blocked: key " + std::to_string(value));
    };
    const auto request = [&](uint64_t sequence, Operation operation, const std::string &planner = "",
            const std::string &argument = "") {
        command.planner = {sequence, operation, planner, argument};
    };
    const auto status = [&] { return manager.CurrentPlannerStatus(); };
    const auto enter_rl = [&] {
        key(1, State::DAMP);
        key(4, State::HOME);
        tick(30);
        key(2, State::ZERO);
        tick(30);
        key(3, State::RL);
        tick(50);
    };

    // Outside RL nothing can answer the request; the manager reports the rejection.
    request(1, Operation::START, "walker");
    step();
    Require(status().sequence == 1 && !status().request_accepted && status().phase == Phase::IDLE &&
        status().planner == "walker" && status().detail.find("RL state") != std::string::npos,
        "a planner request outside RL must be rejected by the manager");
    Require(script.constructed == 0, "a planner was created outside RL");

    enter_rl();
    Require(status().phase == Phase::IDLE && status().sequence == 0 && script.constructed == 0,
        "entering RL must not start a planner that is not configured to start");
    request(2, Operation::START, "walker");
    Require(until([&] { return status().phase == Phase::RUNNING; }),
        "the planner did not start in the RL state: " + status().detail);
    Require(status().sequence == 2 && status().request_accepted && status().planner == "walker" &&
        script.constructed == 1 && script.started == 1, "the start request was not reported");
    // The reference of the planner reaches the joint targets; action[1] is joint 1.
    Require(until([&] { return std::abs(manager.GetOutput().target_pos[1] - 0.5) < 1.0e-3; }),
        "the planner reference did not reach the joint targets");
    command.vx = 0.3F;
    Require(until([&] { return script.last_vx == 0.3F &&
            std::abs(manager.GetOutput().target_pos[1] - 0.8) < 1.0e-3; }),
        "the velocity command did not reach the planner");
    Require(status().plan_count >= 2, "plans were not counted");
    // The same sequence is handled once; an action cannot start while the planner runs.
    command.interaction = {1, robot_base::InteractionRequest::Operation::START, "idle"};
    tick(60);
    Require(status().phase == Phase::RUNNING && script.started == 1 &&
        !manager.CurrentInteractionStatus().request_accepted &&
        manager.CurrentInteractionStatus().sequence == 1, "an action started while the planner ran");
    command.interaction = {};
    command.vx = 0.0F;
    request(3, Operation::STOP);
    Require(until([&] { return status().phase == Phase::READY; }), "the planner did not stop");
    Require(status().sequence == 3 && status().request_accepted && script.stopped == 1,
        "the stop request was not reported");
    Require(until([&] { return std::abs(manager.GetOutput().target_pos[1]) < 1.0e-3; }),
        "the tracker did not return to its standby reference");

    // Leaving RL unloads the planner; requests are rejected again.
    request(4, Operation::START, "walker");
    Require(until([&] { return status().phase == Phase::RUNNING; }), "the planner did not restart");
    key(1, State::DAMP);
    Require(until([&] { return script.destroyed == script.constructed; }),
        "the planner survived the end of the RL state");
    Require(status().phase == Phase::IDLE && status().sequence == 0,
        "the planner status outlived the RL state");
    request(5, Operation::STOP);
    step();
    Require(status().sequence == 5 && !status().request_accepted, "a stop outside RL must be rejected");

    // An offline planner generates one motion from the request argument.
    enter_rl();
    Require(status().phase == Phase::IDLE, "a new RL session must start without a planner");
    request(6, Operation::START, "generator", "wave twice");
    Require(until([&] { return status().phase == Phase::RUNNING; }),
        "the generated motion did not start: " + status().detail);
    {
        std::lock_guard<std::mutex> lock(script.mutex);
        Require(script.argument == "wave twice", "the request argument did not reach the planner");
    }
    Require(status().sequence == 6 && status().planner == "generator" && script.generated == 1,
        "the generation request was not reported");
    Require(until([&] { return status().phase == Phase::READY; }), "the generated motion did not finish");
    key(-1, State::POWER_OFF);
    Require(until([&] { return script.destroyed == script.constructed; }),
        "the planner survived power-off");
    std::cout << "planner requests through the RL state: PASS" << std::endl;
}

void TestJointTrajectoryTakeover(bool column_major = false) {
    const TempJointTrajectory trajectory(column_major);
    Config config;
    config.type = "joint_trajectory";
    config.joint_trajectory.applied_action_term = "applied_action";
    config.joint_trajectory.blend_in_duration = 0.0;
    config.joint_trajectory.blend_out_duration = 0.0;
    behavior_manager::policy_adapter::JointTrajectoryActionConfig action_config;
    action_config.name = "wave";
    action_config.file = trajectory.Path().string();
    action_config.joint_indices = {1, 3};
    action_config.motion_fps = 50.0;
    action_config.hold_last_frame = true;
    config.joint_trajectory.actions.push_back(action_config);

    rl_policy::PolicyExecutorConfig policy_config;
    policy_config.rl_default_pos = {0.0, 0.2, 0.0, -0.1};
    policy_config.action_joint_index = {0, 1, 2, 3};
    policy_config.action_scale = {1.0, 2.0, 1.0, 0.5};
    auto adapter = Create(config, policy_config);
    Require(adapter && std::string(adapter->Type()) == "joint_trajectory",
        "未创建 joint_trajectory adapter");

    robot_base::RobotData robot;
    robot.num_dof = 4;
    robot.joint_pos = policy_config.rl_default_pos;
    robot.joint_vel.assign(4, 0.0);
    adapter->Reset(robot);
    robot_base::InteractionRequest request;
    request.sequence = 1;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "wave";
    adapter->HandleInteractionRequest(request, 0.0);

    rl_policy::PolicyExecutor policy;
    std::vector<double> policy_action = {0.1, 0.2, 0.3, 0.4};
    adapter->PrepareInputs(robot, 0.0, policy);
    adapter->OnAction(policy_action);
    Require(std::abs(policy_action[0] - 0.1) < 1.0e-9 &&
            std::abs(policy_action[2] - 0.3) < 1.0e-9,
        "joint_trajectory 改写了未接管关节");
    Require(std::abs(policy_action[1] - 0.5) < 1.0e-6 &&
            std::abs(policy_action[3] + 1.0) < 1.0e-6,
        "joint_trajectory 首帧目标换算错误");

    adapter->PrepareInputs(robot, 0.01, policy);
    adapter->OnAction(policy_action);
    Require(std::abs(policy_action[1] - 0.55) < 1.0e-6 &&
            std::abs(policy_action[3] + 0.8) < 1.0e-6,
        "joint_trajectory 帧间插值错误");

    policy_action = {0.11, 0.22, 0.33, 0.44};
    adapter->PrepareInputs(robot, 0.02, policy);
    adapter->OnAction(policy_action);
    Require(std::abs(policy_action[1] - 0.6) < 1.0e-6 &&
            std::abs(policy_action[3] + 0.6) < 1.0e-6,
        "joint_trajectory 插值或末帧保持错误");
    Require(adapter->GetInteractionStatus().phase ==
            robot_base::InteractionStatus::Phase::HOLDING &&
            adapter->GetInteractionStatus().request_accepted,
        "joint_trajectory 未进入 HOLDING");

    request.sequence = 2;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "wave";
    adapter->HandleInteractionRequest(request, 0.025);
    Require(adapter->GetInteractionStatus().sequence == 2 &&
            !adapter->GetInteractionStatus().request_accepted &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::HOLDING,
        "joint_trajectory 未明确拒绝执行中的重复 START");

    request.sequence = 3;
    request.operation = robot_base::InteractionRequest::Operation::CANCEL;
    request.action.clear();
    adapter->HandleInteractionRequest(request, 0.03);
    policy_action = {0.12, 0.23, 0.34, 0.45};
    adapter->PrepareInputs(robot, 0.03, policy);
    adapter->OnAction(policy_action);
    Require(std::abs(policy_action[1] - 0.23) < 1.0e-9 &&
            std::abs(policy_action[3] - 0.45) < 1.0e-9 &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::FINISHED,
        "joint_trajectory 未平滑交还策略控制权");

    const TempReference yaml("joint_trajectory_yaml",
        "interaction_catalog:\n"
        "  action_names: [wave]\n"
        "  motion_fps: 50\n"
        "  actions:\n"
        "    wave:\n"
        "      file: " + trajectory.Path().string() + "\n"
        "      joint_indices: [1, 3]\n"
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      stand:\n"
        "        policy_adapter:\n"
        "          type: joint_trajectory\n"
        "          catalog: interaction_catalog\n"
        "          applied_action_term: applied_action\n");
    const auto loaded = LoadConfig(yaml.Path().string(), "stand",
        fs::temp_directory_path().string());
    Require(loaded.joint_trajectory.actions.size() == 1 &&
            loaded.joint_trajectory.actions[0].name == "wave" &&
            loaded.joint_trajectory.actions[0].joint_indices ==
                std::vector<int>({1, 3}),
        "joint_trajectory YAML catalog 加载错误");
}

void TestJointTrajectoryBlendAndCancel() {
    const TempJointTrajectory trajectory;
    Config config;
    config.type = "joint_trajectory";
    config.joint_trajectory.applied_action_term = "applied_action";
    config.joint_trajectory.blend_in_duration = 0.2;
    config.joint_trajectory.blend_out_duration = 0.2;
    behavior_manager::policy_adapter::JointTrajectoryActionConfig action_config;
    action_config.name = "wave";
    action_config.file = trajectory.Path().string();
    action_config.joint_indices = {1, 3};
    action_config.motion_fps = 50.0;
    config.joint_trajectory.actions.push_back(action_config);

    rl_policy::PolicyExecutorConfig policy_config;
    policy_config.rl_default_pos = {0.0, 0.2, 0.0, -0.1};
    policy_config.action_joint_index = {0, 1, 2, 3};
    policy_config.action_scale = {1.0, 2.0, 1.0, 0.5};
    auto adapter = Create(config, policy_config);

    robot_base::RobotData robot;
    robot.num_dof = 4;
    robot.joint_pos = policy_config.rl_default_pos;
    robot.joint_vel.assign(4, 0.0);
    adapter->Reset(robot);
    rl_policy::PolicyExecutor policy;

    const std::vector<double> policy_action = {0.1, 0.2, 0.3, 0.4};
    auto action = policy_action;
    adapter->PrepareInputs(robot, 0.0, policy);
    adapter->OnAction(action);

    robot_base::InteractionRequest request;
    request.sequence = 1;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "wave";
    adapter->HandleInteractionRequest(request, 1.0);

    action = policy_action;
    adapter->PrepareInputs(robot, 1.0, policy);
    adapter->OnAction(action);
    Require(std::abs(action[1] - 0.2) < 1.0e-9 &&
            std::abs(action[3] - 0.4) < 1.0e-9,
        "joint_trajectory blend-in 起点未保持策略输出");

    action = policy_action;
    adapter->PrepareInputs(robot, 1.1, policy);
    adapter->OnAction(action);
    Require(std::abs(action[1] - 0.35) < 1.0e-6 &&
            std::abs(action[3] + 0.3) < 1.0e-6,
        "joint_trajectory blend-in 中点错误");

    action = policy_action;
    adapter->PrepareInputs(robot, 1.21, policy);
    adapter->OnAction(action);
    Require(std::abs(action[0] - policy_action[0]) < 1.0e-9 &&
            std::abs(action[2] - policy_action[2]) < 1.0e-9 &&
            std::abs(action[1] - 0.55) < 1.0e-6 &&
            std::abs(action[3] + 0.8) < 1.0e-6,
        "joint_trajectory blend-in 后的轨迹插值错误");

    request.sequence = 2;
    request.operation = robot_base::InteractionRequest::Operation::CANCEL;
    request.action.clear();
    adapter->HandleInteractionRequest(request, 1.21);

    action = policy_action;
    adapter->PrepareInputs(robot, 1.31, policy);
    adapter->OnAction(action);
    Require(std::abs(action[1] - 0.375) < 1.0e-6 &&
            std::abs(action[3] + 0.2) < 1.0e-6,
        "joint_trajectory blend-out 中点错误");

    action = policy_action;
    adapter->PrepareInputs(robot, 1.41, policy);
    adapter->OnAction(action);
    Require(std::abs(action[1] - policy_action[1]) < 1.0e-9 &&
            std::abs(action[3] - policy_action[3]) < 1.0e-9 &&
            adapter->GetInteractionStatus().phase ==
                robot_base::InteractionStatus::Phase::FINISHED,
        "joint_trajectory blend-out 未平滑交还策略控制权");
    request.sequence = 3;
    request.operation = robot_base::InteractionRequest::Operation::START;
    request.action = "wave";
    adapter->HandleInteractionRequest(request, 2.0);
    adapter->PrepareInputs(robot, 2.01, policy);
    Require(!adapter->ReadyForPolicySwitch(), "trajectory handed off with an active clip");
    adapter->PreparePolicySwitch(true, 2.01);
    adapter->PrepareInputs(robot, 2.22, policy);
    action = policy_action;
    adapter->OnAction(action);
    Require(adapter->ReadyForPolicySwitch(), "trajectory handoff did not finish blend-out");
}

void TestConfiguredPolicy(const std::string &yaml_path,
    const std::string &robot_dir,
    const std::string &policy_name) {
    const auto loaded = rl_policy::LoadPolicyConfigFromYaml(
        yaml_path, policy_name, robot_dir);
    const auto adapter_config =
        LoadConfig(yaml_path, policy_name, robot_dir);
    auto adapter = Create(adapter_config, loaded.exec_cfg);
    Require(adapter != nullptr, "配置未创建 policy_adapter");

    robot_base::RobotData robot;
    robot.num_dof = static_cast<int>(loaded.exec_cfg.rl_default_pos.size());
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    robot.joint_pos = loaded.exec_cfg.rl_default_pos;
    robot.joint_vel.assign(robot.num_dof, 0.0);
    adapter->Reset(robot);

    rl_policy::PolicyExecutor policy;
    policy.Init(loaded.exec_cfg);
    adapter->PrepareInputs(robot, 0.0, policy);
    const std::array<double, 3> zeros3 = {};
    const std::array<double, 4> identity_quat = {1.0, 0.0, 0.0, 0.0};
    Eigen::VectorXf observation;
    policy.AssembleObs(zeros3, zeros3, 0.0, 0.0, 0.0,
        robot.joint_pos, robot.joint_vel, identity_quat, zeros3,
        0.02F, observation);
    Require(observation.size() == policy.ObsDim(),
        "配置策略观测维度错误");

    std::vector<double> action;
    policy.Infer(observation, action);
    const std::vector<double> raw_action = action;
    adapter->OnAction(action);
    std::vector<double> target_pos;
    policy.MapActionToTargetPos(action, target_pos);
    Require(target_pos.size() == loaded.exec_cfg.rl_default_pos.size(),
        "配置策略目标关节维度错误");
    Require(std::all_of(target_pos.begin(), target_pos.end(),
        [](double value) { return std::isfinite(value); }),
        "配置策略目标关节包含非有限值");

    double max_reference_error = 0.0;
    if (adapter_config.reference_action.Enabled()) {
        const auto reference =
            cnpy::npz_load(adapter_config.reference_file, "joint_pos");
        Require(reference.shape.size() == 2 &&
                reference.shape[0] > 0 &&
                reference.shape[1] == target_pos.size() &&
                reference.word_size == sizeof(float),
            "reference_action 集成测试参考轨迹格式错误");
        const float *reference_frame = reference.data<float>();
        for (const int joint_index :
                adapter_config.reference_action.joint_indices) {
            int action_index = joint_index;
            if (!loaded.exec_cfg.action_joint_index.empty()) {
                const auto position = std::find(
                    loaded.exec_cfg.action_joint_index.begin(),
                    loaded.exec_cfg.action_joint_index.end(), joint_index);
                Require(position != loaded.exec_cfg.action_joint_index.end(),
                    "reference_action 关节未被 action 控制");
                action_index = static_cast<int>(std::distance(
                    loaded.exec_cfg.action_joint_index.begin(), position));
            }
            const double residual = std::clamp(raw_action[action_index],
                -adapter_config.reference_action.residual_clip,
                adapter_config.reference_action.residual_clip) *
                adapter_config.reference_action.residual_scale;
            const double expected = reference_frame[joint_index] + residual;
            max_reference_error = std::max(max_reference_error,
                std::abs(target_pos[joint_index] - expected));
        }
        Require(max_reference_error < 1.0e-5,
            "reference_action 最终关节目标与训练公式不一致");
    }
    double max_interaction_error = 0.0;
    std::size_t interaction_frames_checked = 0;
    std::size_t reference_actions_checked = 0;
    if (adapter_config.joint_trajectory.Enabled()) {
        std::vector<double> policy_only_target;
        policy.MapActionToTargetPos(raw_action, policy_only_target);
        for (const auto &clip_config :
                adapter_config.joint_trajectory.actions) {
            adapter->Reset(robot);
            robot_base::InteractionRequest request;
            request.sequence = 1;
            request.operation =
                robot_base::InteractionRequest::Operation::START;
            request.action = clip_config.name;
            adapter->HandleInteractionRequest(request, 0.0);

            const auto positions =
                cnpy::npz_load(clip_config.file, "joint_pos");
            for (std::size_t frame = 0; frame < positions.shape[0]; ++frame) {
                const double sample_time =
                    adapter_config.joint_trajectory.blend_in_duration +
                    frame / (clip_config.motion_fps *
                        clip_config.playback_speed);
                adapter->PrepareInputs(robot, sample_time, policy);
                auto interaction_action = raw_action;
                adapter->OnAction(interaction_action);
                policy.MapActionToTargetPos(interaction_action, target_pos);
                std::vector<bool> overridden(target_pos.size(), false);
                for (std::size_t column = 0;
                    column < clip_config.joint_indices.size(); ++column) {
                    const int joint = clip_config.joint_indices[column];
                    overridden[joint] = true;
                    const std::size_t offset = positions.fortran_order
                        ? column * positions.shape[0] + frame
                        : frame * positions.shape[1] + column;
                    const double expected = positions.word_size == sizeof(float)
                        ? static_cast<double>(positions.data<float>()[offset])
                        : positions.data<double>()[offset];
                    max_interaction_error = std::max(max_interaction_error,
                        std::abs(target_pos[joint] - expected));
                }
                for (std::size_t joint = 0; joint < target_pos.size(); ++joint) {
                    if (!overridden[joint]) {
                        Require(std::abs(target_pos[joint] -
                                policy_only_target[joint]) < 1.0e-9,
                            "joint_trajectory 改写了未接管关节");
                    }
                }
                ++interaction_frames_checked;
            }
        }
        Require(max_interaction_error < 1.0e-5,
            "joint_trajectory 最终关节目标与轨迹不一致");
    }
    if (adapter_config.reference_motion_catalog.Enabled()) {
        for (const auto &motion :
                adapter_config.reference_motion_catalog.actions) {
            adapter->Reset(robot);
            robot_base::InteractionRequest request;
            request.sequence = 1;
            request.operation =
                robot_base::InteractionRequest::Operation::START;
            request.action = motion.name;
            adapter->HandleInteractionRequest(request, 0.0);
            Require(adapter->GetInteractionStatus().request_accepted,
                "reference motion catalog 未接受动作: " + motion.name);
            const double sample_time =
                adapter_config.reference_motion_catalog.transition_duration +
                0.02;
            adapter->PrepareInputs(robot, sample_time, policy);
            policy.Infer(observation, action);
            adapter->OnAction(action);
            policy.MapActionToTargetPos(action, target_pos);
            Require(target_pos.size() ==
                    loaded.exec_cfg.rl_default_pos.size() &&
                    std::all_of(target_pos.begin(), target_pos.end(),
                        [](double value) { return std::isfinite(value); }),
                "reference motion catalog 动作输出非法: " + motion.name);
            ++reference_actions_checked;
        }
    }
    std::cout << "已验证策略配置: " << policy_name
        << ", type=" << adapter->Type()
        << ", robot_dof=" << robot.num_dof
        << ", obs=" << observation.size()
        << ", action=" << raw_action.size()
        << ", reference_action_max_error=" << max_reference_error
        << ", interaction_max_error=" << max_interaction_error
        << ", interaction_frames_checked=" << interaction_frames_checked
        << ", reference_actions_checked=" << reference_actions_checked
        << std::endl;
}

}  // namespace

int main(int argc, char **argv) {
    try {
        if (argc != 1 && argc != 4) {
            std::cerr << "Usage: " << argv[0]
                << " [YAML ROBOT_DIR POLICY_NAME]" << std::endl;
            return 2;
        }
        fake_planners::Register();
        TestBfmVelocitySmoothing();
        TestHistoryActorCommands();
        TestProtomotionsDynamicDimensions();
        TestMjlabZip64AndUnicodeMetadata();
        TestMjlabReferenceResidualAction();
        TestMjlabOriginAlignment();
        TestMjlabReferenceActionYaml();
        TestManualReferencePlayback();
        TestSonicReferenceAndConfig();
        TestActionReferencePaths();
        TestInstinctMJReferenceConfig();
        TestSonicPlannerConfig();
        TestPlannerActionCatalog();
        TestSonicPlannerCheckCadence();
        TestSonicPlannerScheduling(PlannerPlacement::kInherit);
        TestSonicPlannerScheduling(PlannerPlacement::kThreadAffinity);
        TestSonicPlannerScheduling(PlannerPlacement::kWorkerAffinity);
        TestSonicPlannerScheduling(PlannerPlacement::kIdle);
        TestSonicPlannerLateBlend();
        TestSonicPlannerTrackerDoesNotBlock();
        TestSonicPrepareInputs();
        TestSonicExternalTakeover();
        TestSonicV11Layout();
        TestSonicSplitInference();
        TestSonicLatentPlanner();
        TestSonicSmplWindowPlanner();
        TestSonicMotionCatalogPlayback();
        TestSonicPlannerTrajectory();
        TestSonicPlannerActions();
        TestSonicPlannerOffline();
        TestSonicPlannerPolicySwitch();
        TestSonicPlannerPlugin();
        TestPlannerRuntime();
        TestJointTrajectoryTakeover();
        TestJointTrajectoryTakeover(true);
        TestJointTrajectoryBlendAndCancel();
        if (argc == 4) {
            TestConfiguredPolicy(argv[1], argv[2], argv[3]);
        }
        std::cout << "policy_adapter 动态维度测试完成" << std::endl;
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "policy_adapter 动态维度测试失败: "
            << error.what() << std::endl;
        return 1;
    }
}
