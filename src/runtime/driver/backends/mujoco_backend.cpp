/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_backend.cpp
 * @brief MuJoCo adapter for the generic driver runtime
 */

#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>
#include <type_traits>
#ifdef HAS_SIM_DEPTH
#include <mujoco/mujoco.h>
#endif
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "driver_backend.h"
#ifdef HAS_SIM_TERRAIN
#include "height_map/mujoco_height_map.h"
#endif
#ifdef HAS_SIM_DEPTH
#include "depth/mujoco_depth_publisher.h"
#include "rgb/mujoco_camera_publisher.h"
#include "depth/depth_profile_loader.h"
#include "mujoco_scene_task.h"
#endif
#include "mujoco_sim.h"

#include <algorithm>
#include "robot_base.h"
#include "runtime_logger.h"

namespace driver_runtime {
namespace {

#ifdef HAS_SIM_DEPTH
// The publishers, their private rendering models and the scene's task belong to one
// scene. Rebind the endpoints and warm the CPU buffers on a background thread; the driver
// keeps sending state even if the new camera workers start.
class SceneSensors {
public:
    explicit SceneSensors(const std::string &yaml_path) {
        const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
        // Validate all bindings before any publisher starts its worker.
        std::vector<std::pair<std::string, perception::SimDepthConfig>> bindings;
        std::set<std::string> endpoints;
        auto add_depth = [&](const std::string &source, const std::string &endpoint,
                const std::string &base, const std::string &preview_key) {
            perception::SimDepthConfig config;
            config.profile = perception::depth::LoadProfile(yaml_file, source);
            config.robot_root = yaml_file.Read<std::string>(source + ".robot_root").value();
            config.preview_endpoint = yaml_file.Read<std::string>(preview_key).value_or("");
            if (endpoint.empty() || !endpoints.insert(endpoint).second)
                throw std::runtime_error("empty or duplicate simulation depth endpoint: " + endpoint);
            if (!config.preview_endpoint.empty() && !endpoints.insert(config.preview_endpoint).second)
                throw std::runtime_error("duplicate simulation depth preview endpoint: " + config.preview_endpoint);
            config.fps = yaml_file.Read<double>(base + "fps").value_or(config.fps);
            config.latency_s = yaml_file.Read<double>(base + "latency_s").value_or(config.latency_s);
            const std::string defects = base + "degradation.";
            config.enabled = yaml_file.Read<bool>(defects + "enabled").value_or(config.enabled);
            const int seed = yaml_file.Read<int>(defects + "seed").value_or(42);
            if (seed < 0) throw std::runtime_error("simulation depth seed must be nonnegative");
            config.seed = static_cast<uint32_t>(seed);
            config.random_hole_probability = yaml_file.Read<double>(defects + "random_hole_probability")
                .value_or(config.random_hole_probability);
            config.patch_count = yaml_file.Read<int>(defects + "patch_count").value_or(config.patch_count);
            config.patch_radius_px = yaml_file.Read<int>(defects + "patch_radius_px").value_or(config.patch_radius_px);
            config.edge_threshold_m = yaml_file.Read<double>(defects + "edge_threshold_m").value_or(config.edge_threshold_m);
            config.edge_hole_probability = yaml_file.Read<double>(defects + "edge_hole_probability")
                .value_or(config.edge_hole_probability);
            config.edge_width_px = yaml_file.Read<int>(defects + "edge_width_px").value_or(config.edge_width_px);
            config.hold_frames = yaml_file.Read<int>(defects + "hold_frames").value_or(config.hold_frames);
            config.noise_std_m = yaml_file.Read<double>(defects + "noise_std_m").value_or(config.noise_std_m);
            config.Validate();
            bindings.emplace_back(endpoint, std::move(config));
        };
        const auto primary = yaml_file.Read<std::string>("simulation.mujoco.depth_stream").value_or("perception.depth");
        const auto endpoint = yaml_file.Read<std::string>("simulation.mujoco.depth_endpoint");
        if (endpoint || yaml_file.Read<bool>(primary + ".publish_sim").value_or(false))
            add_depth(primary, endpoint.value_or(yaml_file.Read<std::string>(primary + ".endpoint")
                .value_or("tcp://127.0.0.1:5560")), "simulation.mujoco.depth.", "simulation.mujoco.preview_endpoint");
        const std::string extras = "simulation.mujoco.additional_depth_streams";
        std::set<std::string> streams{primary};
        for (std::size_t i = 0; yaml_file.Contains(extras + "[" + std::to_string(i) + "]"); ++i) {
            const auto key = extras + "[" + std::to_string(i) + "].";
            const auto stream = yaml_file.Read<std::string>(key + "stream").value_or("");
            if (stream.empty() || !streams.insert(stream).second)
                throw std::runtime_error("empty or duplicate simulation depth stream at " + key + "stream: " + stream);
            add_depth(stream, yaml_file.Read<std::string>(stream + ".sim_endpoint").value_or(""),
                key, key + "preview_endpoint");
        }
        for (const auto &[address, config] : bindings)
            depths_.push_back(std::make_unique<perception::MujocoDepthPublisher>(address, config));
        for (auto &camera : perception::LoadSimCameras(yaml_file))
            colors_.push_back(std::make_unique<perception::MujocoCameraPublisher>(std::move(camera)));
        prepared_ = !HasCameras();
    }
    bool HasCameras() const { return !depths_.empty() || !colors_.empty(); }
    // Copying a large scene holds the physics thread for a good part of the driver state
    // timeout, so every camera gets its model here and none at its first subscription.
    void Prepare(const void *model) {
        if (prepared_) return;
        for (const auto &depth : depths_) depth->Prepare(model);
        for (const auto &color : colors_) color->Prepare(model);
        prepared_ = true;
    }
    bool Prepared() const { return prepared_; }
    uint32_t Goals() const { return task_.Goals(); }
    void Observe(const mujoco_sim::SimState &state, const mujoco_sim::ObserveFrame &frame) {
        Prepare(frame.model);
        for (const auto &depth : depths_) depth->Observe(state.time, frame.data, frame.geom_alpha);
        for (const auto &color : colors_) color->Observe(state.time, frame.model, frame.data, frame.geom_alpha);
        task_.Observe(state.time, frame.model, frame.data);
    }
private:
    std::vector<std::unique_ptr<perception::MujocoDepthPublisher>> depths_;
    bool prepared_ = false;
    std::vector<std::unique_ptr<perception::MujocoCameraPublisher>> colors_;
    perception::MujocoSceneTask task_;  // Idle unless the scene model declares a task.
};

class SceneInputs {
public:
    explicit SceneInputs(std::string yaml)
        : yaml_(std::move(yaml)), active_(std::make_unique<SceneSensors>(yaml_)),
            preparing_(!active_->Prepared()), worker_([this] { Work(); }) {}
    ~SceneInputs() {
        { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
        wake_.notify_one();
        worker_.join();
    }
    void Switch(const std::string &path) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++generation_;
        next_ = path;
        wake_.notify_one();
    }
    bool Preparing() const { return preparing_; }
    uint32_t Goals() const { return goals_; }
    void Observe(const mujoco_sim::SimState &state, const mujoco_sim::ObserveFrame &frame) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        goals_ = 0;
        if (!lock || active_generation_ != generation_ || !active_) return;
        active_->Observe(state, frame);
        goals_ = active_->Goals();
        preparing_ = false;
    }
private:
    void Work() {
        for (;;) {
            std::string path;
            std::uint64_t version;
            std::unique_ptr<SceneSensors> old;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [&] { return stop_ || !next_.empty(); });
                if (stop_) return;
                path.swap(next_);
                version = generation_;
                old = std::move(active_);
            }
            old.reset();  // Join old publishers before binding their addresses again.
            try {
                auto inputs = std::make_unique<SceneSensors>(yaml_);
                if (inputs->HasCameras()) {
                    char error[512]{};
                    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> source(
                        mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
                    if (!source) throw std::runtime_error(error);
                    inputs->Prepare(source.get());
                }
                runtime_logging::RecordArtifact("simulation_model", "scene", path);
                std::lock_guard<std::mutex> lock(mutex_);
                if (version == generation_) {
                    active_ = std::move(inputs);
                    active_generation_ = version;
                }
            } catch (const std::exception &e) {
                runtime_logging::Log(runtime_logging::Level::kError,
                    std::string("cannot start scene sensors: ") + e.what(), false);
            }
        }
    }
    std::string yaml_;
    std::unique_ptr<SceneSensors> active_;
    uint32_t goals_ = 0;  // Physics thread only.
    bool preparing_, stop_ = false;
    std::uint64_t generation_ = 0, active_generation_ = 0;
    std::string next_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::thread worker_;
};

#endif

// Older simulator builds can still run ordinary scenes. Never start a seated
// scene unless its initial torso support can be released from the step callback.
template <typename Sim, typename = void>
constexpr bool kCanReleaseEquality = false;

template <typename Sim>
constexpr bool kCanReleaseEquality<Sim, std::void_t<decltype(&Sim::ReleaseEquality)>> = true;

template <typename Sim>
auto RequireSeatRelease() -> void (*)(Sim &) {
    if constexpr (kCanReleaseEquality<Sim>) {
        return [](Sim &sim) { sim.ReleaseEquality("startup_support"); };
    } else {
        throw std::runtime_error(
            "seated simulation requires Simulator::ReleaseEquality; update mujoco_sim and rebuild humanoid_common");
    }
}

class MujocoBackend final : public DriverBackend {
public:
    MujocoBackend(const std::string &yaml_path, const std::string &scene_override) {
        const auto yaml_file = robot_base::YamlFile::Load(yaml_path);
        const auto robot_name = yaml_file.Read<std::string>("robot_base.name").value();
        const int num_dof = yaml_file.Read<int>("robot_base.num_dof").value();
        const std::string robot_dir =
            yaml_file.ToAbsPath(yaml_file.Read<std::string>("robot_base.robot_dir").value());
        const std::string scene = scene_override.empty() ?
            yaml_file.Read<std::string>("simulation.mujoco.scene_xml").value_or("scene.xml") : scene_override;
        const std::string scene_path = robot_dir + "/resources/xml/" + scene;
        runtime_logging::RecordArtifact("simulation_model", "scene", scene_path);
        const bool seated = yaml_file.Read<bool>("simulation.mujoco.start_seated").value_or(false);
        if (seated) release_support_ = RequireSeatRelease<mujoco_sim::Simulator>();
        if (seated && !scene_override.empty() &&
            scene != yaml_file.Read<std::string>("simulation.mujoco.scene_xml").value())
            throw std::runtime_error("seat startup requires its configured scene");
        const auto default_joint_pos = yaml_file.Read<std::vector<double>>(
            seated ? "simulation.mujoco.initial_joints" : "robot_base.default_joint_pos").value();
        if (default_joint_pos.size() != static_cast<std::size_t>(num_dof))
            throw std::runtime_error("invalid MuJoCo initial joint count");
        const auto kp =
            yaml_file.Read<std::vector<double>>("robot_base.kp").value_or(std::vector<double>{});
        const auto kd =
            yaml_file.Read<std::vector<double>>("robot_base.kd").value_or(std::vector<double>{});
        // The scene's actuators carry the names listed in robot_base.auxiliary_joints.
        const auto auxiliary_joints = robot_base::AuxiliaryJoints::FromYaml(yaml_file);
        mujoco_sim::AuxiliaryActuators auxiliary;
        auxiliary.names = auxiliary_joints.names;
        auxiliary_count_ = auxiliary.names.size();
        auxiliary.default_pos = auxiliary_joints.default_pos;
        auxiliary.kp = auxiliary_joints.kp;
        auxiliary.kd = auxiliary_joints.kd;
        simulator_ = std::make_unique<mujoco_sim::Simulator>(yaml_path, robot_name, num_dof,
            scene_path, default_joint_pos, kp, kd, !seated, auxiliary);
        // The local simulation launcher owns the other runtimes and starts a fresh session.
        if (const char *request = std::getenv("HUMANOID_SIM_RESTART_FILE"); request && *request) {
            simulator_->SetRestartCallback([path = std::string(request)](const std::string &scene) {
                std::ofstream out(path);
                out << scene << '\n';
                out.close();
                if (!out) runtime_logging::Log(runtime_logging::Level::kError, "cannot request simulation restart", false);
            });
        }
#ifdef HAS_SIM_DEPTH
        inputs_ = std::make_unique<SceneInputs>(yaml_path);
        simulator_->SetSceneChangedCallback([this](const auto &path) { inputs_->Switch(path); });
#else
        if (yaml_file.Contains("simulation.mujoco.cameras") || yaml_file.Contains("simulation.mujoco.depth_endpoint") ||
            yaml_file.Contains("simulation.mujoco.additional_depth_streams") ||
            yaml_file.Read<bool>("perception.depth.publish_sim").value_or(false)) {
            runtime_logging::Log(runtime_logging::Level::kWarning, "Simulation camera output unavailable in this build", false);
        }
#endif
#ifdef HAS_SIM_TERRAIN
        if (yaml_file.Contains("simulation.mujoco.height_maps") || yaml_file.Contains("simulation.mujoco.body_velocities")) {
            terrain_ = std::make_unique<perception::height_map::SimTerrain>(yaml_file);
            simulator_->SetScenePrepareCallback([this](const void *model) { return terrain_->Prepare(model); });
            simulator_->SetOverlayCallback([this](void *view) { terrain_->Draw(view); });
        }
#endif
#if defined(HAS_SIM_DEPTH) || defined(HAS_SIM_TERRAIN)
        // The simulator has one observer. Terrain follows the live model while cameras rebind asynchronously.
        simulator_->SetObserveCallback([this](const auto &state, auto frame) {
            // The view layout stays constant across tool exchanges. Sensor publishers
            // cache body/geometry IDs and own private copies of this model.
            if (frame.visual_model) {
                frame.model = frame.visual_model;
                frame.data = frame.visual_data;
            }
#ifdef HAS_SIM_TERRAIN
            if (terrain_) terrain_->Observe(state.time, frame.model, frame.data);
#endif
#ifdef HAS_SIM_DEPTH
            inputs_->Observe(state, frame);
#endif
        });
#endif
    }

    int Run(const PublishStateCallback &publish_state,
            const ReceiveCommandCallback &receive_command,
            const ContinueCallback &should_continue) override {
        auto last_mode = robot_base::ControlMode::POWER_OFF;
        std::optional<double> release_at;
        simulator_->Run(
            [&](const mujoco_sim::SimState &sim_state) -> std::optional<mujoco_sim::SimControl> {
#ifdef HAS_SIM_DEPTH
                // Both callbacks run on the physics thread. The first observation supplies
                // the live model; finish camera allocation before starting the state stream.
                if (inputs_->Preparing()) return std::nullopt;
#endif
                robot_base::RobotData state;
                state.num_dof = sim_state.num_dof;
                state.joint_pos = sim_state.joint_pos;
                state.joint_vel = sim_state.joint_vel;
                // Empty when the scene model has no auxiliary actuators.
                state.aux_joint_pos = sim_state.aux_joint_pos;
                state.aux_joint_vel = sim_state.aux_joint_vel;
                state.has_joint_feedback = true;
                state.base_pos = sim_state.base_pos;
                // SimState leaves its quaternion zero when the model has no floating base.
                state.has_base_imu = std::any_of(sim_state.base_quat.begin(),
                    sim_state.base_quat.end(), [](double v) { return v != 0.0; });
                if (state.has_base_imu) state.base_quat = sim_state.base_quat;
                state.base_vel = sim_state.base_vel;
                state.gyro = sim_state.gyro;
                state.rpy = sim_state.rpy;
                state.time = sim_state.time;
#ifdef HAS_SIM_DEPTH
                state.sim_goals = inputs_->Goals();
#endif
                state.environment = robot_base::RuntimeEnvironment::SIMULATION;
                if (!publish_state(state, {})) {
                    throw std::runtime_error("failed to publish MuJoCo state");
                }
                const auto command = receive_command();
                if (!command) return std::nullopt;

                if (command->actuation_mode != robot_base::ActuationMode::HYBRID &&
                    command->actuation_mode != robot_base::ActuationMode::POSITION) {
                    throw std::runtime_error(
                        "mujoco backend supports only HYBRID and POSITION actuation modes");
                }
                if (command->actuation_mode == robot_base::ActuationMode::HYBRID) {
                    for (double torque : command->target_torque) {
                        if (torque != 0.0) {
                            throw std::runtime_error(
                                "mujoco backend does not support feed-forward torque");
                        }
                    }
                }

                // Only the initial scene weld can hold the torso. Never reattach on return or power-off.
                if (release_support_ && last_mode == robot_base::ControlMode::DAMP &&
                    command->mode == robot_base::ControlMode::HOME)
                    release_at = sim_state.time + 4.0;  // Release before the 4.7 s seated recovery finishes.
                if (release_at && (sim_state.time >= *release_at || command->mode != robot_base::ControlMode::HOME)) {
                    release_support_(*simulator_);
                    release_at.reset();
                }
                if (command->mode != last_mode) {
                    if (command->mode == robot_base::ControlMode::RL)
                        simulator_->SetAssistEnabled(false);
                    else if (command->mode == robot_base::ControlMode::POWER_OFF ||
                        command->mode == robot_base::ControlMode::DAMP)
                        simulator_->SetAssistEnabled(!release_support_);
                    last_mode = command->mode;
                }

                mujoco_sim::SimControl control;
                control.enable = command->enable;
                control.target_pos = command->target_pos;
                control.target_vel = command->target_vel;
                control.kp = command->kp;
                control.kd = command->kd;
                // A target can request attachment before there are any measured fingers.
                if (!command->aux_target_pos.empty()) {
                    if (command->aux_target_pos.size() != auxiliary_count_) {
                        throw std::runtime_error(
                            "auxiliary target count does not match robot_base.auxiliary_joints");
                    }
                    control.aux_target_pos = command->aux_target_pos;
                }
                return control;
            },
            should_continue);
        return 0;
    }

private:
#ifdef HAS_SIM_TERRAIN
    std::unique_ptr<perception::height_map::SimTerrain> terrain_;
#endif
#ifdef HAS_SIM_DEPTH
    std::unique_ptr<SceneInputs> inputs_;
#endif
    // Destroy the simulator and its render callbacks before their publishers.
    void (*release_support_)(mujoco_sim::Simulator &) = nullptr;
    std::size_t auxiliary_count_ = 0;
    std::unique_ptr<mujoco_sim::Simulator> simulator_;
};

}  // namespace

std::unique_ptr<DriverBackend> CreateMujocoBackend(const std::string &yaml_path, const std::string &scene) {
    return std::make_unique<MujocoBackend>(yaml_path, scene);
}

}  // namespace driver_runtime
