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
#include <map>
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
#ifdef HAS_VISUAL_GRASP
#include <time.h>

#include <chrono>
#include <sstream>

#include "mujoco_visual_grasp.h"
#endif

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
        for (const auto &camera : perception::LoadSimCameras(yaml_file))
            colors_[camera.name] = std::make_unique<perception::MujocoCameraPublisher>(camera);
        prepared_ = !HasCameras();
    }
    bool HasCameras() const { return !depths_.empty() || !colors_.empty(); }
    // Copying a large scene holds the physics thread for a good part of the driver state
    // timeout, so every camera gets its model here and none at its first subscription.
    void Prepare(const void *model) {
        if (prepared_) return;
        for (const auto &depth : depths_) depth->Prepare(model);
        for (const auto &[name, color] : colors_) color->Prepare(model);
        prepared_ = true;
    }
    bool Prepared() const { return prepared_; }
    uint32_t Goals() const { return task_.Goals(); }
    void Observe(const mujoco_sim::SimState &state, const mujoco_sim::ObserveFrame &frame) {
        Prepare(frame.model);
        for (const auto &depth : depths_) depth->Observe(state.time, frame.data, frame.geom_alpha);
        for (const auto &[name, color] : colors_) color->Observe(state.time, frame.model, frame.data, frame.geom_alpha);
        task_.Observe(state.time, frame.model, frame.data);
    }
    // The newest frame of a camera with depth, see MujocoCameraPublisher::Latest.
    bool Latest(const std::string &camera, std::uint64_t after, perception::RgbdFrame *frame) const {
        const auto found = colors_.find(camera);
        return found != colors_.end() && found->second->Latest(after, frame);
    }
private:
    std::vector<std::unique_ptr<perception::MujocoDepthPublisher>> depths_;
    bool prepared_ = false;
    std::map<std::string, std::unique_ptr<perception::MujocoCameraPublisher>> colors_;  // By stream name.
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
    // Physics thread only. There are no frames while the cameras move to another scene.
    bool Latest(const std::string &camera, std::uint64_t after, perception::RgbdFrame *frame) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        return lock && active_generation_ == generation_ && active_ && active_->Latest(camera, after, frame);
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


#ifdef HAS_VISUAL_GRASP
// Runs the pick-and-place task on the physics thread when the controller asks for it. The task
// replaces the arm, neck and gripper targets of the active RL policy, whichever one that is, and
// reads one of the scene cameras.
class GraspTask {
public:
    GraspTask(const robot_base::YamlFile &yaml, SceneInputs &inputs)
        : config_(LoadConfig(yaml)), inputs_(inputs), camera_(LoadName(yaml, "camera", "ego_view")),
            requests_(LoadName(yaml, "action", "pick_place")) {
        visual_grasp::ValidateConfig(config_);
        // The task and its planners keep the model that is loaded at the start.
        if (yaml.Contains("simulation.mujoco.scene_files[0]"))
            throw std::runtime_error("visual_grasp cannot switch scenes, remove simulation.mujoco.scene_files");
        const auto cameras = perception::LoadSimCameras(yaml);
        if (std::none_of(cameras.begin(), cameras.end(),
                [this](const auto &camera) { return camera.name == camera_ && camera.depth; }))
            throw std::runtime_error("visual_grasp needs a camera named " + camera_ +
                " with depth: true in simulation.mujoco.cameras");
    }
    // The first draw uploads the scene, so the state stream starts after it.
    bool Ready() const { return ready_; }
    void Observe(const mujoco_sim::ObserveFrame &frame) {
        if (!task_) {
            task_ = std::make_unique<visual_grasp::MujocoVisualGrasp>(config_, static_cast<const mjModel *>(frame.model),
                [this](std::uint64_t after, perception::RgbdFrame *out) { return inputs_.Latest(camera_, after, out); });
        }
        data_ = static_cast<const mjData *>(frame.data);
        if (!ready_) {
            perception::RgbdFrame first;
            ready_ = inputs_.Latest(camera_, 0, &first);
        }
    }
    // Reports the targets of the previous step, which the simulator has applied.
    void UpdateState(robot_base::RobotData *state) const {
        state->external_joint_mask = mask_;
        if (mask_) state->applied_target_pos = applied_;
        state->task = requests_.GetAnswer();
        state->task_detail = requests_.GetDetail();
    }
    // The controller latches a fault when states stop for longer than its timeout. The thread
    // CPU time tells a slow computation from a thread that was waiting for a core.
    void StatePublished(double time) {
        const auto now = std::chrono::steady_clock::now();
        timespec used{};
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &used);
        const double cpu_ms = used.tv_sec * 1e3 + used.tv_nsec * 1e-6;
        const double gap_ms = std::chrono::duration<double, std::milli>(now - published_at_).count();
        if (published_ && gap_ms > 30.0) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "state publication gap: sim_time_s=" + std::to_string(time) + " wall_ms=" + std::to_string(gap_ms) +
                " thread_cpu_ms=" + std::to_string(cpu_ms - published_cpu_ms_) +
                " grasp_update_ms=" + std::to_string(update_ms_));
        }
        published_ = true;
        published_at_ = now;
        published_cpu_ms_ = cpu_ms;
        update_ms_ = 0.0;
    }
    robot_base::ControlCmd Apply(double time, const robot_base::ControlCmd &command) {
        const bool rl = command.mode == robot_base::ControlMode::RL;
        if (command.mode != mode_) {
            task_->Reset();
            requests_.Reset();
            mode_ = command.mode;
        }
        auto effective = command;
        if (rl) {
            requests_.Handle(time, command.task, task_.get());
            const auto begin = std::chrono::steady_clock::now();
            task_->Update(time, command, data_, &effective);
            update_ms_ += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin).count();
            if (!task_->GetAuxiliaryTargetPos().empty()) effective.aux_target_pos = task_->GetAuxiliaryTargetPos();
            Record(time);
            requests_.Report(*task_);
        }
        mask_ = task_->TakeoverMask();
        // The pose that the arms hold. The offset below only balances their weight and the payload.
        applied_ = effective.target_pos;
        // The simulator only takes PD targets. An offset of torque / kp adds the same torque.
        for (std::size_t i = 0; i < effective.target_torque.size(); ++i) {
            if (effective.target_torque[i] == 0.0) continue;
            if (!(effective.kp.at(i) > 0.0)) throw std::runtime_error("visual_grasp needs a positive kp on held joints");
            effective.target_pos.at(i) += effective.target_torque[i] / effective.kp[i];
            effective.target_torque[i] = 0.0;
        }
        return effective;
    }

private:
    static std::string LoadName(const robot_base::YamlFile &yaml, const std::string &name, const char *fallback) {
        const std::string key = "simulation.mujoco.visual_grasp." + name;
        const auto value = yaml.Read<std::string>(key);
        if (value ? value->empty() : yaml.Contains(key)) throw std::runtime_error("invalid value of " + key);
        return value.value_or(fallback);
    }
    static visual_grasp::Config LoadConfig(const robot_base::YamlFile &yaml) {
        visual_grasp::Config config;
        const std::string root = "simulation.mujoco.visual_grasp.";
        const auto read = [&](const char *key, auto *value) {
            using Value = std::decay_t<decltype(*value)>;
            const auto loaded = yaml.Read<Value>(root + key);
            if (loaded) *value = *loaded;
            else if (yaml.Contains(root + key)) throw std::runtime_error("invalid value of " + root + key);
        };
        read("min_depth_m", &config.min_depth_m);
        read("table_top_z", &config.table_top_z);
        read("placement_surface_z", &config.placement_surface_z);
        read("object_height_m", &config.object_height_m);
        read("payload_mass_kg", &config.payload_mass_kg);
        read("approach_height_m", &config.approach_height_m);
        read("grasp_height_m", &config.grasp_height_m);
        read("lift_height_m", &config.lift_height_m);
        read("lift_success_height_m", &config.lift_success_height_m);
        read("minimum_clearance_m", &config.minimum_clearance_m);
        read("grasp_clearance_m", &config.grasp_clearance_m);
        read("close_target", &config.close_target);
        read("open_target", &config.open_target);
        read("target_age_limit_s", &config.target_age_limit_s);
        read("head_target_age_limit_s", &config.head_target_age_limit_s);
        read("align_target_age_limit_s", &config.align_target_age_limit_s);
        read("image_center_tolerance_px", &config.image_center_tolerance_px);
        read("head_align_gain", &config.head_align_gain);
        read("arm_kp", &config.arm_kp);
        read("arm_kd", &config.arm_kd);
        read("joint_speed_rad_s", &config.joint_speed_rad_s);
        read("clear_table_speed_rad_s", &config.clear_table_speed_rad_s);
        read("cruise_accel_rad_s2", &config.cruise_accel_rad_s2);
        read("approach_step_m", &config.approach_step_m);
        read("lower_step_m", &config.lower_step_m);
        read("readiness_tolerance_m", &config.readiness_tolerance_m);
        read("release_tcp_speed_limit_m_s", &config.release_tcp_speed_limit_m_s);
        read("release_motion_wait_s", &config.release_motion_wait_s);
        read("control_period_s", &config.control_period_s);
        read("phase_timeout_s", &config.phase_timeout_s);
        read("planner_timeout_s", &config.planner_timeout_s);
        read("route_planner_timeout_s", &config.route_planner_timeout_s);
        return config;
    }
    void Record(double time) {
        const auto &s = task_->GetStatus();
        if (s.release_motion_waived && !waived_) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "visual_grasp released without a slow moment: tcp_speed_m_s=" +
                std::to_string(s.release_tcp_speed_m_s));
        }
        waived_ = s.release_motion_waived;
        if (s.phase != phase_) {
            phase_ = s.phase;
            runtime_logging::Log(s.phase == visual_grasp::Phase::ABORT ?
                runtime_logging::Level::kWarning : runtime_logging::Level::kInfo,
                std::string("visual_grasp phase=") + visual_grasp::PhaseName(s.phase) +
                " time_s=" + std::to_string(time) + " arm=" + s.active_arm + " object=" + s.task_object +
                " completed=" + std::to_string(s.completed) +
                " already_placed=" + std::to_string(s.already_placed) +
                (s.cancelled ? " cancelled" : "") + (s.reason.empty() ? "" : " reason=" + s.reason));
        }
        if (time - logged_at_ < 0.033) return;
        logged_at_ = time;
        const char *phase = visual_grasp::PhaseName(s.phase);
        std::ostringstream camera;
        camera << time << ',' << phase << ',' << s.frame_sequence << ',' << s.target_valid << ',' << s.target_age_s
            << ',' << s.target_error_px << ',' << s.target_depth_pixels << ',' << s.target_fit_error_px
            << ',' << s.target_partial;
        runtime_logging::RecordCsv("head_rgbd",
            "sim_time_s,phase,sequence,valid,age_s,alignment_error_px,depth_pixels,fit_error_px,"
            "partial_prior_corroboration", camera.str());
        const auto point = [](const std::array<double, 3> &p) {
            std::ostringstream out;
            out << p[0] << ',' << p[1] << ',' << p[2];
            return out.str();
        };
        std::ostringstream row;
        row << time << ',' << phase << ',' << s.reason << ',' << s.active_arm << ',' << s.task_object
            << ',' << s.task_slot << ',' << s.completed << ',' << s.frame_sequence << ',' << s.target_valid
            << ',' << s.target_age_s << ',' << s.target_locked << ',' << s.alignment_frames
            << ',' << point(s.target_world) << ',' << point(s.observed_object)
            << ',' << s.source_object_ready << ',' << point(s.source_object) << ',' << point(s.held_object_in_tcp)
            << ',' << s.head_error_u_px << ',' << s.head_error_v_px << ',' << s.head_yaw_rad << ',' << s.head_pitch_rad
            << ',' << s.gripper_close << ',' << s.contact << ',' << s.bilateral_contact << ',' << s.tcp_z
            << ',' << s.gripper_lowest_z << ',' << s.clearance_m << ',' << s.arm_speed_rad_s
            << ',' << s.endpoint_settled_s << ',' << s.endpoint_residual_s << ',' << s.payload_ff_max_nm
            << ',' << s.path_reached << ',' << s.path_waypoints << ',' << s.path_index << ',' << s.close_block_reason
            << ',' << s.place_locked << ',' << s.place_visible << ',' << point(s.place_world) << ',' << s.place_error_m
            << ',' << s.placement_yaw_rad << ',' << s.release_tcp_z << ',' << s.release_tcp_speed_m_s
            << ',' << s.release_motion_waived << ',' << s.release_block_reason << ',' << s.planning
            << ',' << s.planning_ms << ',' << s.ik_residual_m << ',' << s.route_ik_residual_m
            << ',' << s.route_angle_residual_rad << ',' << s.grasp_candidate << ',' << s.plans_submitted
            << ',' << s.endpoint_replans << ',' << s.compute_ms;
        runtime_logging::RecordCsv("visual_grasp",
            "sim_time_s,phase,reason,active_arm,task_object,"
            "task_slot,sorting_completed,frame_sequence,visible,"
            "camera_age_s,target_locked,alignment_frames,"
            "target_x,target_y,target_z,observed_object_x,observed_object_y,observed_object_z,"
            "source_object_ready,source_object_x,source_object_y,source_object_z,"
            "held_local_x,held_local_y,held_local_z,"
            "head_error_u_px,head_error_v_px,head_yaw_rad,head_pitch_rad,"
            "gripper_close,contact,bilateral_contact,tcp_z,"
            "gripper_lowest_z,clearance_m,arm_speed_rad_s,"
            "endpoint_settled_s,endpoint_residual_s,payload_ff_max_nm,"
            "path_reached,path_waypoints,path_index,close_block_reason,"
            "place_locked,place_visible,place_x,place_y,place_z,place_error_m,"
            "placement_yaw_rad,release_tcp_z,release_tcp_speed_m_s,"
            "release_motion_waived,release_block_reason,planning,"
            "planning_ms,ik_residual_m,route_ik_residual_m,"
            "route_angle_residual_rad,grasp_candidate,plans_submitted,"
            "endpoint_replans,compute_ms", row.str());
    }

    visual_grasp::Config config_;
    SceneInputs &inputs_;
    std::string camera_;
    bool ready_ = false;
    visual_grasp::GraspRequests requests_;
    std::unique_ptr<visual_grasp::MujocoVisualGrasp> task_;
    const mjData *data_ = nullptr;
    robot_base::ControlMode mode_ = robot_base::ControlMode::POWER_OFF;
    std::uint64_t mask_ = 0;
    std::vector<double> applied_;
    visual_grasp::Phase phase_ = visual_grasp::Phase::IDLE;
    bool waived_ = false;
    double logged_at_ = -1.0;
    bool published_ = false;
    std::chrono::steady_clock::time_point published_at_;
    double published_cpu_ms_ = 0.0, update_ms_ = 0.0;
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
        const bool grasp = yaml_file.Read<bool>("simulation.mujoco.visual_grasp.enabled").value_or(false);
#ifdef HAS_VISUAL_GRASP
        if (grasp) {
            const std::vector<std::string> grippers = {"left_gripper_actuator", "right_gripper_actuator"};
            if (auxiliary.names != grippers) {
                throw std::runtime_error(
                    "visual_grasp needs robot_base.auxiliary_joints left_gripper_actuator, right_gripper_actuator");
            }
            grasp_ = std::make_unique<GraspTask>(yaml_file, *inputs_);
        }
#else
        if (grasp) throw std::runtime_error("visual_grasp needs a build with HUMANOID_ENABLE_VISUAL_GRASP");
#endif
#if defined(HAS_SIM_DEPTH) || defined(HAS_SIM_TERRAIN)
        // The simulator has one observer. Terrain follows the live model while cameras rebind asynchronously.
        simulator_->SetObserveCallback([this](const auto &state, auto frame) {
#ifdef HAS_VISUAL_GRASP
            if (grasp_) grasp_->Observe(frame);
#endif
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
#ifdef HAS_VISUAL_GRASP
                if (grasp_ && !grasp_->Ready()) return std::nullopt;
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
#ifdef HAS_VISUAL_GRASP
                if (grasp_) grasp_->UpdateState(&state);
#endif
                if (!publish_state(state, {})) {
                    throw std::runtime_error("failed to publish MuJoCo state");
                }
#ifdef HAS_VISUAL_GRASP
                if (grasp_) grasp_->StatePublished(state.time);
#endif
                auto command = receive_command();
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

#ifdef HAS_VISUAL_GRASP
                if (grasp_) command = grasp_->Apply(sim_state.time, *command);
#endif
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
#ifdef HAS_VISUAL_GRASP
    // The planner threads read the simulator's model, which is destroyed first.
    ~MujocoBackend() override { grasp_.reset(); }
#endif

private:
#ifdef HAS_SIM_TERRAIN
    std::unique_ptr<perception::height_map::SimTerrain> terrain_;
#endif
#ifdef HAS_SIM_DEPTH
    std::unique_ptr<SceneInputs> inputs_;
#endif
#ifdef HAS_VISUAL_GRASP
    std::unique_ptr<GraspTask> grasp_;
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
