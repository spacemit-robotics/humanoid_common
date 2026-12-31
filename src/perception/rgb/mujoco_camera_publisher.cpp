/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_camera_publisher.cpp
 * @brief MuJoCo 具名相机的离屏渲染与相机流发布
 */

#include "mujoco_camera_publisher.h"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

#include "camera_stream.h"
#include "runtime_logger.h"
#include "frame_stream.h"
#include <zmq.h>

namespace perception {
namespace {

constexpr EGLenum kSurfacelessPlatform = 0x31DD;  // EGL_PLATFORM_SURFACELESS_MESA
constexpr std::chrono::milliseconds kIdlePoll{20};

// Fills depth and calibration of a frame from the window depth of its rendering, bottom row first.
void AddDepth(const mjModel *model, const mjData *data, int camera, const std::vector<float> &window,
        RgbdFrame &frame) {
    const double near = model->vis.map.znear * model->stat.extent;
    const double far = model->vis.map.zfar * model->stat.extent;
    frame.depth_m.resize(window.size());
    for (int row = 0; row < frame.height; ++row) {
        const float *source = window.data() + static_cast<std::size_t>(frame.height - 1 - row) * frame.width;
        float *target = frame.depth_m.data() + static_cast<std::size_t>(row) * frame.width;
        for (int column = 0; column < frame.width; ++column) {
            // The cleared background is exactly 1.
            const double depth = source[column];
            target[column] = depth >= 0.0 && depth < 1.0
                ? static_cast<float>(near * far / (far - depth * (far - near))) : 0.0f;
        }
    }
    frame.fx = frame.fy = 0.5 * frame.height / std::tan(model->cam_fovy[camera] * mjPI / 360.0);
    frame.cx = 0.5 * (frame.width - 1);
    frame.cy = 0.5 * (frame.height - 1);
    std::copy_n(data->cam_xpos + 3 * camera, 3, frame.position.begin());
    std::copy_n(data->cam_xmat + 9 * camera, 9, frame.rotation.begin());
}

// Offscreen desktop-GL context owned by the rendering thread.
class OffscreenContext {
public:
    OffscreenContext() = default;
    OffscreenContext(const OffscreenContext &) = delete;
    OffscreenContext &operator=(const OffscreenContext &) = delete;

    void Create(int width, int height) {
        const auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
            eglGetProcAddress("eglGetPlatformDisplayEXT"));
        display_ = get_platform_display
            ? get_platform_display(kSurfacelessPlatform, EGL_DEFAULT_DISPLAY, nullptr)
            : eglGetDisplay(EGL_DEFAULT_DISPLAY);
        if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr) ||
            !eglBindAPI(EGL_OPENGL_API)) {
            throw std::runtime_error("EGL OpenGL initialization failed");
        }
        const EGLint attributes[] = {
            EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
            EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
            EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
            EGL_DEPTH_SIZE, 24,
            EGL_NONE};
        EGLConfig config;
        EGLint count = 0;
        if (!eglChooseConfig(display_, attributes, &config, 1, &count) || count == 0) {
            throw std::runtime_error("no EGL config for offscreen OpenGL rendering");
        }
        const EGLint surface_attributes[] = {EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config, surface_attributes);
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
        if (surface_ == EGL_NO_SURFACE || context_ == EGL_NO_CONTEXT ||
            !eglMakeCurrent(display_, surface_, surface_, context_)) {
            throw std::runtime_error("cannot create an offscreen OpenGL context");
        }
    }

    ~OffscreenContext() {
        if (display_ == EGL_NO_DISPLAY) return;
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
        if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
        // The display is shared by every EGL user in the process, so it is not terminated here.
    }

private:
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLSurface surface_ = EGL_NO_SURFACE;
    EGLContext context_ = EGL_NO_CONTEXT;
};

void Validate(const SimCameraConfig &config, const std::string &path) {
    if (config.name.empty() || config.camera.empty() || config.endpoint.empty()) {
        throw std::runtime_error("[sim_camera] " + path + " 需要 name、camera 和 endpoint");
    }
    if (config.width < 16 || config.height < 16 ||
        static_cast<std::size_t>(config.width) * config.height > kCameraMaxPixels) {
        throw std::runtime_error("[sim_camera] " + path + " 的 width / height 超出范围");
    }
    if (!std::isfinite(config.fps) || config.fps <= 0.0 || config.fps > 120.0) {
        throw std::runtime_error("[sim_camera] " + path + ".fps 须在 (0, 120] 内");
    }
    for (const int group : config.geom_groups) {
        if (group < 0 || group >= mjNGROUP) {
            throw std::runtime_error("[sim_camera] " + path + ".geom_groups 的取值须在 0 到 " +
                std::to_string(mjNGROUP - 1) + " 之间");
        }
    }
}

}  // namespace

std::vector<SimCameraConfig> LoadSimCameras(const robot_base::YamlFile &yaml_file) {
    std::vector<SimCameraConfig> cameras;
    const std::string list = "simulation.mujoco.cameras";
    for (std::size_t i = 0; yaml_file.Contains(list + "[" + std::to_string(i) + "]"); ++i) {
        const std::string path = list + "[" + std::to_string(i) + "]";
        SimCameraConfig config;
        config.name = yaml_file.Read<std::string>(path + ".name").value_or("");
        config.camera = yaml_file.Read<std::string>(path + ".camera").value_or("");
        config.endpoint = yaml_file.Read<std::string>(path + ".endpoint").value_or("");
        config.width = yaml_file.Read<int>(path + ".width").value_or(config.width);
        config.height = yaml_file.Read<int>(path + ".height").value_or(config.height);
        config.fps = yaml_file.Read<double>(path + ".fps").value_or(config.fps);
        config.geom_groups = yaml_file.Read<std::vector<int>>(path + ".geom_groups")
            .value_or(std::vector<int>{});
        config.shadows = yaml_file.Read<bool>(path + ".shadows").value_or(config.shadows);
        config.depth = yaml_file.Read<bool>(path + ".depth").value_or(config.depth);
        Validate(config, path);
        for (const auto &other : cameras) {
            if (other.name == config.name || other.endpoint == config.endpoint) {
                throw std::runtime_error("[sim_camera] " + path + " 的 name 或 endpoint 与前面的相机重复");
            }
        }
        cameras.push_back(std::move(config));
    }
    if (cameras.empty() && yaml_file.Contains(list)) {
        throw std::runtime_error("[sim_camera] " + list + " 必须是相机配置的列表");
    }
    return cameras;
}

class MujocoCameraPublisher::Impl {
public:
    explicit Impl(SimCameraConfig config)
        : config_(std::move(config)), worker_([this] { Loop(); }) {}

    ~Impl() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_one();
        worker_.join();
        if (data_) mj_deleteData(data_);
        if (model_) mj_deleteModel(model_);
    }

    void Prepare(const mjModel *model) {
        if (model_) return;
        model_ = mj_copyModel(nullptr, model);
        data_ = model_ ? mj_makeData(model_) : nullptr;
        if (!data_) throw std::runtime_error("cannot allocate the RGB rendering model");
        qpos_.resize(static_cast<std::size_t>(model_->nq));
        mocap_pos_.resize(static_cast<std::size_t>(model_->nmocap) * 3);
        mocap_quat_.resize(static_cast<std::size_t>(model_->nmocap) * 4);
    }

    void Observe(double time, const mjModel *model, const mjData *data,
            const std::vector<std::pair<int, float>> *visibility) {
        if (failed_.load(std::memory_order_acquire)) return;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) return;
        if (time < observed_time_) {
            // The simulation was reset: frames of the new time axis carry a new session.
            ++epoch_;
            next_due_ = time;
            latest_.reset();
        }
        observed_time_ = time;
        if (!subscribed_ || pending_ || time + 1.0e-9 < next_due_) return;
        if (!model_) {
            try {
                Prepare(model);
            } catch (const std::exception &e) {
                failed_.store(true, std::memory_order_release);
                runtime_logging::Log(runtime_logging::Level::kError, e.what(), false);
                return;
            }
        }
        // The private rendering model is idle while pending_ is false.
        if (visibility) {
            for (const auto &[id, alpha] : *visibility) model_->geom_rgba[4 * id + 3] = alpha;
        }
        std::copy(data->qpos, data->qpos + model_->nq, qpos_.begin());
        std::copy(data->mocap_pos, data->mocap_pos + mocap_pos_.size(), mocap_pos_.begin());
        std::copy(data->mocap_quat, data->mocap_quat + mocap_quat_.size(), mocap_quat_.begin());
        pending_time_ = time;
        pending_epoch_ = epoch_;
        pending_ = true;
        // Consecutive captures are at least one frame period apart in simulated time.
        next_due_ = time + 1.0 / config_.fps;
        lock.unlock();
        wake_.notify_one();
    }

    bool Latest(uint64_t after_sequence, RgbdFrame *frame) const {
        if (failed_.load(std::memory_order_acquire)) {
            throw std::runtime_error("[sim_camera] " + config_.name + " stopped after an error");
        }
        std::shared_ptr<const RgbdFrame> latest;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest = latest_;
        }
        if (!latest || latest->sequence <= after_sequence) return false;
        *frame = *latest;
        return true;
    }

private:
    void Loop() {
        mjvScene scene;
        mjv_defaultScene(&scene);
        mjrContext render;
        mjr_defaultContext(&render);
        OffscreenContext gl;
        try {
            robot_base::ThreadLoop::Background("sim_camera").Apply();
            std::unique_ptr<void, decltype(&zmq_ctx_term)> context(zmq_ctx_new(), zmq_ctx_term);
            if (!context) throw std::runtime_error("cannot create camera ZMQ context");
            FramePublisher publisher(context.get(), config_.endpoint);
            const std::string identity = std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count());
            const int width = config_.width;
            const int height = config_.height;
            const std::size_t row_bytes = static_cast<std::size_t>(width) * 3;
            std::vector<unsigned char> bottom_up(row_bytes * height);
            std::vector<float> window_depth(config_.depth ? static_cast<std::size_t>(width) * height : 0);
            std::vector<unsigned char> packet;
            RgbdFrame frame;
            frame.name = config_.name;
            frame.clock = "sim";
            frame.width = width;
            frame.height = height;
            frame.rgb.resize(bottom_up.size());
            mjvOption option;
            mjv_defaultOption(&option);
            if (!config_.geom_groups.empty()) {
                std::fill(option.geomgroup, option.geomgroup + mjNGROUP, 0);
                for (const int group : config_.geom_groups) option.geomgroup[group] = 1;
            }
            mjvCamera view;
            mjv_defaultCamera(&view);
            bool ready = false;
            uint64_t sequence = 0;
            while (true) {
                double time = 0.0;
                uint64_t epoch = 0;
                bool remote = false;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (stop_) break;
                    remote = publisher.HasSubscribers();
                    subscribed_ = remote || config_.depth;
                    if (!subscribed_) pending_ = false;
                    if (!pending_) {
                        wake_.wait_for(lock, kIdlePoll, [this] { return stop_ || pending_; });
                        continue;
                    }
                    std::copy(qpos_.begin(), qpos_.end(), data_->qpos);
                    std::copy(mocap_pos_.begin(), mocap_pos_.end(), data_->mocap_pos);
                    std::copy(mocap_quat_.begin(), mocap_quat_.end(), data_->mocap_quat);
                    time = pending_time_;
                    epoch = pending_epoch_;
                }
                // pending_ stays set while rendering, so the physics thread captures the next
                // pose only after this frame has left.
                const bool warming_up = !ready;
                if (!ready) {
                    const int camera = mj_name2id(model_, mjOBJ_CAMERA, config_.camera.c_str());
                    if (camera < 0) {
                        throw std::runtime_error("the scene has no camera named " + config_.camera);
                    }
                    // The calibration of a frame is derived from fovy, which these cameras do not follow.
                    if (config_.depth && (model_->cam_orthographic[camera] ||
                            model_->cam_sensorsize[2 * camera] != 0.0f)) {
                        throw std::runtime_error("depth needs a perspective camera defined by fovy");
                    }
                    gl.Create(width, height);
                    mjv_makeScene(model_, &scene, std::max(2000, model_->ngeom + 1000));
                    mjr_makeContext(model_, &render, mjFONTSCALE_100);
                    mjr_setBuffer(mjFB_OFFSCREEN, &render);
                    if (render.currentBuffer != mjFB_OFFSCREEN) {
                        throw std::runtime_error("the offscreen framebuffer is unavailable");
                    }
                    if (render.offWidth < width || render.offHeight < height) {
                        mjr_resizeOffscreen(width, height, &render);
                    }
                    render.readDepthMap = mjDEPTH_ZERONEAR;
                    view.type = mjCAMERA_FIXED;
                    view.fixedcamid = camera;
                    ready = true;
                    runtime_logging::Log(runtime_logging::Level::kInfo,
                        "[sim_camera] " + config_.name + ": camera " + config_.camera + " " +
                        std::to_string(width) + "x" + std::to_string(height) + " at " +
                        config_.endpoint, false);
                }
                // Poses only: positions of bodies, cameras, lights and tendons for drawing.
                mj_kinematics(model_, data_);
                mj_comPos(model_, data_);
                mj_camlight(model_, data_);
                mj_flex(model_, data_);
                mj_tendon(model_, data_);
                mjv_updateScene(model_, data_, &option, nullptr, &view, mjCAT_ALL, &scene);
                scene.flags[mjRND_SHADOW] = config_.shadows ? 1 : 0;
                if (config_.depth) scene.flags[mjRND_REFLECTION] = 0;
                const mjrRect viewport{0, 0, width, height};
                mjr_render(viewport, &scene, &render);
                mjr_readPixels(bottom_up.data(), config_.depth ? window_depth.data() : nullptr, viewport, &render);
                std::shared_ptr<const RgbdFrame> latest;
                if (!warming_up) {
                    // OpenGL rows run bottom-up; the stream delivers the top row first.
                    for (int row = 0; row < height; ++row) {
                        std::copy_n(bottom_up.data() + row_bytes * (height - 1 - row), row_bytes,
                            frame.rgb.data() + row_bytes * row);
                    }
                    frame.time = time;
                    frame.sequence = ++sequence;
                    frame.session = identity + "-" + std::to_string(epoch);
                    if (remote) {
                        EncodeCameraFrame(frame, packet);
                        publisher.Send(packet);
                    }
                    if (config_.depth) {
                        AddDepth(model_, data_, view.fixedcamid, window_depth, frame);
                        latest = std::make_shared<const RgbdFrame>(frame);
                    }
                }
                std::lock_guard<std::mutex> lock(mutex_);
                pending_ = false;
                if (latest && epoch == epoch_) latest_ = std::move(latest);
                // The first draw uploads meshes and textures and can take long; its pose is
                // stale by then, so the stream starts with the next one.
                if (warming_up) next_due_ = observed_time_;
            }
        } catch (const std::exception &error) {
            failed_.store(true, std::memory_order_release);
            runtime_logging::Log(runtime_logging::Level::kError,
                "[sim_camera] " + config_.name + ": " + error.what(), false);
        }
        // Released while the GL context is still current.
        mjr_freeContext(&render);
        mjv_freeScene(&scene);
    }

    const SimCameraConfig config_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::atomic<bool> failed_{false};
    bool stop_ = false;
    bool subscribed_ = false;
    bool pending_ = false;      // A pose is waiting for, or being drawn by, the worker.
    double observed_time_ = -1.0;
    double next_due_ = 0.0;
    double pending_time_ = 0.0;
    uint64_t epoch_ = 0;
    uint64_t pending_epoch_ = 0;
    std::shared_ptr<const RgbdFrame> latest_;  // Only for config_.depth, of the current epoch_.
    mjModel *model_ = nullptr;
    mjData *data_ = nullptr;    // Written by the worker only, under mutex_ or while pending_.
    std::vector<mjtNum> qpos_;
    std::vector<mjtNum> mocap_pos_;
    std::vector<mjtNum> mocap_quat_;
    std::thread worker_;
};

MujocoCameraPublisher::MujocoCameraPublisher(SimCameraConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

MujocoCameraPublisher::~MujocoCameraPublisher() = default;

void MujocoCameraPublisher::Prepare(const void *model) {
    impl_->Prepare(static_cast<const mjModel *>(model));
}

void MujocoCameraPublisher::Observe(double time, const void *model, const void *data,
        const std::vector<std::pair<int, float>> *visibility) {
    impl_->Observe(time, static_cast<const mjModel *>(model), static_cast<const mjData *>(data), visibility);
}

bool MujocoCameraPublisher::Latest(uint64_t after_sequence, RgbdFrame *frame) const {
    return impl_->Latest(after_sequence, frame);
}

}  // namespace perception
