/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file mujoco_depth_publisher.cpp
 * @brief On-demand MuJoCo depth and preview publisher.
 */
#include "mujoco_depth_publisher.h"
#include "depth_frame.h"
#include "robot_base.h"
#include "runtime_logger.h"
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <mujoco/mujoco.h>
#include <sstream>
#include <stdexcept>
#include <zmq.h>

namespace perception {
class MujocoDepthPublisher::Impl {
    public:
    std::string endpoint;
    SimDepthConfig config;
    SimDepthRate rate;
    SimDepthDegrader degrader;
    std::mutex mutex;
    std::condition_variable condition;
    bool stop = false, pending = false, subscribed = false;
    mjModel *model = nullptr;
    mjData *snapshot = nullptr;
    double observed = -1, last_report = -1;
    uint64_t epoch = 0;
    uint64_t applied_epoch = 0;
    std::deque<Frame> delayed;
    std::thread worker;
    Impl(std::string address, const SimDepthConfig &settings)
        : endpoint(std::move(address)), config(settings), rate(config.fps), degrader(config),
            worker([this] { Loop(); }) {}
    ~Impl() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        condition.notify_one();
        worker.join();
        if (snapshot)
            mj_deleteData(snapshot);
        if (model)
            mj_deleteModel(model);
    }
    void Prepare(const mjModel *source) {
        const int camera = mj_name2id(source, mjOBJ_CAMERA, config.profile.camera.c_str());
        const int pelvis = mj_name2id(source, mjOBJ_BODY, config.robot_root.c_str());
        if (camera < 0 || pelvis < 0) {
            runtime_logging::Log(runtime_logging::Level::kWarning,
                "[depth publisher] scene lacks configured camera or robot root; depth disabled", false);
            return;
        }
        model = mj_copyModel(nullptr, source);
        if (!model)
            throw std::runtime_error("depth model allocation failed");
        snapshot = mj_makeData(model);
        if (!snapshot)
            throw std::runtime_error("depth snapshot allocation failed");
        // Only the private rendering copy gets different optics and geometry groups.
        const double xml_fovy = model->cam_fovy[camera];
        model->cam_fovy[camera] = config.profile.fovy;
        for (int i = 0; i < model->ngeom; ++i) {
            if (model->body_rootid[model->geom_bodyid[i]] != pelvis)
                continue;
            const bool visual = model->geom_contype[i] == 0 && model->geom_conaffinity[i] == 0;
            model->geom_group[i] = visual ? 2 : 3;
        }
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "[depth publisher] SDK camera XML FOV=" + std::to_string(xml_fovy) +
            " deg; offscreen FOV=" + std::to_string(config.profile.fovy), false);
        runtime_logging::Log(runtime_logging::Level::kInfo,
            "[depth publisher] FPS=" + std::to_string(config.fps) +
            "; simulated latency_s=" + std::to_string(config.latency_s) +
            "; synthetic defects=" + (config.enabled ? "enabled" : "disabled") +
            "; seed=" + std::to_string(config.seed), false);
    }
    void Observe(double time, const void *d, const std::vector<std::pair<int, float>> *visibility) {
        std::unique_lock<std::mutex> lock(mutex, std::try_to_lock);
        if (!lock) return;
        if (time < observed) {
            ++epoch;
            rate.Reset();
            delayed.clear();
            last_report = -1;
        }
        observed = time;
        if (!delayed.empty() && time + 1e-9 >= delayed.front().time + config.latency_s)
            condition.notify_one();
        if (!snapshot || !subscribed || pending || !rate.Due(time)) return;
        if (visibility) {
            for (const auto &[id, alpha] : *visibility) model->geom_rgba[4 * id + 3] = alpha;
        }
        mjv_copyData(snapshot, model, static_cast<const mjData *>(d));
        pending = true;
        condition.notify_one();
    }
    void Loop() {
        EGLDisplay display = EGL_NO_DISPLAY;
        EGLContext gl = EGL_NO_CONTEXT;
        EGLSurface surface = EGL_NO_SURFACE;
        void *ctx = nullptr;
        mjvScene scene;
        mjv_defaultScene(&scene);
        mjrContext render;
        mjr_defaultContext(&render);
        try {
            robot_base::ThreadLoop::Background("sim_depth").Apply();
            ctx = zmq_ctx_new();
            if (!ctx)
                throw std::runtime_error("depth ZMQ context failed");
            FramePublisher publisher(ctx, endpoint);
            std::unique_ptr<FramePublisher> preview;
            if (!config.preview_endpoint.empty()) {
                try {
                    preview = std::make_unique<FramePublisher>(ctx, config.preview_endpoint);
                } catch (const std::exception &e) {
                    runtime_logging::Log(runtime_logging::Level::kWarning,
                        std::string("RGB-D preview endpoint unavailable: ") + e.what(), false);
                }
            }
            std::ostringstream id;
            id << std::chrono::steady_clock::now().time_since_epoch().count();
            uint64_t sequence = 0;
            bool ready = false;
            std::vector<float> zbuffer;
            while (true) {
                std::unique_lock<std::mutex> lock(mutex);
                if (stop)
                    break;
                const bool want_depth = publisher.HasSubscribers();
                const bool want_preview = preview && preview->HasSubscribers();
                subscribed = want_depth || want_preview;
                if (!subscribed) {
                    pending = false;
                    delayed.clear();
                }
                while (!delayed.empty() && observed + 1e-9 >= delayed.front().time + config.latency_s) {
                    const auto packet = depth::Encode(delayed.front(), config.profile);
                    publisher.Send(packet);
                    delayed.pop_front();
                }
                if (!pending) {
                    condition.wait_for(lock, std::chrono::milliseconds(20), [this] {
                        return stop || pending || (!delayed.empty() &&
                            observed + 1e-9 >= delayed.front().time + config.latency_s);
                    });
                    continue;
                }
                const int camera = mj_name2id(model, mjOBJ_CAMERA, config.profile.camera.c_str());
                if (camera < 0)
                    throw std::runtime_error("scene lacks configured camera");
                const auto &pos = config.profile.position;
                for (int i = 0; i < 3; ++i)
                    if (std::abs(model->cam_pos[camera * 3 + i] - pos[i]) > 1e-8)
                        throw std::runtime_error("scene camera is not SDK pose");
                if (std::abs(model->cam_fovy[camera] - config.profile.fovy) > 1e-6)
                    throw std::runtime_error("scene camera FOV mismatch");
                mjtNum matrix[9];
                mju_quat2Mat(matrix, model->cam_quat + camera * 4);
                const auto &axes = config.profile.axes;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 2; ++j)
                        if (std::abs(matrix[i * 3 + j] - axes[j * 3 + i]) > 1e-8)
                            throw std::runtime_error("scene camera rotation mismatch");
                const int torso = mj_name2id(model, mjOBJ_BODY, config.profile.body.c_str());
                if (torso < 0 || model->cam_bodyid[camera] != torso)
                    throw std::runtime_error("camera is attached to the wrong body");
                const bool warming_up = !ready;
                if (!ready) {
                    auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
                        eglGetProcAddress("eglGetPlatformDisplayEXT"));
                    display = platform ? platform(0x31DD, EGL_DEFAULT_DISPLAY, nullptr)
                        : eglGetDisplay(EGL_DEFAULT_DISPLAY);
                    if (!eglInitialize(display, nullptr, nullptr) || !eglBindAPI(EGL_OPENGL_API))
                        throw std::runtime_error("EGL OpenGL initialization failed");
                    const EGLint attribs[] = {EGL_SURFACE_TYPE,
                        EGL_PBUFFER_BIT,
                        EGL_RENDERABLE_TYPE,
                        EGL_OPENGL_BIT,
                        EGL_RED_SIZE,
                        8,
                        EGL_GREEN_SIZE,
                        8,
                        EGL_BLUE_SIZE,
                        8,
                        EGL_DEPTH_SIZE,
                        24,
                        EGL_NONE};
                    EGLConfig egl_config;
                    EGLint n = 0;
                    if (!eglChooseConfig(display, attribs, &egl_config, 1, &n) || !n)
                        throw std::runtime_error("EGL config missing");
                    const EGLint pbuffer[] = {EGL_WIDTH, config.profile.width, EGL_HEIGHT, config.profile.height, EGL_NONE};
                    surface = eglCreatePbufferSurface(display, egl_config, pbuffer);
                    gl = eglCreateContext(display, egl_config, EGL_NO_CONTEXT, nullptr);
                    if (!eglMakeCurrent(display, surface, surface, gl))
                        throw std::runtime_error("EGL context failed");
                    mjv_makeScene(model, &scene, 2000);
                    mjr_makeContext(model, &render, mjFONTSCALE_100);
                    mjr_setBuffer(mjFB_OFFSCREEN, &render);
                    render.readDepthMap = mjDEPTH_ZEROFAR;
                    ready = true;
                }
                mjvOption options;
                mjv_defaultOption(&options);
                // Match demo depth visibility: terrain 0 + robot visual 2; collisions are group 3.
                for (int i = 0; i < 6; ++i)
                    options.geomgroup[i] = 0;
                options.geomgroup[0] = options.geomgroup[2] = 1;
                mjvCamera view;
                mjv_defaultCamera(&view);
                view.type = mjCAMERA_FIXED;
                view.fixedcamid = camera;
                mjv_updateScene(model, snapshot, &options, nullptr, &view, mjCAT_ALL, &scene);
                scene.flags[mjRND_SHADOW] = scene.flags[mjRND_REFLECTION] = 0;
                const int width_px = config.profile.width, height_px = config.profile.height;
                mjrRect viewport{0, 0, width_px, height_px};
                if (render.offWidth < width_px || render.offHeight < height_px)
                    mjr_resizeOffscreen(width_px, height_px, &render);
                mjr_render(viewport, &scene, &render);
                zbuffer.resize(width_px * height_px);
                mjr_readPixels(nullptr, zbuffer.data(), viewport, &render);
                if (warming_up) {
                    // EGL setup and the first draw may compile shaders for
                    // hundreds of ms. Never publish this stale first snapshot.
                    // Restart deadlines with a fresh physics snapshot instead.
                    pending = false;
                    rate.Reset();
                    continue;
                }
                const double near = model->vis.map.znear * model->stat.extent;
                const double far = model->vis.map.zfar * model->stat.extent;
                Frame frame;
                frame.time = snapshot->time;
                frame.clock = "sim";
                frame.sequence = ++sequence;
                frame.session = id.str() + "-" + std::to_string(epoch);
                frame.values.resize(zbuffer.size());
                for (int y = 0; y < height_px; ++y)
                    for (int x = 0; x < width_px; ++x) {
                        const float z = zbuffer[(height_px - 1 - y) * width_px + x];
                        // MuJoCo >=3.2 offscreen contexts use reverse-Z depth mapping.
                        const double distance = near * far / (near + double(z) * (far - near));
                        frame.values[y * width_px + x] =
                            (!std::isfinite(distance) || distance >= .99 * far) ? 0 : distance;
                    }
                if (applied_epoch != epoch) {
                    degrader.Reset();
                    applied_epoch = epoch;
                }
                degrader.Apply(frame.values);
                // Optional viewer packet: the same metric depth frame, then bottom-up RGB24.
                // The existing depth-only endpoint and its packet layout stay unchanged.
                if (want_preview) {
                    constexpr int width = 320, height = 180;
                    auto packet = depth::Encode(frame, config.profile);
                    const auto offset = packet.size();
                    packet.resize(offset + width * height * 3);
                    if (render.offWidth < width || render.offHeight < height)
                        mjr_resizeOffscreen(width, height, &render);
                    const mjrRect rgb_view{0, 0, width, height};
                    mjr_render(rgb_view, &scene, &render);
                    mjr_readPixels(packet.data() + offset, nullptr, rgb_view, &render);
                    preview->Send(packet);
                }
                if (last_report < 0 || frame.time - last_report >= 1) {
                    const auto holes = std::count(frame.values.begin(), frame.values.end(), 0.f);
                    runtime_logging::Log(runtime_logging::Level::kInfo,
                        "[depth publisher] raw invalid=" + std::to_string(100.0 * holes / frame.values.size()) +
                        "%; capture_time=" + std::to_string(frame.time), false);
                    last_report = frame.time;
                }
                // Simulation-time delivery preserves acquisition timestamps and
                // never sleeps on the physics thread. <=120 FPS / 1 s is bounded.
                if (delayed.size() >= 128) delayed.pop_front();
                if (want_depth) delayed.push_back(std::move(frame));
                pending = false;
            }
        } catch (const std::exception &e) {
            runtime_logging::Log(runtime_logging::Level::kError,
                std::string("[depth publisher] ") + e.what(), false);
        }
        mjr_freeContext(&render);
        mjv_freeScene(&scene);
        if (ctx)
            zmq_ctx_term(ctx);
        if (display != EGL_NO_DISPLAY) {
            eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (gl != EGL_NO_CONTEXT)
                eglDestroyContext(display, gl);
            if (surface != EGL_NO_SURFACE)
                eglDestroySurface(display, surface);
            // Other camera renderers in this process share the EGL display.
        }
    }
};
MujocoDepthPublisher::MujocoDepthPublisher(std::string e, const SimDepthConfig &config)
    : impl_(std::make_unique<Impl>(std::move(e), config)) {}
MujocoDepthPublisher::~MujocoDepthPublisher() = default;
void MujocoDepthPublisher::Prepare(const void *m) {
    impl_->Prepare(static_cast<const mjModel *>(m));
}
void MujocoDepthPublisher::Observe(double t, const void *d,
        const std::vector<std::pair<int, float>> *visibility) {
    impl_->Observe(t, d, visibility);
}
} // namespace perception
