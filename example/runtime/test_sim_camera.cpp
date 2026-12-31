/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_sim_camera.cpp
 * @brief 仿真相机流测试：离屏渲染具名相机，核对帧的朝向、时间戳、可见分组、深度和标定
 */

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <mujoco/mujoco.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "rgb/camera_stream.h"
#include "rgb/mujoco_camera_publisher.h"
#include "robot_base.h"

namespace {

constexpr int kSkipped = 77;

void Require(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << std::endl;
        std::exit(1);
    }
}

bool Throws(const std::function<void()> &operation) {
    try {
        operation();
    } catch (const std::exception &) {
        return true;
    }
    return false;
}

// The camera looks along +X. A red box sits above the optical axis and a green one below;
// a blue wall in geom group 0 hides both unless that group is switched off.
const char *kScene = R"(
<mujoco>
    <visual><global offwidth="320" offheight="240"/></visual>
    <worldbody>
        <light pos="0 0 3"/>
        <camera name="head" pos="0 0 1" xyaxes="0 -1 0 0 0 1" fovy="60"/>
        <camera name="orthographic" pos="0 0 1" xyaxes="0 -1 0 0 0 1" fovy="2" orthographic="true"/>
        <body name="slider" pos="2 0 0">
            <joint name="slide" type="slide" axis="0 0 1"/>
            <geom type="box" size="0.3 0.3 0.3" pos="0 0 1.6" rgba="1 0 0 1" group="1"/>
            <geom type="box" size="0.3 0.3 0.3" pos="0 0 0.4" rgba="0 1 0 1" group="2"/>
        </body>
        <geom type="box" size="0.05 2 2" pos="1 0 1" rgba="0 0 1 1" group="0"/>
    </worldbody>
</mujoco>
)";

bool OffscreenRenderingAvailable() {
    const auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    const EGLDisplay display = get_platform_display
        ? get_platform_display(0x31DD, EGL_DEFAULT_DISPLAY, nullptr) : eglGetDisplay(EGL_DEFAULT_DISPLAY);
    return display != EGL_NO_DISPLAY && eglInitialize(display, nullptr, nullptr) &&
        eglBindAPI(EGL_OPENGL_API);
}

struct Scene {
    mjModel *model = nullptr;
    mjData *data = nullptr;

    explicit Scene(const std::string &path) {
        std::ofstream(path) << kScene;
        char error[512] = "";
        model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        Require(model != nullptr, std::string("cannot load the test scene: ") + error);
        data = mj_makeData(model);
        mj_forward(model, data);
    }
    ~Scene() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

// Advances simulated time until a frame arrives or the wall-clock budget runs out.
std::optional<perception::CameraFrame> NextFrame(perception::MujocoCameraPublisher &publisher,
        perception::CameraInput &camera, const Scene &scene, double &time, double budget_s = 20.0) {
    perception::CameraFrame frame;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(budget_s);
    while (std::chrono::steady_clock::now() < deadline) {
        time += 0.002;
        scene.data->time = time;
        publisher.Observe(time, scene.model, scene.data);
        if (camera.Read(frame, 2)) return frame;
    }
    return std::nullopt;
}

struct Pixel {
    int r, g, b;
};

Pixel At(const perception::CameraFrame &frame, int row, int column) {
    const uint8_t *p = &frame.rgb[(static_cast<std::size_t>(row) * frame.width + column) * 3];
    return {p[0], p[1], p[2]};
}

// Shading changes the brightness of a surface, not which channel dominates.
bool Red(const Pixel &p) { return p.r > 100 && p.r > 2 * p.g && p.r > 2 * p.b; }
bool Green(const Pixel &p) { return p.g > 100 && p.g > 2 * p.r && p.g > 2 * p.b; }

void ConfigTest(const std::string &directory) {
    const std::string path = directory + "/cameras.yaml";
    const auto load = [&](const std::string &text) {
        std::ofstream(path) << text;
        return perception::LoadSimCameras(robot_base::YamlFile::Load(path));
    };
    Require(load("simulation: {mujoco: {viewer: false}}\n").empty(), "no cameras configured");
    const auto cameras = load(
        "simulation:\n  mujoco:\n    cameras:\n"
        "      - {name: ego_view, camera: head, endpoint: 'tcp://*:5565', width: 64, height: 48,\n"
        "         fps: 10, geom_groups: [1, 2], shadows: false, depth: true}\n"
        "      - {name: wrist, camera: wrist_cam, endpoint: 'tcp://*:5566'}\n");
    Require(cameras.size() == 2 && cameras[0].name == "ego_view" && cameras[0].camera == "head" &&
        cameras[0].width == 64 && cameras[0].height == 48 && cameras[0].fps == 10.0 &&
        cameras[0].geom_groups == std::vector<int>({1, 2}) && !cameras[0].shadows && cameras[0].depth &&
        cameras[1].width == 320 && cameras[1].height == 240 && cameras[1].shadows && !cameras[1].depth &&
        cameras[1].geom_groups.empty(), "camera list");
    const std::string prefix = "simulation:\n  mujoco:\n    cameras:\n";
    for (const std::string &bad : {
            std::string("      - {camera: head, endpoint: 'tcp://*:5565'}\n"),
            std::string("      - {name: a, endpoint: 'tcp://*:5565'}\n"),
            std::string("      - {name: a, camera: head}\n"),
            std::string("      - {name: a, camera: head, endpoint: 'tcp://*:5565', width: 8}\n"),
            std::string("      - {name: a, camera: head, endpoint: 'tcp://*:5565', fps: 0}\n"),
            std::string("      - {name: a, camera: head, endpoint: 'tcp://*:5565', geom_groups: [6]}\n"),
            std::string("      - {name: a, camera: head, endpoint: 'tcp://*:5565'}\n"
                "      - {name: a, camera: other, endpoint: 'tcp://*:5566'}\n"),
            std::string("      - {name: a, camera: head, endpoint: 'tcp://*:5565'}\n"
                "      - {name: b, camera: other, endpoint: 'tcp://*:5565'}\n")}) {
        Require(Throws([&] { load(prefix + bad); }), "invalid camera config accepted: " + bad);
    }
    Require(Throws([&] { load("simulation: {mujoco: {cameras: 3}}\n"); }), "cameras must be a list");
}

void RenderTest(const std::string &directory) {
    Scene scene(directory + "/scene.xml");
    perception::SimCameraConfig config;
    config.name = "ego_view";
    config.camera = "head";
    config.endpoint = "ipc://" + directory + "/camera";
    config.width = 64;
    config.height = 48;
    config.fps = 50.0;
    config.geom_groups = {1, 2};
    perception::MujocoCameraPublisher publisher(config);
    perception::CameraInput camera(config.endpoint);

    double time = 0.0;
    const auto first = NextFrame(publisher, camera, scene, time);
    Require(first.has_value(), "no frame arrived from the simulated camera");
    Require(first->name == "ego_view" && first->clock == "sim" && first->width == 64 &&
        first->height == 48 && first->sequence >= 1 && first->time > 0.0 && first->time <= time,
        "frame header");
    // Row 0 is the top of the image: red above the optical axis, green below, no blue wall.
    Require(Red(At(*first, 12, 32)), "the upper half does not show the red box");
    Require(Green(At(*first, 36, 32)), "the lower half does not show the green box");

    // The frame shows the pose of its timestamp: raise both boxes by one box height.
    scene.data->qpos[0] = 0.6;
    std::optional<perception::CameraFrame> moved;
    const double moved_at = time;
    for (int i = 0; i < 20 && (!moved || moved->time <= moved_at); ++i) {
        moved = NextFrame(publisher, camera, scene, time);
        Require(moved.has_value(), "the camera stream stopped");
    }
    Require(moved->time > moved_at && moved->sequence > first->sequence && moved->session == first->session,
        "frames must advance in time within one session");
    Require(Green(At(*moved, 24, 32)), "the frame does not follow the copied pose");

    // Frames are spaced by the configured rate in simulated time.
    const auto next = NextFrame(publisher, camera, scene, time);
    Require(next.has_value() && next->time - moved->time >= 1.0 / config.fps - 1.0e-6,
        "frames arrive faster than the configured rate");

    // A simulation reset restarts the time axis under a new session.
    time = 0.0;
    std::optional<perception::CameraFrame> restarted;
    for (int i = 0; i < 20 && (!restarted || restarted->session == first->session); ++i) {
        restarted = NextFrame(publisher, camera, scene, time);
        Require(restarted.has_value(), "no frame after the time axis restarted");
    }
    Require(restarted->session != first->session && restarted->time < moved->time,
        "a restarted time axis must carry a new session");
}

void MissingCameraTest(const std::string &directory) {
    Scene scene(directory + "/scene.xml");
    perception::SimCameraConfig config;
    config.name = "wrist";
    config.camera = "not_in_the_scene";
    config.endpoint = "ipc://" + directory + "/missing";
    perception::MujocoCameraPublisher publisher(config);
    perception::CameraInput camera(config.endpoint);
    double time = 0.0;
    Require(!NextFrame(publisher, camera, scene, time, 1.5).has_value(),
        "a camera missing from the scene must not publish frames");
    perception::RgbdFrame frame;
    Require(Throws([&] { publisher.Latest(0, &frame); }), "a stopped camera must not look like a late one");
}

// Advances simulated time until an RGB-D frame newer than `after` arrives.
perception::RgbdFrame NextDepthFrame(perception::MujocoCameraPublisher &publisher, const Scene &scene,
        double &time, uint64_t after) {
    perception::RgbdFrame frame;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (!publisher.Latest(after, &frame)) {
        Require(std::chrono::steady_clock::now() < deadline, "no RGB-D frame arrived");
        time += 0.002;
        publisher.Observe(time, scene.model, scene.data);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return frame;
}

// The front face of the red box is 1.7 m ahead, its center `height` above the optical axis.
void ExpectRedBox(const perception::RgbdFrame &frame, double height) {
    const double z = 1.7 - frame.position[0];
    const int row = static_cast<int>(std::lround(frame.cy - height * frame.fy / z));
    const int column = static_cast<int>(std::lround(frame.cx));
    Require(Red(At(frame, row, column)), "the projected pixel is not red");
    Require(std::abs(frame.depth_m[static_cast<std::size_t>(row) * frame.width + column] - z) < 0.002,
        "depth is not the distance along the optical axis");
    Require(frame.depth_m[0] == 0.0F, "background depth must be zero");
}

// A task in this process reads color, depth and calibration of one rendering, with or without a
// subscriber to the color stream.
void DepthTest(const std::string &directory) {
    Scene scene(directory + "/scene.xml");
    perception::SimCameraConfig config;
    config.name = "ego_view";
    config.camera = "head";
    config.endpoint = "ipc://" + directory + "/depth";
    config.fps = 50.0;
    config.geom_groups = {1, 2};
    config.depth = true;
    perception::MujocoCameraPublisher publisher(config);

    double time = 0.0;
    const auto first = NextDepthFrame(publisher, scene, time, 0);
    Require(first.name == "ego_view" && first.width == 320 && first.height == 240 &&
        first.rgb.size() == 320U * 240 * 3 && first.depth_m.size() == 320U * 240, "RGB-D frame layout");
    Require(std::abs(first.fx - 120.0 / std::tan(mjPI / 6.0)) < 1e-9 && first.fx == first.fy &&
        first.cx == 159.5 && first.cy == 119.5, "intrinsics");
    Require(first.position == std::array<double, 3>({0.0, 0.0, 1.0}) &&
        std::abs(first.rotation[2] + 1.0) < 1e-12 && std::abs(first.rotation[7] - 1.0) < 1e-12, "extrinsics");
    ExpectRedBox(first, 0.6);
    perception::RgbdFrame untouched;
    Require(!publisher.Latest(first.sequence + 1000, &untouched) && untouched.width == 0, "a frame was delivered twice");

    // The frame shows the pose of its timestamp.
    scene.data->qpos[0] = -0.6;
    const double moved_at = time;
    auto moved = first;
    while (moved.time <= moved_at) moved = NextDepthFrame(publisher, scene, time, moved.sequence);
    ExpectRedBox(moved, 0.0);

    // Subscribers get the same image.
    perception::CameraInput camera(config.endpoint);
    bool shared = false;
    for (int i = 0; i < 200 && !shared; ++i) {
        const auto color = NextFrame(publisher, camera, scene, time);
        Require(color.has_value(), "no color frame from a camera with depth");
        perception::RgbdFrame frame;
        shared = publisher.Latest(0, &frame) && frame.sequence == color->sequence;
        if (shared) Require(frame.time == color->time && frame.rgb == color->rgb, "the images differ");
    }
    Require(shared, "color and RGB-D frames never matched");

    // A reset voids the old frames, also one that is still being drawn. The sequence keeps growing.
    uint64_t last = moved.sequence;
    for (int round = 0; round < 10; ++round) {
        time = 100.0;
        publisher.Observe(time, scene.model, scene.data);
        time = 0.0;
        // A step is skipped while the worker holds the lock, so the reset may be noticed a step later.
        for (int i = 0; i < 3; ++i) {
            publisher.Observe(time, scene.model, scene.data);
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        const auto restarted = NextDepthFrame(publisher, scene, time, 0);
        Require(restarted.time < 100.0 && restarted.sequence > last && restarted.session != moved.session,
            "a frame from before the reset was delivered after it");
        last = restarted.sequence;
    }

    // The calibration only describes perspective cameras.
    config.camera = "orthographic";
    config.endpoint = "ipc://" + directory + "/orthographic";
    perception::MujocoCameraPublisher unsupported(config);
    Require(Throws([&] {
        for (int i = 0; i < 5000; ++i) {
            unsupported.Observe(0.002 * i, scene.model, scene.data);
            Require(!unsupported.Latest(0, &untouched), "an orthographic camera delivered a frame");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }), "an orthographic camera was accepted for depth");
}

}  // namespace

int main() {
    char pattern[] = "/tmp/humanoid_sim_camera_XXXXXX";
    const char *directory = ::mkdtemp(pattern);
    Require(directory != nullptr, "cannot create a temporary directory");
    ConfigTest(directory);
    if (!OffscreenRenderingAvailable()) {
        std::cout << "sim camera: SKIPPED (no offscreen OpenGL through EGL)" << std::endl;
        return kSkipped;
    }
    RenderTest(directory);
    MissingCameraTest(directory);
    DepthTest(directory);
    std::cout << "sim camera: PASS" << std::endl;
    return 0;
}
