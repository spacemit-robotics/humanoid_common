/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_visual_grasp.cpp
 * @brief 抓放状态机的场景检查、接管范围、夹爪起点、请求、取消与交还测试
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "mujoco_visual_grasp.h"
#include <algorithm>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace visual_grasp;  // NOLINT(build/namespaces)
namespace {
constexpr std::uint64_t kUpperBody = ((std::uint64_t{1} << 28) - 1) & ~std::uint64_t{0xfff};
const std::vector<double> kStand = {-.2, 0., 0., .48, -.28, 0., -.2, 0., 0., .48, -.28, 0., 0., 0.,
    .15, .25, 0., 1.15, 0., 0., 0., .15, -.25, 0., 1.15, 0., 0., 0.};

struct Scene {
    explicit Scene(const std::string &path) {
        char error[1024]{};
        model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        if (!model) std::cerr << error << '\n';
        assert(model);
        data = mj_makeData(model);
        data->qpos[2] = .98;
        for (int i = 0; i < 28; ++i)
            data->qpos[model->jnt_qposadr[model->actuator_trnid[2 * i]]] = kStand[i];
        mj_forward(model, data);
    }
    ~Scene() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
    Scene(const Scene &) = delete;
    Scene &operator=(const Scene &) = delete;
    mjModel *model = nullptr;
    mjData *data = nullptr;
};
bool NoFrame(std::uint64_t, perception::RgbdFrame *) {
    return false;
}

robot_base::ControlCmd Seed(robot_base::ControlMode mode = robot_base::ControlMode::RL) {
    robot_base::ControlCmd seed;
    seed.mode = mode;
    seed.target_pos = kStand;
    for (int i = 0; i < 28; ++i)
        seed.target_pos[i] += .01 * (i % 3);
    seed.target_vel.assign(28, .02);
    seed.target_torque.assign(28, .5);
    return seed;
}
std::size_t ThreadCount() {
    return static_cast<std::size_t>(
        std::distance(std::filesystem::directory_iterator("/proc/self/task"),
            std::filesystem::directory_iterator{}));
}

void TestRejectsUnsuitableScene(Scene *scene) {
    auto *m = scene->model;
    const auto rejects = [&](Config config = Config{}) {
        try {
            MujocoVisualGrasp grasp(config, m, NoFrame);
            return false;
        } catch (const std::invalid_argument &) {
            return true;
        }
    };
    const auto with = [&](int *field, int value) {
        const int saved = *field;
        *field = value;
        const bool rejected = rejects();
        *field = saved;
        return rejected;
    };
    assert(with(&m->nu, m->nu - 1));
    for (int actuator : {12, 14, 21}) {
        assert(with(m->actuator_trnid + 2 * actuator, -1));
        assert(with(m->actuator_trnid + 2 * actuator, m->actuator_trnid[2 * 15]));
    }
    // Neighbours that swapped their whole declaration still match their own joint by name.
    for (int first : {12, 14, 24}) {
        const auto swap = [&] {
            std::swap(m->name_actuatoradr[first], m->name_actuatoradr[first + 1]);
            std::swap(m->actuator_trnid[2 * first], m->actuator_trnid[2 * first + 2]);
        };
        swap();
        const bool rejected = rejects();
        swap();
        assert(rejected);
    }
    // Both grippers must drive their own finger.
    assert(with(m->actuator_trnid + 2 * 28, m->actuator_trnid[2 * 29]));
    assert(with(m->actuator_trntype + 28, mjTRN_TENDON));
    assert(with(m->actuator_biastype + 14, mjBIAS_AFFINE));
    const auto renamed = [&](mjtObj type, const char *name) {
        const int id = mj_name2id(m, type, name);
        assert(id >= 0);
        const int address = type == mjOBJ_SITE ? m->name_siteadr[id]
            : type == mjOBJ_GEOM               ? m->name_geomadr[id]
                                            : m->name_bodyadr[id];
        const char saved = m->names[address];
        m->names[address] = '#';
        const bool rejected = rejects();
        m->names[address] = saved;
        return rejected;
    };
    assert(renamed(mjOBJ_SITE, "sort_slot_red"));
    assert(renamed(mjOBJ_BODY, "sort_object_blue"));
    assert(renamed(mjOBJ_GEOM, "left_gripper_positive_pad"));
    assert(renamed(mjOBJ_SITE, "right_grasp_tcp"));
    Config invalid;
    invalid.payload_mass_kg = -1.;
    assert(rejects(invalid));
    bool no_camera = false;
    try {
        MujocoVisualGrasp grasp(Config{}, m, {});
    } catch (const std::invalid_argument &) {
        no_camera = true;
    }
    assert(no_camera);
}

// Follows a hand-back to its end. The targets must reach the policy without a jump.
void HandsBack(MujocoVisualGrasp *grasp, Scene *scene, const robot_base::ControlCmd &seed,
    double *time) {
    robot_base::ControlCmd output;
    grasp->Update(*time, seed, scene->data, &output);
    auto last = output.target_pos;
    const double begin = *time;
    while (grasp->Running()) {
        assert(grasp->GetStatus().phase == Phase::HAND_BACK && grasp->TakeoverMask() == 0);
        assert(grasp->GetAuxiliaryTargetPos().size() == 2);
        *time += .01;
        assert(*time - begin < 10.);
        grasp->Update(*time, seed, scene->data, &output);
        for (int i = 0; i < 28; ++i)
            assert(std::abs(output.target_pos[i] - last[i]) < .006);
        last = output.target_pos;
    }
    assert(*time - begin > .9);
    assert(output.target_pos == seed.target_pos && output.target_vel == seed.target_vel);
    assert(output.target_torque == seed.target_torque && grasp->TakeoverMask() == 0);
    // The grippers belong to the policy again as well.
    assert(grasp->GetAuxiliaryTargetPos().empty());
}

void TestTakeover(Scene *scene) {
    Config config;
    config.payload_mass_kg = .08;
    MujocoVisualGrasp grasp(config, scene->model, NoFrame);
    robot_base::ControlCmd output;
    // Outside RL the command passes through, even without a physics state.
    const auto idle = Seed(robot_base::ControlMode::DAMP);
    grasp.Update(0., idle, nullptr, &output);
    assert(output.target_pos == idle.target_pos && output.target_torque == idle.target_torque);
    assert(grasp.TakeoverMask() == 0 && grasp.GetStatus().phase == Phase::IDLE);

    // The policy keeps every joint until the task is requested.
    const auto seed = Seed();
    for (double time : {0., .5, 5.}) {
        grasp.Update(time, seed, scene->data, &output);
        assert(output.target_pos == seed.target_pos && output.target_torque == seed.target_torque);
        assert(grasp.TakeoverMask() == 0 && !grasp.Running());
        assert(grasp.GetAuxiliaryTargetPos().empty());
    }
    assert(grasp.Start(1.) && grasp.Running());
    assert(!grasp.Start(1.));
    grasp.Update(1., seed, scene->data, &output);
    assert(grasp.TakeoverMask() == kUpperBody);
    for (int i = 0; i < 12; ++i)
        assert(output.target_pos[i] == seed.target_pos[i] && output.target_vel[i] == .02);
    // The upper body starts from the measured joints.
    for (int i = 12; i < 28; ++i)
        assert(std::abs(output.target_pos[i] - kStand[i]) < 1e-12 && output.target_vel[i] == 0.);
    // The payload torque must not act before an object is held.
    assert(output.target_torque == seed.target_torque);

    // Without images the task looks down for a target and then gives up. The arms
    // stay still.
    double time = 1.;
    while (time < 40. && grasp.GetStatus().phase != Phase::HAND_BACK) {
        time += .01;
        grasp.Update(time, seed, scene->data, &output);
        for (int i = 14; i < 28; ++i)
            assert(std::abs(output.target_pos[i] - kStand[i]) < 1e-12);
        assert(std::abs(output.target_pos[12]) < 1e-12);
        assert(output.target_pos[13] >= kStand[13] - 1e-12 && output.target_pos[13] <= .5 + 1e-12);
    }
    assert(output.target_pos[13] > .3);
    std::cerr << "no camera: " << grasp.GetStatus().reason << " after " << time - 1. << " s\n";
    // Both arms still rest where the policy left them, so the joints go back to it.
    HandsBack(&grasp, scene, seed, &time);
    assert(grasp.GetStatus().phase == Phase::ABORT);
    assert(grasp.GetStatus().reason == "CAMERA_STREAM_STALE" && !grasp.GetStatus().cancelled);
    grasp.Update(time + .01, idle, scene->data, &output);
    assert(grasp.TakeoverMask() == 0 && grasp.GetStatus().phase == Phase::IDLE);
}

void TestCancelAndRepeat(Scene *scene) {
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    robot_base::ControlCmd output;
    const auto seed = Seed();
    grasp.Cancel();  // nothing to cancel, and the next start is not affected
    double time = 1.;
    for (int run = 0; run < 2; ++run) {
        assert(grasp.Start(time));
        // The first run is cancelled while the arms settle, the second one afterwards.
        for (int i = 0; i < (run == 0 ? 20 : 70); ++i, time += .01)
            grasp.Update(time, seed, scene->data, &output);
        assert(grasp.GetStatus().phase == (run == 0 ? Phase::SETTLE : Phase::OBSERVE));
        assert(grasp.TakeoverMask() == kUpperBody);
        grasp.Cancel();
        grasp.Cancel();
        grasp.Update(time, seed, scene->data, &output);
        assert(grasp.GetStatus().phase == Phase::HAND_BACK && grasp.Running());
        HandsBack(&grasp, scene, seed, &time);
        assert(grasp.GetStatus().phase == Phase::DONE && grasp.GetStatus().cancelled);
        assert(grasp.GetStatus().reason.empty() && grasp.GetStatus().completed == 0);
        time += 1.;
    }
}

void TestRequests(Scene *scene) {
    using Operation = robot_base::InteractionRequest::Operation;
    using Answer = robot_base::InteractionStatus::Phase;
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    GraspRequests requests("pick_place");
    robot_base::ControlCmd output;
    const auto seed = Seed();
    double time = 1.;
    const auto send = [&](Operation operation, std::uint64_t sequence, const char *action) {
        requests.Handle(time, {sequence, operation, action}, &grasp);
        grasp.Update(time, seed, scene->data, &output);
        requests.Report(grasp);
        time += .01;
        assert(time < 30.);
        return requests.GetAnswer().phase;
    };
    const auto start = [&](std::uint64_t sequence, const char *action = "pick_place") {
        return send(Operation::START, sequence, action);
    };
    const auto cancel = [&](std::uint64_t sequence) { return send(Operation::CANCEL, sequence, ""); };
    const auto none = [&] { return send(Operation::NONE, 0, ""); };
    const auto answered = [&](std::uint64_t sequence, bool accepted, const std::string &action,
        const std::string &detail) {
        const auto &answer = requests.GetAnswer();
        return answer.sequence == sequence && answer.request_accepted == accepted &&
            answer.action == action && requests.GetDetail() == detail;
    };

    assert(start(11, "wave") == Answer::REJECTED && !grasp.Running());
    assert(answered(11, false, "wave", "the driver has no such task"));
    assert(none() == Answer::REJECTED);
    // The start 12 is missed. Its cancel must not repeat the result of the previous task.
    assert(cancel(13) == Answer::IDLE && answered(13, true, "", ""));
    assert(none() == Answer::IDLE);

    for (int i = 0; i < 20; ++i)
        assert(start(14) == Answer::PLAYING && answered(14, true, "pick_place", ""));
    // Without a request the task withdraws. It is not idle before it has ended.
    assert(none() == Answer::BLEND_OUT);
    while (cancel(15) == Answer::BLEND_OUT)
        assert(grasp.Running() && answered(15, true, "pick_place", ""));
    assert(cancel(15) == Answer::FINISHED && answered(15, true, "pick_place", ""));
    assert(none() == Answer::FINISHED);
    assert(cancel(17) == Answer::IDLE && answered(17, true, "", ""));
    assert(none() == Answer::IDLE);

    // The task fails by itself while the controller still asks for it, so a cancel that
    // crosses the result keeps it. A repeated start does not begin again.
    while (start(18) != Answer::REJECTED) {}
    assert(start(18) == Answer::REJECTED && !grasp.Running());
    assert(answered(18, true, "pick_place", "CAMERA_STREAM_STALE"));
    assert(cancel(19) == Answer::REJECTED && answered(19, true, "pick_place", "CAMERA_STREAM_STALE"));
    requests.Reset();
    assert(answered(0, false, "", "") && requests.GetAnswer().phase == Answer::IDLE);
}

// A camera that stopped with an error must not end the driver. Without it the task goes
// back to the policy, like without images.
void TestCameraFailure(Scene *scene) {
    bool failed = false;
    MujocoVisualGrasp grasp(Config{}, scene->model,
        [&](std::uint64_t, perception::RgbdFrame *) -> bool {
            if (failed) throw std::runtime_error("the camera stopped after an error");
            return false;
        });
    robot_base::ControlCmd output;
    const auto seed = Seed();
    double time = 1.;
    for (bool cancelled : {false, true}) {
        failed = false;
        assert(grasp.Start(time));
        for (; grasp.GetStatus().phase != Phase::OBSERVE; time += .01)
            grasp.Update(time, seed, scene->data, &output);
        failed = true;
        const double begin = time;
        for (; grasp.GetStatus().phase == Phase::OBSERVE; time += .01) {
            assert(time < begin + 2.);
            if (cancelled) grasp.Cancel();
            grasp.Update(time, seed, scene->data, &output);
        }
        assert(grasp.GetStatus().phase == Phase::HAND_BACK);
        HandsBack(&grasp, scene, seed, &time);
        assert(grasp.GetStatus().phase == (cancelled ? Phase::DONE : Phase::ABORT));
        assert(grasp.GetStatus().reason == (cancelled ? "" : "CAMERA_FAILED"));
        time += 1.;
    }
}

// Draws the red cube on the table and the marker of its tray, seen from straight above.
perception::RgbdFrame Drawn(double time, std::uint64_t sequence, int cube_px) {
    perception::RgbdFrame frame;
    frame.time = time;
    frame.sequence = sequence;
    frame.width = frame.height = 160;
    frame.rgb.assign(3 * 160 * 160, 0);
    frame.depth_m.assign(160 * 160, 0.f);
    constexpr double kCubeDistance = 1.;
    frame.fx = frame.fy = cube_px * kCubeDistance / .05;
    frame.cx = frame.cy = 79.5;
    frame.position = {.4, .1, .95 + kCubeDistance};
    frame.rotation = {1., 0., 0., 0., 1., 0., 0., 0., 1.};
    const auto square = [&](int left, int top, int size, int channel, double distance) {
        for (int v = top; v < top + size; ++v)
            for (int u = left; u < left + size; ++u) {
                frame.rgb[3 * (160 * v + u) + channel] = 220;
                frame.depth_m[160 * v + u] = static_cast<float>(distance);
            }
    };
    square(80 - cube_px / 2, 80 - cube_px / 2, cube_px, 0, kCubeDistance);
    square(120, 40, 8, 1, kCubeDistance + .05);
    return frame;
}

// The arm starts only for an object that the queue has selected. A cube of 36 pixels is
// found and measured, but it is too small to be selected.
void TestStartsOnlyForASelectedObject(Scene *scene) {
    const auto seed = Seed();
    robot_base::ControlCmd output;
    for (int cube_px : {6, 10}) {
        double time = 1.;
        std::uint64_t sequence = 0;
        MujocoVisualGrasp grasp(Config{}, scene->model,
            [&](std::uint64_t, perception::RgbdFrame *frame) {
                *frame = Drawn(time, ++sequence, cube_px);
                return true;
            });
        assert(grasp.Start(time));
        for (; time < 6. && grasp.Running(); time += .01) {
            grasp.Update(time, seed, scene->data, &output);
            if (grasp.GetStatus().plans_submitted > 0) break;
        }
        std::cerr << "cube of " << cube_px << " px: " << PhaseName(grasp.GetStatus().phase)
                << ", visible " << grasp.GetStatus().target_valid << ", object '"
                << grasp.GetStatus().task_object << "'\n";
        assert(grasp.GetStatus().target_valid);
        const bool selected = grasp.GetStatus().task_object == "sort_object_red";
        assert(selected == (cube_px == 10));
        assert((grasp.GetStatus().phase == Phase::OBSERVE) == !selected);
    }
}

// Until the takeover the policy has every joint, so a cancel ends the task at once.
void TestCancelBeforeTakeover(Scene *scene) {
    constexpr int kLeftRoll = 15;
    double &speed = scene->data->qvel[
        scene->model->jnt_dofadr[scene->model->actuator_trnid[2 * kLeftRoll]]];
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    robot_base::ControlCmd output;
    const auto seed = Seed();
    double time = 1.;
    // The arms still move too fast at the cancel, or they have just become slow enough.
    for (double last_speed : {50., 0.}) {
        speed = 50.;
        assert(grasp.Start(time));
        for (int i = 0; i < 50; ++i, time += .01) {
            grasp.Update(time, seed, scene->data, &output);
            assert(grasp.Running() && grasp.TakeoverMask() == 0);
        }
        speed = last_speed;
        grasp.Cancel();
        for (int i = 0; i < 3; ++i, time += .01) {
            grasp.Update(time, seed, scene->data, &output);
            assert(!grasp.Running() && grasp.TakeoverMask() == 0);
            assert(output.target_pos == seed.target_pos && grasp.GetAuxiliaryTargetPos().empty());
            assert(grasp.GetStatus().phase == Phase::DONE && grasp.GetStatus().cancelled);
            assert(grasp.GetStatus().reason.empty());
        }
    }
    assert(grasp.Start(time));  // the next start is not affected
    grasp.Update(time, seed, scene->data, &output);
    assert(grasp.TakeoverMask() == kUpperBody);
}

// The task may hold the arms stiffer than the policy does. The gains never jump.
void TestArmGains(Scene *scene) {
    Config config;
    config.arm_kp = {450., 150., 150., 90., 30., 30., 30.};
    config.arm_kd = {10., 2.5, 2.5, 8.5, 1.7, 3.4, 1.7};
    auto seed = Seed();
    robot_base::ControlCmd output;
    {
        // The gains of the policy are needed to blend from.
        MujocoVisualGrasp grasp(config, scene->model, NoFrame);
        assert(grasp.Start(1.));
        grasp.Update(1., seed, scene->data, &output);
        assert(!grasp.Running() && grasp.GetStatus().reason == "INVALID_MODEL_OR_COMMAND");
    }
    seed.kp.assign(28, 50.);
    seed.kd.assign(28, 1.5);
    for (double run : {.2, 1.5}) {  // cancelled during the rise and after it
        MujocoVisualGrasp grasp(config, scene->model, NoFrame);
        grasp.Update(0., seed, scene->data, &output);
        assert(output.kp == seed.kp && output.kd == seed.kd);
        assert(grasp.Start(1.));
        auto last = seed;
        double peak = 0.;
        for (double time = 1.; grasp.Running(); time += .01) {
            assert(time < 10.);
            if (time > 1. + run) grasp.Cancel();
            grasp.Update(time, seed, scene->data, &output);
            for (int i = 0; i < 28; ++i) {
                if (i < 14) assert(output.kp[i] == seed.kp[i] && output.kd[i] == seed.kd[i]);
                assert(std::abs(output.kp[i] - last.kp[i]) < 8.1);
                assert(std::abs(output.kd[i] - last.kd[i]) < .18);
            }
            peak = std::max(peak, output.kp[14]);
            if (time > 1.6 && grasp.TakeoverMask() != 0)
                for (int i = 0; i < 7; ++i) {
                    assert(output.kp[14 + i] == config.arm_kp[i]);
                    assert(output.kd[21 + i] == config.arm_kd[i]);
                    // Both arms get their own weight on top of the torque of the policy.
                    for (int joint : {14 + i, 21 + i}) {
                        const int dof =
                            scene->model->jnt_dofadr[scene->model->actuator_trnid[2 * joint]];
                        assert(std::abs(output.target_torque[joint] - .5 -
                            scene->data->qfrc_bias[dof]) < 1e-9);
                    }
                }
            for (int i = 0; i < 28; ++i)
                assert(std::abs(output.target_torque[i] - last.target_torque[i]) < .4);
            last = output;
        }
        assert(run < .5 ? peak > 100. && peak < 300. : peak == 450.);
        assert(output.target_torque == seed.target_torque);
        assert(output.kp == seed.kp && output.kd == seed.kd);
    }
    config.arm_kd.pop_back();
    bool rejected = false;
    try {
        MujocoVisualGrasp grasp(config, scene->model, NoFrame);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    assert(rejected);
}

// The policy swings the arms while it balances, and the swing outlasts the takeover.
void TestSwingingArmsSettleFirst(Scene *scene) {
    constexpr int kRightRoll = 22;
    auto *d = scene->data;
    double &roll = d->qpos[scene->model->jnt_qposadr[scene->model->actuator_trnid[2 * kRightRoll]]];
    const auto swing = [&](double time, double amplitude) {
        roll = kStand[kRightRoll] + amplitude * std::sin(2. * std::acos(-1.) * 2.5 * time);
    };
    const auto seed = Seed();
    robot_base::ControlCmd output;
    for (double start : {5., 5.1, 5.3}) {  // the middle and both ends of a swing
        MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
        double time = 0.;
        for (; time < start - 1e-9; time += .01) {
            swing(time, .13);
            grasp.Update(time, seed, d, &output);
        }
        assert(grasp.Start(time));
        double last = roll;
        while (grasp.GetStatus().phase == Phase::IDLE || grasp.GetStatus().phase == Phase::SETTLE) {
            swing(time, .16 * std::exp(-(time - start) / .6));
            if (grasp.TakeoverMask() == 0) last = roll;
            grasp.Update(time, seed, d, &output);
            // Until the takeover the policy keeps the arms.
            if (grasp.TakeoverMask() == 0) assert(output.target_pos == seed.target_pos);
            else assert(std::abs(output.target_pos[kRightRoll] - last) < .0035 + 1e-9);
            last = output.target_pos[kRightRoll];
            time += .01;
            assert(time < start + 5.);
        }
        assert(grasp.GetStatus().phase == Phase::OBSERVE && time > start + 1.);
        // The arm is held at the center of the swing, wherever the start fell.
        assert(std::abs(last - kStand[kRightRoll]) < .03);
    }
    // Arms that never come to rest go back to the policy.
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    assert(grasp.Start(0.));
    double time = 0.;
    for (; time < 30. && grasp.GetStatus().phase != Phase::HAND_BACK; time += .01) {
        swing(time, .13);
        grasp.Update(time, seed, d, &output);
    }
    assert(time > 19. && grasp.GetStatus().reason == "PHASE_TIMEOUT");
    swing(0., 0.);
}

// A target set while an arm swings inwards lets it coast into the body.
void TestTakeoverWaitsForTurningPoint(Scene *scene) {
    constexpr int kLeftRoll = 15;
    auto *d = scene->data;
    double &speed = d->qvel[scene->model->jnt_dofadr[scene->model->actuator_trnid[2 * kLeftRoll]]];
    const auto seed = Seed();
    robot_base::ControlCmd output;
    const auto wait = [&](MujocoVisualGrasp *grasp, const auto &speed_at) {
        assert(grasp->Start(1.));
        for (double time = 1.; time < 10.; time += .01) {
            speed = speed_at(time - 1.);
            grasp->Update(time, seed, d, &output);
            if (grasp->TakeoverMask() != 0) return time - 1.;
            // The policy keeps the arms and the task stays in its first phase.
            assert(output.target_pos == seed.target_pos && grasp->Running());
        }
        return 10.;
    };
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    // A swing with a period of 0.6 s, started at its fastest point.
    const double swing = wait(&grasp, [](double t) {
        return -4. * std::cos(2. * std::acos(-1.) * t / .6);
    });
    assert(swing > .1 && swing < .15 && std::abs(speed) < 1.2);
    // A steady motion only delays the task.
    grasp.Update(20., Seed(robot_base::ControlMode::DAMP), d, &output);
    const double steady = wait(&grasp, [](double) { return 2.5; });
    assert(steady > 1.4 && steady < 1.6);
    speed = 0.;
}

// Shoulders that swing inwards in turn never leave a moment for the takeover.
void TestTakeoverTimesOut(Scene *scene) {
    const auto roll = [scene](int joint) -> double & {
        return scene->data->qpos[
            scene->model->jnt_qposadr[scene->model->actuator_trnid[2 * joint]]];
    };
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    const auto seed = Seed();
    robot_base::ControlCmd output;
    double time = 0.;
    const auto step = [&] {
        const bool left = std::fmod(time, .4) < .2;
        roll(15) = kStand[15] - (left ? .12 : 0.);
        roll(22) = kStand[22] + (left ? 0. : .12);
        grasp.Update(time, seed, scene->data, &output);
        // The policy keeps every joint, also when the task gives up.
        assert(grasp.TakeoverMask() == 0 && output.target_pos == seed.target_pos);
        time += .01;
    };
    while (time < 3.) step();
    const double begin = time;
    assert(grasp.Start(time));
    while (grasp.Running() && time < begin + 30.) step();
    assert(!grasp.Running() && std::abs(time - begin - Config{}.phase_timeout_s) < .1);
    assert(grasp.GetStatus().phase == Phase::ABORT);
    assert(grasp.GetStatus().reason == "PHASE_TIMEOUT");
    roll(15) = kStand[15];
    roll(22) = kStand[22];
}

// The hand passes close to the hip at the inner end of a swing.
void TestTakeoverAwayFromTheBody(Scene *scene) {
    auto *d = scene->data;
    const auto seed = Seed();
    robot_base::ControlCmd output;
    for (int joint : {15, 22}) {
        const double outwards = joint == 15 ? 1. : -1.;
        const int actuated = scene->model->actuator_trnid[2 * joint];
        double &roll = d->qpos[scene->model->jnt_qposadr[actuated]];
        double &speed = d->qvel[scene->model->jnt_dofadr[actuated]];
        const double rate = 2. * std::acos(-1.) * 2.5;
        for (double start : {5., 5.1, 5.2, 5.3}) {
            MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
            double time = 0.;
            const auto step = [&] {
                roll = kStand[joint] + outwards * .13 * std::sin(rate * time);
                speed = outwards * .13 * rate * std::cos(rate * time);
                grasp.Update(time, seed, d, &output);
            };
            for (; time < start - 1e-9; time += .01) step();
            assert(grasp.Start(time));
            for (; time < start + 2.; time += .01) {
                step();
                if (grasp.TakeoverMask() != 0) break;
            }
            assert(grasp.TakeoverMask() != 0 && time < start + .5);
            // Taken over at the outer end of the swing.
            assert(outwards * (roll - kStand[joint]) > .1);
        }
        roll = kStand[joint];
        speed = 0.;
    }
}

void TestGripperStartsAtAppliedTarget(Scene *scene) {
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    robot_base::ControlCmd output;
    auto *d = scene->data;
    const double tick = .06 / .7 * .01;
    for (double applied : {-.06, -.04}) {
        grasp.Update(0., Seed(robot_base::ControlMode::DAMP), d, &output);
        d->ctrl[28] = applied;
        d->ctrl[29] = -.05;
        const int tcp = mj_name2id(scene->model, mjOBJ_SITE, "left_grasp_tcp");
        // Integration moves qpos before the derived positions follow. The task
        // must use the joints and must not touch the live data.
        const double old_z = d->site_xpos[3 * tcp + 2];
        d->qpos[2] += .002;
        assert(grasp.Start(1.));
        grasp.Update(1., Seed(), d, &output);
        assert(std::abs(grasp.GetStatus().tcp_z - old_z - .002) < 1e-9);
        assert(d->site_xpos[3 * tcp + 2] == old_z);
        d->qpos[2] -= .002;
        const auto first = grasp.GetAuxiliaryTargetPos();
        assert(first.size() == 2);
        assert(first[0] >= applied && first[0] - applied <= tick + 1e-9);
        assert(first[1] >= -.05 && first[1] + .05 <= tick + 1e-9);
        grasp.Update(1.001, Seed(), d, &output);
        assert(grasp.GetAuxiliaryTargetPos() == first);
        grasp.Update(1.01, Seed(), d, &output);
        assert(grasp.GetAuxiliaryTargetPos()[0] - first[0] <= tick + 1e-9);
    }
    d->ctrl[28] = d->ctrl[29] = 0.;
}

void TestInvalidEntryLeavesRobotAlone(Scene *scene) {
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    robot_base::ControlCmd output;
    const auto check = [&](const robot_base::ControlCmd &seed) {
        assert(grasp.Start(1.));
        for (double time : {1., 1.01}) {
            grasp.Update(time, seed, scene->data, &output);
            assert(grasp.GetStatus().phase == Phase::ABORT && grasp.TakeoverMask() == 0);
            // Empty keeps the targets that the simulator already applies.
            assert(grasp.GetAuxiliaryTargetPos().empty());
            assert(output.target_pos == seed.target_pos);
        }
    };
    for (double bad : {std::numeric_limits<double>::quiet_NaN(), .01, -.07}) {
        scene->data->ctrl[29] = bad;
        check(Seed());
    }
    scene->data->ctrl[29] = 0.;
    auto truncated = Seed();
    truncated.target_pos.pop_back();
    check(truncated);
}

// Building or joining a planner on the physics thread would delay the robot
// state long enough to trip the state timeout of the controller.
void TestReentryKeepsThreads(Scene *scene) {
    MujocoVisualGrasp grasp(Config{}, scene->model, NoFrame);
    const auto threads = ThreadCount();
    robot_base::ControlCmd output;
    for (int entry = 0; entry < 3; ++entry) {
        assert(grasp.Start(entry));
        grasp.Update(entry, Seed(), scene->data, &output);
        assert(grasp.GetStatus().phase == Phase::SETTLE && grasp.TakeoverMask() == kUpperBody);
        assert(grasp.GetAuxiliaryTargetPos().size() == 2);
        grasp.Update(entry + .5, Seed(robot_base::ControlMode::ZERO), scene->data, &output);
        assert(!grasp.Running() && grasp.GetStatus().phase == Phase::IDLE);
        // Nor does the task keep the grippers when the robot is back in RL.
        grasp.Update(entry + .6, Seed(), scene->data, &output);
        assert(grasp.GetAuxiliaryTargetPos().empty());
        assert(ThreadCount() == threads);
    }
}
}  // namespace

int main(int argc, char **argv) {
    assert(argc == 2);
    const std::string path = std::string(argv[1]) + "/resources/xml/scene_picker.xml";
    if (!std::filesystem::exists(path)) {
        std::cout << "visual grasp: SKIPPED, no " << path << '\n';
        return 77;
    }
    Scene scene(path);
    TestRejectsUnsuitableScene(&scene);
    TestTakeover(&scene);
    TestCancelAndRepeat(&scene);
    TestRequests(&scene);
    TestCameraFailure(&scene);
    TestStartsOnlyForASelectedObject(&scene);
    TestCancelBeforeTakeover(&scene);
    TestArmGains(&scene);
    TestSwingingArmsSettleFirst(&scene);
    TestTakeoverWaitsForTurningPoint(&scene);
    TestTakeoverTimesOut(&scene);
    TestTakeoverAwayFromTheBody(&scene);
    TestGripperStartsAtAppliedTarget(&scene);
    TestInvalidEntryLeavesRobotAlone(&scene);
    TestReentryKeepsThreads(&scene);
    std::cout << "visual grasp: PASS\n";
}
