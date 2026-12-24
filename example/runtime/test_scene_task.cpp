/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_scene_task.cpp
 * @brief 场景任务观察器测试：开度、保持时长、完成判定、仿真重置和不可用的任务定义
 */

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include "mujoco_scene_task.h"

namespace {

void Require(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << std::endl;
        std::exit(1);
    }
}

bool Near(double a, double b) {
    return std::abs(a - b) < 1.0e-9;
}

// A door on a hinge that opens towards negative angles, and a drawer on a slide.
std::string Scene(const std::string &custom) {
    return R"(
<mujoco>
    <worldbody>
        <body name="door" pos="1 0 0.5">
            <joint name="door_hinge" type="hinge" axis="0 0 1" range="-1.6 0"/>
            <geom type="box" size="0.2 0.01 0.3" pos="0.2 0 0"/>
        </body>
        <body name="drawer" pos="1 1 0.5">
            <joint name="drawer_slide" type="slide" axis="1 0 0" range="0 0.4"/>
            <geom type="box" size="0.2 0.2 0.1"/>
        </body>
        <body name="ball" pos="0 0 1">
            <freejoint name="ball_free"/>
            <geom type="sphere" size="0.05"/>
        </body>
    </worldbody>
    <custom>)" + custom + R"(</custom>
</mujoco>)";
}

struct Model {
    explicit Model(const std::string &custom) {
        char error[512] = "";
        mjSpec *spec = mj_parseXMLString(Scene(custom).c_str(), nullptr, error, sizeof(error));
        Require(spec != nullptr, std::string("scene must parse: ") + error);
        model = mj_compile(spec, nullptr);
        mj_deleteSpec(spec);
        Require(model != nullptr, "scene must compile");
        data = mj_makeData(model);
    }
    ~Model() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
    void Set(const char *joint, double position) {
        data->qpos[model->jnt_qposadr[mj_name2id(model, mjOBJ_JOINT, joint)]] = position;
    }
    mjModel *model = nullptr;
    mjData *data = nullptr;
};

const char *kOpenDoor = R"(
        <text name="scene_task" data="open the door"/>
        <text name="scene_task_joint" data="door_hinge"/>
        <text name="scene_task_condition" data="at_least"/>
        <numeric name="scene_task_success" data="0 -1.6 0.5 1.0"/>)";

void TestOpening() {
    Model scene(kOpenDoor);
    perception::MujocoSceneTask task;
    scene.Set("door_hinge", -0.16);
    task.Observe(0.0, scene.model, scene.data);
    Require(task.Active() && task.Error().empty(), "a complete task definition must be accepted");
    Require(Near(task.Fraction(), 0.1) && !task.Succeeded(), "the fraction follows closed and open, not the sign");

    // Past the threshold, but not for long enough.
    scene.Set("door_hinge", -1.0);
    for (double time = 0.1; time < 0.85; time += 0.1) task.Observe(time, scene.model, scene.data);
    Require(Near(task.Fraction(), 0.625) && !task.Succeeded() && task.HeldSeconds() > 0.6,
        "the condition must be held for hold_time");
    // The door swings back: the hold starts over.
    scene.Set("door_hinge", -0.7);
    task.Observe(0.9, scene.model, scene.data);
    Require(Near(task.HeldSeconds(), 0.0) && !task.Succeeded(), "leaving the threshold resets the hold");
    scene.Set("door_hinge", -1.9);
    for (double time = 1.0; time < 1.95; time += 0.1) task.Observe(time, scene.model, scene.data);
    Require(Near(task.Fraction(), 1.0) && !task.Succeeded(), "the fraction is limited to 1 beyond the open position");
    task.Observe(2.0, scene.model, scene.data);
    Require(task.Succeeded(), "the task is done once the condition has held for hold_time");
    // Done stays done for the rest of the run.
    scene.Set("door_hinge", 0.0);
    task.Observe(2.1, scene.model, scene.data);
    Require(task.Succeeded() && Near(task.Fraction(), 0.0), "a finished task stays finished");

    // The simulation is reset: time starts over and so does the task.
    task.Observe(0.0, scene.model, scene.data);
    Require(!task.Succeeded() && Near(task.HeldSeconds(), 0.0), "a reset must start the task over");
}

void TestClosing() {
    Model scene(R"(
        <text name="scene_task_joint" data="drawer_slide"/>
        <text name="scene_task_condition" data="at_most"/>
        <numeric name="scene_task_success" data="0 0.4 0.05 0"/>)");
    perception::MujocoSceneTask task;
    scene.Set("drawer_slide", 0.3);
    task.Observe(0.0, scene.model, scene.data);
    Require(task.Active() && Near(task.Fraction(), 0.75) && !task.Succeeded(), "an open drawer is not closed");
    scene.Set("drawer_slide", 0.01);
    task.Observe(0.1, scene.model, scene.data);
    Require(task.Succeeded(), "without a hold time the task is done at the first step that meets the condition");
}

void TestWithoutTask() {
    Model scene("");
    perception::MujocoSceneTask task;
    task.Observe(0.0, scene.model, scene.data);
    Require(!task.Active() && task.Error().empty() && !task.Succeeded(), "a scene without a task is not an error");
}

void TestLiveGoals() {
    Model scene(R"(
        <text name="sim_goal_1" data="0.1 box ball world 0 0 1 .2 .2 .3"/>
        <text name="sim_goal_2" data="0 max_ge .5 door_hinge drawer_slide"/>
        <text name="sim_goal_3" data="0 max_le .1 door_hinge drawer_slide"/>
        <text name="sim_goal_4" data="0 box ball drawer 0 0 0 .1 .1 .1"/>)");
    perception::MujocoSceneTask task;
    const auto observe = [&](double time) {
        mj_forward(scene.model, scene.data);
        task.Observe(time, scene.model, scene.data);
        return task.Goals();
    };
    Require(observe(1) == 4 && observe(1.1) == 5, "respect box dwell");
    scene.Set("door_hinge", -1);
    Require(observe(1.2) == 3, "negative hinge and simultaneous goals");
    scene.Set("door_hinge", 0);
    scene.Set("drawer_slide", .3);
    Require(observe(1.3) == 3, "a different open joint prevents close");
    Require(observe(0) == 2, "time reset clears dwell");
    auto *pos = scene.data->qpos + scene.model->jnt_qposadr[mj_name2id(scene.model, mjOBJ_JOINT, "ball_free")];
    pos[0] = 1.3;
    pos[1] = 1;
    pos[2] = .5;
    Require(observe(.2) == 10, "the box follows its reference body");
    scene.Set("drawer_slide", 0);
    Require(observe(.3) == 4, "moving the reference revokes the box goal");
    Model invalid(R"(<text name="sim_goal_1" data="0 max_ge .5 missing"/>)");
    perception::MujocoSceneTask bad;
    bad.Observe(0, invalid.model, invalid.data);
    Require(!bad.Goals() && !bad.Error().empty(), "missing goal joint");
}

void TestRejected() {
    const char *cases[] = {
        // No success numbers.
        R"(<text name="scene_task_joint" data="door_hinge"/>)",
        // No joint.
        R"(<numeric name="scene_task_success" data="0 -1.6 0.5 1.0"/>)",
        // The joint does not exist.
        R"(<text name="scene_task_joint" data="window"/><numeric name="scene_task_success" data="0 1 0.5 1"/>)",
        // A free joint has no single position.
        R"(<text name="scene_task_joint" data="ball_free"/><numeric name="scene_task_success" data="0 1 0.5 1"/>)",
        // Three numbers.
        R"(<text name="scene_task_joint" data="door_hinge"/><numeric name="scene_task_success" data="0 1 0.5"/>)",
        // Open equals closed.
        R"(<text name="scene_task_joint" data="door_hinge"/><numeric name="scene_task_success" data="1 1 0.5 1"/>)",
        // Fraction outside [0, 1].
        R"(<text name="scene_task_joint" data="door_hinge"/><numeric name="scene_task_success" data="0 1 1.5 1"/>)",
        // Negative hold time.
        R"(<text name="scene_task_joint" data="door_hinge"/><numeric name="scene_task_success" data="0 1 0.5 -1"/>)",
        // Unknown condition.
        R"(<text name="scene_task_joint" data="door_hinge"/><text name="scene_task_condition" data="equal"/>)"
        R"(<numeric name="scene_task_success" data="0 1 0.5 1"/>)",
    };
    for (const char *custom : cases) {
        Model scene(custom);
        perception::MujocoSceneTask task;
        scene.Set("door_hinge", -1.6);
        task.Observe(0.0, scene.model, scene.data);
        task.Observe(5.0, scene.model, scene.data);
        Require(!task.Active() && !task.Error().empty() && !task.Succeeded(),
            std::string("an unusable task definition must be reported: ") + custom);
    }
}

}  // namespace

int main() {
    TestOpening();
    TestClosing();
    TestWithoutTask();
    TestLiveGoals();
    TestRejected();
    std::cout << "scene task tests passed" << std::endl;
    return 0;
}
