/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_grasp_planner.cpp
 * @brief 在头部 RGB-D 抓放场景中测试双臂整条路线的规划、拒绝条件与规划线程退出
 */

// The checks below use assert, so keep it active in Release builds.
#undef NDEBUG
#include <cassert>

#include "ompl_grasp_worker.h"
#include <dlfcn.h>
#include <pthread.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace visual_grasp;  // NOLINT(build/namespaces)

// Delays one native wait with its mutex held, which exposes the window between
// the check of the wait condition and the wait itself. A shutdown that notifies
// without taking that mutex loses the wakeup.
static std::atomic<bool> delay_wait{false}, waiting{false};
extern "C" int pthread_cond_wait(pthread_cond_t *condition, pthread_mutex_t *mutex) {
    using Wait = int (*)(pthread_cond_t *, pthread_mutex_t *);
    static const auto native = reinterpret_cast<Wait>(dlsym(RTLD_NEXT, "pthread_cond_wait"));
    assert(native);
    if (delay_wait.exchange(false)) {
        waiting.store(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return native(condition, mutex);
}

namespace {
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
const std::vector<double> kStand = {-.2, 0., 0., .48, -.28, 0., -.2, 0., 0., .48, -.28, 0., 0., 0.,
    .15, .25, 0., 1.15, 0., 0., 0., .15, -.25, 0., 1.15, 0., 0., 0.};

struct Scene {
    explicit Scene(const std::string &path) {
        char error[1024]{};
        model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        if (!model) std::cerr << error << '\n';
        assert(model);
        data = mj_makeData(model);
    }
    ~Scene() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
    Scene(const Scene &) = delete;
    Scene &operator=(const Scene &) = delete;
    int Qpos(int actuator) const { return model->jnt_qposadr[model->actuator_trnid[2 * actuator]]; }
    void Stand() {
        mj_resetData(model, data);
        data->qpos[0] = -.034;
        data->qpos[2] = .98;
        for (int i = 0; i < 28; ++i)
            data->qpos[Qpos(i)] = kStand[i];
        mj_forward(model, data);
    }
    mjModel *model = nullptr;
    mjData *data = nullptr;
};

GraspPlanResult Wait(OmplGraspWorker *worker, std::uint64_t id) {
    assert(id);
    GraspPlanResult result;
    // Generous, because the test machine may be busy. budget_s bounds the search.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!worker->Poll(id, &result)) {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return result;
}

GraspPlanRequest PickupRequest(const Scene &scene, bool left, const ArmJoints &joints) {
    const double sign = left ? 1. : -1.;
    GraspPlanRequest request;
    request.object_geom = left ? "sort_object_red_geom" : "sort_object_blue_geom";
    request.whole_route = request.structured_opening = true;
    request.seed = joints;
    request.side = {0., sign * std::acos(-1.) / 2., 0., 1.2, 0., 0., 0.};
    request.clear = {scene.data->qpos[0] + .1, scene.data->qpos[1] + sign * .54, 1.1};
    request.goal = {.37, sign * .36, 1.1};
    request.travel_clearance = .06;
    request.budget_s = 20.;
    request.opening_time_budget_s = 20.;
    return request;
}

void TestPickupRoute(Scene *scene, bool left) {
    scene->Stand();
    const int first = left ? 14 : 21;
    const std::string tcp = left ? "left_grasp_tcp" : "right_grasp_tcp";
    ArmKinematics arm(scene->model, tcp, first);
    OmplGraspWorker worker(scene->model, tcp, first);
    const std::vector<double> before(scene->data->qpos, scene->data->qpos + scene->model->nq);
    const auto measured = arm.Joints(scene->data);
    auto request = PickupRequest(*scene, left, measured);
    // Start from the issued command. Starting from the measured joints would
    // first reverse the tracking offset.
    auto issued = measured;
    issued[0] += .01;
    request.command_start = issued;
    const auto result = Wait(&worker, worker.Submit(scene->data, request));
    std::cerr << tcp << " route valid=" << result.valid << ' ' << result.failure << ' '
            << result.planning_ms << " ms\n";
    assert(result.valid && result.route.valid && result.route.candidate_index >= 0);
    assert(result.snapshot_qpos == before);
    assert(result.route.side_path.front() == issued);

    assert(arm.SelectObject(request.object_geom));
    const JointPath *paths[] = {&result.route.side_path, &result.route.clear_path,
        &result.route.high_path, &result.route.grasp_path, &result.route.lift_path,
        &result.route.retreat_path};
    for (int p = 0; p < 6; ++p) {
        const auto &path = *paths[p];
        assert(path.size() >= 2);
        const bool near_object = p >= 3;
        for (std::size_t i = 1; i < path.size(); ++i)
            assert(arm.CheckMotion(scene->data, path[i - 1], path[i],
                near_object ? request.grasp_clearance : request.travel_clearance, nullptr,
                near_object));
    }
    const auto at = [&](const ArmJoints &q) { return arm.ToolPose(scene->data, q).position; };
    const auto grasp = at(result.route.grasp_path.back());
    const auto lift = at(result.route.lift_path.back());
    assert(std::hypot(grasp[0] - request.goal[0], grasp[1] - request.goal[1]) < .002);
    assert(std::abs(grasp[2] - request.grasp_z) < .002);
    assert(std::abs(lift[2] - request.lift_z) < .002);
    // The descent is a straight line, because the fingers pass the object sides.
    const auto high = at(result.route.grasp_path.front());
    for (const auto &q : result.route.grasp_path) {
        const auto point = at(q);
        const double t = (point[2] - high[2]) / (grasp[2] - high[2]);
        assert(std::hypot(point[0] - high[0] - t * (grasp[0] - high[0]),
                point[1] - high[1] - t * (grasp[1] - high[1])) < .0035);
    }

    // A path that cannot finish inside the phase must not start.
    auto rushed = request;
    rushed.opening_time_budget_s = .1;
    const auto late = Wait(&worker, worker.Submit(scene->data, rushed));
    std::cerr << "rushed: " << late.failure << "\n";
    assert(!late.valid && !late.route.valid);
    assert(late.failure.find("OPENING_TIME_BUDGET") != std::string::npos);

    auto far = request;
    (*far.command_start)[0] = measured[0] + .19;
    const auto lagging = Wait(&worker, worker.Submit(scene->data, far));
    assert(!lagging.valid && lagging.failure == "COMMAND_START_TRACKING_ERROR");

    // A small tracking error does not allow a colliding start either.
    const int palm =
        mj_name2id(scene->model, mjOBJ_GEOM, left ? "left_gripper_palm" : "right_gripper_palm");
    const int object = mj_name2id(
        scene->model, mjOBJ_JOINT, left ? "sort_object_red_free" : "sort_object_blue_free");
    assert(palm >= 0 && object >= 0);
    std::copy_n(scene->data->geom_xpos + 3 * palm, 3,
        scene->data->qpos + scene->model->jnt_qposadr[object]);
    mj_forward(scene->model, scene->data);
    const auto blocked = Wait(&worker, worker.Submit(scene->data, request));
    assert(!blocked.valid && blocked.failure.rfind("COMMAND_START_COLLISION/", 0) == 0);
}

// An empty hand can turn back anywhere between its entry pose and the object.
void TestReturnAlongTheWayOut(Scene *scene, bool left) {
    scene->Stand();
    const int first = left ? 14 : 21;
    const std::string tcp = left ? "left_grasp_tcp" : "right_grasp_tcp";
    ArmKinematics arm(scene->model, tcp, first);
    OmplGraspWorker worker(scene->model, tcp, first);
    const auto entry = arm.Joints(scene->data);
    const auto pickup = PickupRequest(*scene, left, entry);
    const auto route = Wait(&worker, worker.Submit(scene->data, pickup)).route;
    assert(route.valid && arm.SelectObject(pickup.object_geom));

    JointPath way_out;
    std::vector<std::size_t> turns;
    for (const auto *path : {&route.side_path, &route.clear_path, &route.high_path}) {
        for (std::size_t i = 1; i < path->size(); ++i) {
            const auto &from = (*path)[i - 1], &to = (*path)[i];
            double span = 0.;
            for (int j = 0; j < 7; ++j)
                span = std::max(span, std::abs(to[j] - from[j]));
            const int steps = static_cast<int>(std::ceil(span / .3));
            for (int k = 1; k <= steps; ++k) {
                ArmJoints joints{};
                for (int j = 0; j < 7; ++j)
                    joints[j] = from[j] + (to[j] - from[j]) * k / steps;
                way_out.push_back(joints);
            }
        }
        turns.push_back(way_out.size() / 2);
        turns.push_back(way_out.size());
    }
    for (const auto turn : turns) {
        assert(turn > 0);
        const auto &start = way_out[turn - 1];
        for (int j = 0; j < 7; ++j)
            scene->data->qpos[scene->Qpos(first + j)] = start[j];
        mj_forward(scene->model, scene->data);
        GraspPlanRequest request;
        request.object_geom = pickup.object_geom;
        request.command_start = start;
        request.joint_goal = entry;
        request.travel_clearance = pickup.travel_clearance;
        request.budget_s = 20.;
        request.opening_time_budget_s = 57.;
        request.opening_speed_rad_s = .3;
        const auto arcs = Wait(&worker, worker.Submit(scene->data, request));
        request.way_back.assign(way_out.rend() - turn, way_out.rend());
        const auto result = Wait(&worker, worker.Submit(scene->data, request));
        std::cerr << tcp << " return from " << turn << '/' << way_out.size()
                << " valid=" << result.valid << ' ' << result.failure << ' '
                << result.planning_ms << " ms, without the way out valid=" << arcs.valid << ' '
                << arcs.planning_ms << " ms\n";
        assert(result.valid);
        // More distance is kept where a route allows it, otherwise nothing changes.
        request.preferred_clearance = request.travel_clearance + .04;
        const auto wide = Wait(&worker, worker.Submit(scene->data, request));
        assert(wide.valid && wide.path.minimum_clearance_m >= result.path.minimum_clearance_m - 1e-9);
        std::cerr << "  gap " << result.path.minimum_clearance_m << " m, preferred "
                << wide.path.minimum_clearance_m << " m\n";
        request.preferred_clearance = .19;
        const auto fallback = Wait(&worker, worker.Submit(scene->data, request));
        assert(fallback.valid && fallback.path.waypoints == result.path.waypoints);
        const auto &path = result.path.waypoints;
        assert(path.size() >= 2 && path.front() == start && path.back() == entry);
        for (std::size_t i = 1; i < path.size(); ++i)
            assert(arm.CheckMotion(
                scene->data, path[i - 1], path[i], request.travel_clearance, nullptr, false));
    }
}

void TestPointRequests(Scene *scene) {
    scene->Stand();
    ArmKinematics arm(scene->model, "left_grasp_tcp", 14);
    OmplGraspWorker worker(scene->model, "left_grasp_tcp", 14);
    const auto start = arm.Joints(scene->data);
    auto goal = start;
    goal[0] += .03;
    const auto pose = arm.ToolPose(scene->data, goal);
    GraspPlanRequest request;
    request.object_geom = "sort_object_red_geom";
    request.seed = start;
    request.goal = pose.position;
    request.rotation = pose.rotation;
    const std::vector<double> before(scene->data->qpos, scene->data->qpos + scene->model->nq);
    const auto id = worker.Submit(scene->data, request);
    scene->data->qpos[0] += .1;  // the worker plans on its own copy
    const auto result = Wait(&worker, id);
    std::cerr << "point request valid=" << result.valid << ' ' << result.failure << '\n';
    assert(result.valid && result.snapshot_qpos == before && result.ik_residual_m < .001);
    assert(!OmplGraspWorker::SnapshotCompatible(scene->model, scene->data, result.snapshot_qpos));
    scene->data->qpos[0] -= .1;
    assert(OmplGraspWorker::SnapshotCompatible(scene->model, scene->data, result.snapshot_qpos));

    const auto obsolete = worker.Submit(scene->data, request);
    assert(obsolete);
    worker.Cancel();
    GraspPlanResult discarded;
    assert(!worker.Poll(obsolete, &discarded));

    request.goal = {5., 0., 5.};
    std::uint64_t unreachable = 0;
    while (!(unreachable = worker.Submit(scene->data, request)))
        std::this_thread::yield();
    const auto failed = Wait(&worker, unreachable);
    assert(!failed.valid && failed.failure == "POSE_IK_FAILED");
}

// The reported error belongs to the returned joints, also when the steps run out.
void TestInverseKinematicsResidual(Scene *scene) {
    scene->Stand();
    ArmKinematics arm(scene->model, "left_grasp_tcp", 14);
    const auto start = arm.Joints(scene->data);
    int unfinished = 0;
    for (double shift : {.05, .3, .6, 2.}) {
        for (bool constrained : {false, true}) {
            const auto pose = arm.ToolPose(scene->data, start);
            auto goal = pose.position;
            goal[0] += shift;
            const auto solved = arm.Solve(scene->data, goal, pose.rotation, start, constrained);
            const auto reached = arm.ToolPose(scene->data, solved.joints).position;
            const double error = std::hypot(reached[0] - goal[0], reached[1] - goal[1],
                reached[2] - goal[2]);
            assert(std::abs(solved.position_error_m - error) < 1e-9);
            assert(!solved.valid || error < .003);
            if (!solved.valid) ++unfinished;
        }
    }
    assert(unfinished >= 2);
}

void TestSnapshotAllowsOnlyNeckMotion(Scene *scene) {
    scene->Stand();
    auto *qpos = scene->data->qpos;
    const std::vector<double> snapshot(qpos, qpos + scene->model->nq);
    const auto compatible = [&](const std::vector<double> &saved, bool ignore_neck) {
        return OmplGraspWorker::SnapshotCompatible(scene->model, scene->data, saved, ignore_neck);
    };
    for (int neck : {12, 13}) {
        const int address = scene->Qpos(neck);
        qpos[address] += .1;
        assert(!compatible(snapshot, false) && compatible(snapshot, true));
        for (int joint : {14, 21}) {
            qpos[scene->Qpos(joint)] += .06;
            assert(!compatible(snapshot, true));
            qpos[scene->Qpos(joint)] -= .06;
        }
        qpos[0] += .011;
        assert(!compatible(snapshot, true));
        qpos[0] -= .011;
        qpos[address] = kNan;
        assert(!compatible(snapshot, true));
        std::copy(snapshot.begin(), snapshot.end(), qpos);
        auto invalid = snapshot;
        invalid[address] = kNan;
        assert(!compatible(invalid, true));
    }
}

void TestShutdownWhileEnteringWait(const Scene &scene) {
    alarm(60);  // a lost wakeup fails the test instead of hanging it
    delay_wait.store(true);
    auto worker = std::make_unique<OmplGraspWorker>(scene.model, "left_grasp_tcp", 14);
    while (!waiting.load())
        std::this_thread::yield();
    worker.reset();
    alarm(0);
}
}  // namespace

int main(int argc, char **argv) {
    assert(argc == 2);
    const std::string path = std::string(argv[1]) + "/resources/xml/scene_picker.xml";
    if (!std::filesystem::exists(path)) {
        std::cout << "grasp planner: SKIPPED, no " << path << '\n';
        return 77;
    }
    Scene scene(path);
    TestShutdownWhileEnteringWait(scene);
    TestSnapshotAllowsOnlyNeckMotion(&scene);
    TestPointRequests(&scene);
    TestInverseKinematicsResidual(&scene);
    TestPickupRoute(&scene, true);
    TestPickupRoute(&scene, false);
    TestReturnAlongTheWayOut(&scene, true);
    TestReturnAlongTheWayOut(&scene, false);
    std::cout << "grasp planner: PASS\n";
}
