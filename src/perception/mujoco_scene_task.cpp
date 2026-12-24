/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_scene_task.cpp
 * @brief 场景任务观察器的实现
 */

#include "mujoco_scene_task.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "runtime_logger.h"
#include "snapshot_worker.h"

namespace perception {
namespace {

constexpr double kRecordPeriodS = 0.1;  // CSV rows per simulated second: 10

struct Record {
    double time = 0.0;
    double position = 0.0;
    double fraction = 0.0;
    double held = 0.0;
    bool succeeded = false;
    bool announce = false;  // The step at which the task was first judged done.
};

std::string Text(const mjModel *model, const char *name) {
    const int id = mj_name2id(model, mjOBJ_TEXT, name);
    if (id < 0) return "";
    // text_size counts the terminating zero.
    return std::string(model->text_data + model->text_adr[id]);
}

// The same scene may offer several instructions. These conditions are live, unlike the
// latched single-task score. Names are resolved once against the scene's stable visual model.
struct Goal {
    uint32_t bit = 0;
    double hold = 0, since = -1;
    int body = -1, reference = -1;
    double center[3]{}, half[3]{};
    bool at_least = false;
    double threshold = 0;
    std::vector<int> joints;

    bool Resolve(const mjModel *model, const std::string &definition) {
        std::istringstream input(definition);
        std::string type, name;
        if (!(input >> hold >> type) || !std::isfinite(hold) || hold < 0) return false;
        if (type == "box") {
            std::string parent;
            if (!(input >> name >> parent)) return false;
            body = mj_name2id(model, mjOBJ_BODY, name.c_str());
            reference = mj_name2id(model, mjOBJ_BODY, parent.c_str());
            for (double &x : center) if (!(input >> x) || !std::isfinite(x)) return false;
            for (double &x : half) if (!(input >> x) || !std::isfinite(x) || x <= 0) return false;
            return body > 0 && reference >= 0 && !(input >> name);
        }
        at_least = type == "max_ge";
        if (!at_least && type != "max_le") return false;
        if (!(input >> threshold) || !(threshold >= 0 && threshold <= 1)) return false;
        while (input >> name) {
            const int id = mj_name2id(model, mjOBJ_JOINT, name.c_str());
            if (id < 0 || !model->jnt_limited[id] ||
                (model->jnt_type[id] != mjJNT_HINGE && model->jnt_type[id] != mjJNT_SLIDE)) return false;
            joints.push_back(id);
        }
        return !joints.empty();
    }

    bool Met(const mjModel *model, const mjData *data) const {
        if (body >= 0) {
            mjtNum delta[3], local[3];
            mju_sub3(delta, data->xpos + 3 * body, data->xpos + 3 * reference);
            mju_mulMatTVec3(local, data->xmat + 9 * reference, delta);
            for (int i = 0; i < 3; ++i) {
                if (!(std::abs(local[i] - center[i]) <= half[i])) return false;
            }
            return true;
        }
        double largest = 0;
        for (const int id : joints) {
            const auto *range = model->jnt_range + 2 * id;
            const double travel = std::max(std::abs(range[0]), std::abs(range[1]));
            const double value = std::abs(data->qpos[model->jnt_qposadr[id]]);
            if (!(travel > 0) || !std::isfinite(value)) return false;
            largest = std::max(largest, value / travel);
        }
        return at_least ? largest >= threshold : largest <= threshold;
    }
};

}  // namespace

class MujocoSceneTask::Impl {
public:
    void Observe(double time, const mjModel *model, const mjData *data) {
        if (!resolved_) {
            resolved_ = true;
            try {
                Resolve(model);
            } catch (const std::exception &error) {
                active_ = false;
                error_ = error.what();
                runtime_logging::Log(runtime_logging::Level::kError,
                    std::string("[scene_task] ") + error.what(), false);
            }
        }
        goals_mask_ = 0;
        for (auto &goal : goals_) {
            if (!goal.Met(model, data)) {
                goal.since = -1;
                continue;
            }
            if (goal.since < 0 || time < last_time_) goal.since = time;
            if (time - goal.since + 1.0e-9 >= goal.hold) goals_mask_ |= goal.bit;
        }
        if (!active_) {
            last_time_ = time;
            return;
        }
        if (time < last_time_) {
            // The simulation was reset: the task starts over.
            succeeded_ = false;
            holding_ = false;
            held_ = 0.0;
            next_record_ = time;
        }
        last_time_ = time;
        const double position = data->qpos[qpos_adr_];
        fraction_ = std::clamp((position - closed_) / (open_ - closed_), 0.0, 1.0);
        const bool met = at_least_ ? fraction_ >= threshold_ : fraction_ <= threshold_;
        if (met) {
            if (!holding_) {
                holding_ = true;
                hold_start_ = time;
            }
            held_ = time - hold_start_;
        } else {
            holding_ = false;
            held_ = 0.0;
        }
        const bool announce = !succeeded_ && met && held_ + 1.0e-9 >= hold_time_;
        if (announce) succeeded_ = true;
        if (announce || time + 1.0e-9 >= next_record_) {
            next_record_ = time + kRecordPeriodS;
            log_->Publish(Record{time, position, fraction_, held_, succeeded_, announce});
        }
    }

    uint32_t goals_mask_ = 0;
    bool active_ = false;
    bool succeeded_ = false;
    double fraction_ = 0.0;
    double held_ = 0.0;
    std::string error_;

private:
    std::vector<Goal> goals_;
    void Resolve(const mjModel *model) {
        for (unsigned i = 0; i < 32; ++i) {
            const auto key = "sim_goal_" + std::to_string(i + 1);
            const auto definition = Text(model, key.c_str());
            if (definition.empty()) continue;
            Goal goal;
            goal.bit = uint32_t{1} << i;
            if (!goal.Resolve(model, definition)) {
                goals_.clear();
                throw std::runtime_error("invalid scene condition: " + key);
            }
            goals_.push_back(std::move(goal));
        }
        const std::string joint = Text(model, "scene_task_joint");
        const int numeric = mj_name2id(model, mjOBJ_NUMERIC, "scene_task_success");
        if (joint.empty() && numeric < 0) return;  // The scene defines no task.
        if (joint.empty() || numeric < 0) {
            throw std::runtime_error("the scene task needs both scene_task_joint and scene_task_success");
        }
        const int id = mj_name2id(model, mjOBJ_JOINT, joint.c_str());
        if (id < 0 || (model->jnt_type[id] != mjJNT_HINGE && model->jnt_type[id] != mjJNT_SLIDE)) {
            throw std::runtime_error("scene_task_joint must name a hinge or slide joint of the scene: " + joint);
        }
        if (model->numeric_size[numeric] != 4) {
            throw std::runtime_error("scene_task_success must hold closed, open, fraction and hold_time");
        }
        const mjtNum *values = model->numeric_data + model->numeric_adr[numeric];
        closed_ = values[0];
        open_ = values[1];
        threshold_ = values[2];
        hold_time_ = values[3];
        if (!(std::abs(open_ - closed_) > 1.0e-9) || !(threshold_ >= 0.0 && threshold_ <= 1.0) ||
            !(hold_time_ >= 0.0) || !std::isfinite(hold_time_)) {
            throw std::runtime_error("scene_task_success needs open != closed, a fraction in [0, 1] "
                "and a nonnegative hold_time");
        }
        const std::string condition = Text(model, "scene_task_condition");
        if (condition.empty() || condition == "at_least") {
            at_least_ = true;
        } else if (condition == "at_most") {
            at_least_ = false;
        } else {
            throw std::runtime_error("scene_task_condition must be at_least or at_most");
        }
        qpos_adr_ = model->jnt_qposadr[id];
        const std::string description = Text(model, "scene_task");
        std::ostringstream summary;
        summary << "[scene_task] " << (description.empty() ? joint : description) << ": joint " << joint
            << ", done when its opening fraction stays " << (at_least_ ? "at or above " : "at or below ")
            << threshold_ << " for " << hold_time_ << " s";
        runtime_logging::Log(runtime_logging::Level::kInfo, summary.str(), false);
        log_ = std::make_unique<runtime_logging::SnapshotWorker<Record, 32>>([](const Record &record) {
            std::ostringstream row;
            row << std::fixed << std::setprecision(4) << record.time << ',' << std::setprecision(6)
                << record.position << ',' << record.fraction << ',' << std::setprecision(4) << record.held
                << ',' << (record.succeeded ? 1 : 0);
            runtime_logging::RecordCsv("sim_scene_task",
                "sim_time_s,joint_pos,fraction,held_s,succeeded", row.str());
            if (record.announce) {
                std::ostringstream message;
                message << "[scene_task] done at simulated time " << std::fixed << std::setprecision(2)
                    << record.time << " s, opening fraction " << record.fraction;
                runtime_logging::Log(runtime_logging::Level::kInfo, message.str(), false);
            }
        });
        active_ = true;
    }

    bool resolved_ = false;
    int qpos_adr_ = 0;
    double closed_ = 0.0;
    double open_ = 1.0;
    double threshold_ = 0.0;
    double hold_time_ = 0.0;
    bool at_least_ = true;
    bool holding_ = false;
    double hold_start_ = 0.0;
    double last_time_ = -1.0;
    double next_record_ = 0.0;
    std::unique_ptr<runtime_logging::SnapshotWorker<Record, 32>> log_;
};

MujocoSceneTask::MujocoSceneTask() : impl_(std::make_unique<Impl>()) {}

MujocoSceneTask::~MujocoSceneTask() = default;

void MujocoSceneTask::Observe(double time, const void *model, const void *data) {
    impl_->Observe(time, static_cast<const mjModel *>(model), static_cast<const mjData *>(data));
}

uint32_t MujocoSceneTask::Goals() const { return impl_->goals_mask_; }

bool MujocoSceneTask::Active() const { return impl_->active_; }

bool MujocoSceneTask::Succeeded() const { return impl_->succeeded_; }

double MujocoSceneTask::Fraction() const { return impl_->fraction_; }

double MujocoSceneTask::HeldSeconds() const { return impl_->held_; }

const std::string &MujocoSceneTask::Error() const { return impl_->error_; }

}  // namespace perception
