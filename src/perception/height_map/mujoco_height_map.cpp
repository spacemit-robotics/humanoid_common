/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file mujoco_height_map.cpp
 * @brief Publish simulated static terrain and body-frame velocity as independent observations.
 */
#include "mujoco_height_map.h"
#include "height_map.h"
#include "body_velocity.h"
#include <mujoco/mujoco.h>
#include <zmq.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <future>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace perception::height_map {
namespace {
struct Source {
    std::string body, endpoint, frame;
    double period;
    std::optional<Geometry> grid;
    int id = -1;
};
struct Sample {
    double time = -1;
    std::array<double, 3> position{}, velocity{};
    double yaw = 0;
};
struct Surface {
    std::array<mjtNum, 3> size;
    std::array<mjtNum, 9> rotation;
    std::vector<std::array<mjtNum, 3>> cells;
};
struct StaticScene {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
    explicit StaticScene(const mjModel *source) {
        model.reset(mj_copyModel(nullptr, source));
        if (!model) throw std::runtime_error("cannot copy simulation terrain");
        for (int i = 0; i < model->ngeom; ++i)
            model->geom_group[i] = (model->geom_contype[i] || model->geom_conaffinity[i]) &&
                model->body_weldid[model->geom_bodyid[i]] == 0 ? 0 : 1;
        data.reset(mj_makeData(model.get()));
        if (!data) throw std::runtime_error("cannot allocate terrain scene");
        mj_forward(model.get(), data.get());
    }
    Surface Read(const Geometry &g, const Sample &p, Frame *f) const {
        const auto c = std::cos(p.yaw), s = std::sin(p.yaw), half = g.resolution_m * .45;
        Surface surface{{half, half, .003}, {c, -s, 0, s, c, 0, 0, 0, 1}, {}};
        const mjtByte groups[mjNGROUP] = {1};
        const mjtNum down[3] = {0, 0, -1};
        f->values.reserve(Cells(g));
        surface.cells.reserve(Cells(g));
        for (size_t i = 0; i < g.rows; ++i) {
            const double x = g.origin_x_m + i * g.resolution_m;
            for (size_t j = 0; j < g.cols; ++j) {
                const double y = g.origin_y_m + j * g.resolution_m;
                const mjtNum start[3] = {p.position[0] + c * x - s * y, p.position[1] + s * x + c * y, p.position[2]};
                const double d = mj_ray(model.get(), data.get(), start, down, groups, 1, -1, nullptr);
                f->values.push_back(d < 0 ? std::numeric_limits<float>::quiet_NaN() : -d);
                if (d >= 0) surface.cells.push_back({start[0], start[1], start[2] - d + .009});
            }
        }
        return surface;
    }
};
}  // namespace

class SimTerrain::Impl {
public:
    explicit Impl(const robot_base::YamlFile &yaml) {
        for (bool grid : {true, false}) {
            auto list = yaml.Read<std::vector<std::string>>(grid ? "simulation.mujoco.height_maps" :
                "simulation.mujoco.body_velocities").value_or(std::vector<std::string>{});
            for (const auto &key : list) {
                auto hz = yaml.Read<double>(key + ".sim_fps").value();
                if (!std::isfinite(hz) || hz <= 0 || hz > 100 ||
                    yaml.Read<std::string>(key + ".type").value() != (grid ? "height_map" : "body_linear_velocity"))
                    throw std::invalid_argument("invalid simulated observation: " + key);
                Source src{yaml.Read<std::string>(key + ".sim_body").value(), yaml.Read<std::string>(key + ".sim_endpoint").value(),
                    yaml.Read<std::string>(key + ".frame_id").value(), 1 / hz, std::nullopt};
                if (grid) {
                    const int rows = yaml.Read<int>(key + ".rows").value(), cols = yaml.Read<int>(key + ".cols").value();
                    if (rows <= 0 || cols <= 0) throw std::invalid_argument("invalid simulation grid dimensions");
                    src.grid = Geometry{src.frame, static_cast<size_t>(rows), static_cast<size_t>(cols), yaml.Read<double>(key + ".resolution_m").value(),
                        yaml.Read<double>(key + ".origin_x_m").value(), yaml.Read<double>(key + ".origin_y_m").value()};
                    if (Cells(*src.grid) > 65536) throw std::invalid_argument("simulation grid too large");
                }
                sources_.push_back(std::move(src));
            }
        }
        samples_.resize(sources_.size());
        view_.resize(sources_.size());
        std::promise<void> start;
        auto ready = start.get_future();
        worker_ = std::thread([this, started = std::move(start)]() mutable {
            try {
                std::unique_ptr<void, decltype(&zmq_ctx_term)> ctx(zmq_ctx_new(), zmq_ctx_term);
                if (!ctx) throw std::runtime_error("ZMQ context allocation failed");
                std::vector<std::unique_ptr<FramePublisher>> pubs;
                for (const auto &s : sources_) pubs.push_back(std::make_unique<FramePublisher>(ctx.get(), s.endpoint));
                std::shared_ptr<const StaticScene> terrain;
                std::vector<uint64_t> seq(pubs.size());
                std::vector<double> last(pubs.size(), -1);
                std::vector<Sample> samples(pubs.size());
                auto new_session = [] { return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()); };
                auto session = new_session();
                double previous = -1;
                started.set_value();
                while (true) {
                    {
                        std::unique_lock<std::mutex> lock(mutex_);
                        changed_.wait(lock, [this] { return stop_ || dirty_; });
                        if (stop_) break;
                        terrain = terrain_;
                        samples = samples_;
                        dirty_ = false;
                    }
                    if (!samples.empty() && samples.front().time < previous) {
                        session = new_session();
                        std::fill(last.begin(), last.end(), -1);
                    }
                    if (!samples.empty()) previous = samples.front().time;
                    for (size_t k = 0; k < pubs.size(); ++k) {
                        const auto &p = samples[k];
                        const auto &src = sources_[k];
                        if (!pubs[k]->HasSubscribers()) {
                            if (src.grid) std::atomic_store(&view_[k], std::shared_ptr<Surface>{});
                            continue;
                        }
                        if (p.time < 0 || p.time - last[k] < src.period - 1e-9) continue;
                        last[k] = p.time;
                        Frame f{{p.time, ++seq[k], session, "sim"}, {}};
                        if (src.grid) {
                            if (!terrain) continue;
                            auto surface = std::make_shared<Surface>(terrain->Read(*src.grid, p, &f));
                            pubs[k]->Send(Encode(f, *src.grid));
                            std::atomic_store(&view_[k], std::move(surface));
                        } else {
                            f.values.assign(p.velocity.begin(), p.velocity.end());
                            pubs[k]->Send(EncodeFrame(f, BodyVelocityHeader(src.frame), 3));
                        }
                    }
                }
            } catch (const std::exception &e) {
                try { started.set_exception(std::current_exception()); }
                catch (const std::future_error &) { std::cerr << "simulated observation stopped: " << e.what() << '\n'; }
            }
        });
        try { ready.get(); } catch (...) { worker_.join(); throw; }
    }
    ~Impl() {
        { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
        changed_.notify_one();
        worker_.join();
    }
    void Observe(double time, const mjModel *m, const mjData *d) {
        if (live_model_ != m) {
            // Capture the compiled scene before publishing state. Only the worker samples the private copy.
            std::shared_ptr<StaticScene> terrain;
            if (std::any_of(sources_.begin(), sources_.end(), [](const Source &s) { return s.grid.has_value(); }))
                terrain = std::make_shared<StaticScene>(m);
            std::lock_guard<std::mutex> lock(mutex_);
            terrain_ = std::move(terrain);
            for (auto &s : sources_) s.id = -1;
            live_model_ = m;
            observed_ = -1;
        }
        if (time >= observed_ && time - observed_ < .009999) return;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) return;
        observed_ = time;
        for (size_t k = 0; k < sources_.size(); ++k) {
            auto &s = sources_[k];
            if (s.id < 0) s.id = mj_name2id(m, mjOBJ_BODY, s.body.c_str());
            if (s.id < 0) throw std::runtime_error("unknown simulated observation body: " + s.body);
            auto &p = samples_[k];
            p.time = time;
            if (s.grid) {
                std::copy_n(d->xpos + 3 * s.id, 3, p.position.begin());
                const auto *r = d->xmat + 9 * s.id;
                p.yaw = std::atan2(r[3], r[0]);
            } else {
                mjtNum twist[6];
                mj_objectVelocity(m, d, mjOBJ_XBODY, s.id, twist, 1);
                std::copy_n(twist + 3, 3, p.velocity.begin());
            }
        }
        dirty_ = true;
        changed_.notify_one();
    }
    void Draw(mjvScene *scene) const {
        constexpr float color[] = {.2f, .75f, .52f, .52f};
        for (const auto &v : view_) {
            const auto surface = std::atomic_load(&v);
            if (!surface) continue;
            for (const auto &p : surface->cells) {
                if (scene->ngeom >= scene->maxgeom) return;
                auto &geom = scene->geoms[scene->ngeom++];
                mjv_initGeom(&geom, mjGEOM_BOX, surface->size.data(), p.data(), surface->rotation.data(), color);
                geom.category = mjCAT_DECOR;
            }
        }
    }
private:
    const mjModel *live_model_ = nullptr;
    std::shared_ptr<const StaticScene> terrain_;
    std::vector<Source> sources_;
    std::vector<Sample> samples_;
    std::vector<std::shared_ptr<Surface>> view_;
    std::mutex mutex_;
    std::condition_variable changed_;
    bool stop_ = false, dirty_ = false;
    double observed_ = -1;
    std::thread worker_;
};
SimTerrain::SimTerrain(const robot_base::YamlFile &yaml) : impl_(std::make_unique<Impl>(yaml)) {}
SimTerrain::~SimTerrain() = default;
void SimTerrain::Observe(double time, const void *model, const void *data) {
    impl_->Observe(time, static_cast<const mjModel *>(model), static_cast<const mjData *>(data));
}
void SimTerrain::Draw(void *scene) const { impl_->Draw(static_cast<mjvScene *>(scene)); }
}  // namespace perception::height_map
