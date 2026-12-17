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
#include <deque>
#include <future>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace perception::height_map {
namespace {
struct Source {
    std::string anchor, endpoint, frame;
    double period;
    std::optional<Geometry> grid;
    int id = -1;
    std::string regions_endpoint;
    bool site = false;
};
struct Sample {
    double time = -1;
    std::array<double, 3> position{}, velocity{};
    double yaw = 0;
};
struct Surface {
    FrameStamp stamp;
    std::array<mjtNum, 3> size;
    std::array<mjtNum, 9> rotation;
    std::vector<std::array<mjtNum, 3>> cells;
};
struct View {
    std::shared_ptr<const Surface> surface;
    std::array<int, 8> bounds{};
    bool has_regions = false;
};

// Bounds index the exact map used for inference, not the most recent robot pose.
class RegionReader {
public:
    RegionReader(void *ctx, const std::string &endpoint) : socket_(zmq_socket(ctx, ZMQ_PULL), zmq_close) {
        const int one = 1;
        const int64_t limit = 1024;
        if (!socket_ || zmq_setsockopt(socket_.get(), ZMQ_CONFLATE, &one, sizeof(one)) ||
            zmq_setsockopt(socket_.get(), ZMQ_MAXMSGSIZE, &limit, sizeof(limit)) ||
            zmq_bind(socket_.get(), endpoint.c_str())) throw std::runtime_error("cannot bind simulation region input");
    }
    std::shared_ptr<View> Update(const std::shared_ptr<Surface> &surface, const Geometry &g) {
        history_.push_back(surface);
        if (history_.size() > 16) history_.pop_front();
        unsigned char raw[1024];
        const int n = zmq_recv(socket_.get(), raw, sizeof(raw), ZMQ_DONTWAIT);
        if (n > 0 && size_t(n) <= sizeof(raw)) {
            try {
                auto frame = DecodeFrame(raw, n, 8, [](const auto &h) {
                    if (h.at("profile") != "grid-regions-v1") throw std::invalid_argument("invalid region profile");
                });
                for (const auto &sample : history_) {
                    if (sample->stamp.session != frame.session || sample->stamp.sequence != frame.sequence) continue;
                    std::array<int, 8> bounds;
                    for (size_t i = 0; i < bounds.size(); ++i) {
                        const float v = frame.values[i];
                        if (!std::isfinite(v) || v != std::floor(v) || v < 0 || v >= (i%2 ? g.cols : g.rows))
                            throw std::invalid_argument("invalid region index");
                        bounds[i] = static_cast<int>(v);
                    }
                    for (int i : {0, 4})
                        if (bounds[i] > bounds[i+2] || bounds[i+1] > bounds[i+3])
                            throw std::invalid_argument("invalid region bounds");
                    selected_ = std::make_shared<View>(View{sample, bounds, true});
                    break;
                }
            } catch (const std::exception &) { /* Malformed viewer data must not affect policy inputs. */ }
        }
        if (selected_ && surface->stamp.session == selected_->surface->stamp.session &&
            surface->stamp.time - selected_->surface->stamp.time <= .2) return selected_;
        return std::make_shared<View>(View{surface});
    }
private:
    std::unique_ptr<void, decltype(&zmq_close)> socket_;
    std::deque<std::shared_ptr<Surface>> history_;
    std::shared_ptr<View> selected_;
};

void DrawRegions(mjvScene *scene, const View &view, const Geometry &grid) {
    const auto &surface = *view.surface;
    const auto &b = view.bounds;
    for (int i : {0, 4}) {
        double z = -std::numeric_limits<double>::infinity();
        for (int row = b[i]; row <= b[i+2]; ++row)
            for (int col = b[i+1]; col <= b[i+3]; ++col)
                z = std::max(z, surface.cells[row*grid.cols+col][2]);
        if (!std::isfinite(z)) continue;
        const auto &origin = surface.cells.front();
        const auto &r = surface.rotation;
        const auto corner = [&](double row, double col) -> std::array<mjtNum, 3> {
            return {origin[0] + grid.resolution_m*(r[0]*row + r[1]*col),
                origin[1] + grid.resolution_m*(r[3]*row + r[4]*col), z + .021};
        };
        const auto a = corner(b[i]-.5, b[i+1]-.5), d = corner(b[i]-.5, b[i+3]+.5);
        const auto b1 = corner(b[i+2]+.5, b[i+1]-.5), c = corner(b[i+2]+.5, b[i+3]+.5);
        const std::array<std::array<mjtNum, 3>, 4> points{a, b1, c, d};
        const float color[] = {1.f, i == 0 ? .20f : .61f, i == 0 ? .55f : .13f, 1.f};
        for (size_t j = 0; j < points.size() && scene->ngeom < scene->maxgeom; ++j) {
            auto &edge = scene->geoms[scene->ngeom++];
            mjv_initGeom(&edge, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, color);
            mjv_connector(&edge, mjGEOM_CAPSULE, .008, points[j].data(), points[(j+1)%4].data());
            edge.category = mjCAT_DECOR;
        }
    }
}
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
        Surface surface{static_cast<const FrameStamp &>(*f), {half, half, .003}, {c, -s, 0, s, c, 0, 0, 0, 1}, {}};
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
                surface.cells.push_back({start[0], start[1], start[2] + f->values.back() + .009});
            }
        }
        return surface;
    }
};
}  // namespace

class SimTerrain::Impl {
public:
    explicit Impl(const robot_base::YamlFile &yaml) {
        for (bool grid : {false, true}) {
            auto list = yaml.Read<std::vector<std::string>>(grid ? "simulation.mujoco.height_maps" :
                "simulation.mujoco.body_velocities").value_or(std::vector<std::string>{});
            for (const auto &key : list) {
                auto hz = yaml.Read<double>(key + ".sim_fps").value();
                if (!std::isfinite(hz) || hz <= 0 || hz > (grid ? 100 : 1000) ||
                    yaml.Read<std::string>(key + ".type").value() != (grid ? "height_map" : "body_linear_velocity"))
                    throw std::invalid_argument("invalid simulated observation: " + key);
                const bool site = yaml.Contains(key + ".sim_site");
                if (site == yaml.Contains(key + ".sim_body"))
                    throw std::invalid_argument("select one simulated observation body or site: " + key);
                Source src{yaml.Read<std::string>(key + (site ? ".sim_site" : ".sim_body")).value(),
                    yaml.Read<std::string>(key + ".sim_endpoint").value(), yaml.Read<std::string>(key + ".frame_id").value(),
                    1 / hz, std::nullopt, -1, {}, site};
                capture_period_ = std::min(capture_period_, src.period);
                if (grid) {
                    if (yaml.Read<bool>("simulation.mujoco.viewer").value_or(false))
                        src.regions_endpoint = yaml.Read<std::string>(key + ".sim_regions_endpoint").value_or("");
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
                std::vector<std::unique_ptr<RegionReader>> regions;
                for (const auto &s : sources_) {
                    regions.emplace_back();
                    if (s.regions_endpoint.empty()) continue;
                    try {
                        regions.back() = std::make_unique<RegionReader>(ctx.get(), s.regions_endpoint);
                    } catch (const std::runtime_error &e) {
                        std::cerr << "MuJoCo foothold overlay disabled: " << e.what() << '\n';
                    }
                }
                std::vector<uint64_t> seq(pubs.size());
                std::vector<double> last(pubs.size(), -1);
                std::vector<Sample> samples(pubs.size());
                auto new_session = [] { return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()); };
                auto session = new_session();
                double previous = -1;
                started.set_value();
                while (true) {
                    std::shared_ptr<const StaticScene> terrain;
                    bool scene_changed;
                    {
                        std::unique_lock<std::mutex> lock(mutex_);
                        changed_.wait(lock, [this] { return stop_ || dirty_; });
                        if (stop_) break;
                        terrain = terrain_;
                        scene_changed = std::exchange(scene_changed_, false);
                        samples = samples_;
                        dirty_ = false;
                    }
                    if (scene_changed || (!samples.empty() && samples.front().time < previous)) {
                        session = new_session();
                        std::fill(last.begin(), last.end(), -1);
                    }
                    if (!samples.empty()) previous = samples.front().time;
                    for (size_t k = 0; k < pubs.size(); ++k) {
                        const auto &p = samples[k];
                        const auto &src = sources_[k];
                        if (!pubs[k]->HasSubscribers()) {
                            if (src.grid) std::atomic_store(&view_[k], std::shared_ptr<View>{});
                            continue;
                        }
                        if (p.time < 0 || p.time - last[k] < src.period - 1e-9) continue;
                        last[k] = p.time;
                        Frame f{{p.time, ++seq[k], session, "sim"}, {}};
                        if (src.grid) {
                            if (!terrain) continue;
                            auto surface = std::make_shared<Surface>(terrain->Read(*src.grid, p, &f));
                            pubs[k]->Send(Encode(f, *src.grid));
                            auto view = regions[k] ? regions[k]->Update(surface, *src.grid) :
                                std::make_shared<View>(View{surface});
                            std::atomic_store(&view_[k], std::move(view));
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
    std::function<void()> Prepare(const mjModel *m) {
        std::shared_ptr<const StaticScene> terrain;
        if (std::any_of(sources_.begin(), sources_.end(), [](const Source &s) { return s.grid.has_value(); }))
            terrain = std::make_shared<StaticScene>(m);
        return [this, terrain = std::move(terrain)]() mutable {
            // The loader retires the old copy with the old scene, off the physics thread.
            std::lock_guard<std::mutex> lock(mutex_);
            terrain_.swap(terrain);
            dirty_ = false;
            scene_changed_ = true;
            for (auto &s : sources_) s.id = -1;
            observed_ = -1;
        };
    }
    void Observe(double time, const mjModel *m, const mjData *d) {
        if (time >= observed_ && time - observed_ < capture_period_ - 1e-9) return;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) return;
        observed_ = time;
        for (size_t k = 0; k < sources_.size(); ++k) {
            auto &s = sources_[k];
            if (s.id < 0) s.id = mj_name2id(m, s.site ? mjOBJ_SITE : mjOBJ_BODY, s.anchor.c_str());
            if (s.id < 0) throw std::runtime_error("unknown simulated observation anchor: " + s.anchor);
            auto &p = samples_[k];
            p.time = time;
            if (s.grid) {
                std::copy_n((s.site ? d->site_xpos : d->xpos) + 3 * s.id, 3, p.position.begin());
                const auto *r = (s.site ? d->site_xmat : d->xmat) + 9 * s.id;
                // Heading is the twist around world Z, independent of pitch and roll.
                p.yaw = std::atan2(r[3] - r[1], r[0] + r[4]);
            } else {
                mjtNum twist[6];
                mj_objectVelocity(m, d, s.site ? mjOBJ_SITE : mjOBJ_XBODY, s.id, twist, 1);
                std::copy_n(twist + 3, 3, p.velocity.begin());
            }
        }
        dirty_ = true;
        changed_.notify_one();
    }
    void Draw(mjvScene *scene) const {
        constexpr float color[] = {.2f, .75f, .52f, .52f};
        for (size_t k = 0; k < view_.size(); ++k) {
            const auto view = std::atomic_load(&view_[k]);
            if (!view) continue;
            if (view->has_regions) DrawRegions(scene, *view, *sources_[k].grid);
            const auto &surface = view->surface;
            for (const auto &p : surface->cells) {
                if (!std::isfinite(p[2])) continue;
                if (scene->ngeom >= scene->maxgeom) return;
                auto &geom = scene->geoms[scene->ngeom++];
                mjv_initGeom(&geom, mjGEOM_BOX, surface->size.data(), p.data(), surface->rotation.data(), color);
                geom.category = mjCAT_DECOR;
            }
        }
    }
private:
    std::shared_ptr<const StaticScene> terrain_;
    std::vector<Source> sources_;
    std::vector<Sample> samples_;
    std::vector<std::shared_ptr<View>> view_;
    std::mutex mutex_;
    std::condition_variable changed_;
    bool stop_ = false, dirty_ = false, scene_changed_ = false;
    double observed_ = -1, capture_period_ = 1;
    std::thread worker_;
};
SimTerrain::SimTerrain(const robot_base::YamlFile &yaml) : impl_(std::make_unique<Impl>(yaml)) {}
SimTerrain::~SimTerrain() = default;
std::function<void()> SimTerrain::Prepare(const void *model) {
    return impl_->Prepare(static_cast<const mjModel *>(model));
}
void SimTerrain::Observe(double time, const void *model, const void *data) {
    impl_->Observe(time, static_cast<const mjModel *>(model), static_cast<const mjData *>(data));
}
void SimTerrain::Draw(void *scene) const { impl_->Draw(static_cast<mjvScene *>(scene)); }
}  // namespace perception::height_map
