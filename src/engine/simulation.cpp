#include "swarmsim/engine/simulation.hpp"

#include "swarmsim/ew/ew_environment.hpp"
#include "swarmsim/gnc/collision_avoidance.hpp"
#include "swarmsim/physics/kinematics.hpp"
#include "swarmsim/swarm/task_allocator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace swarmsim {

SimulationEngine::SimulationEngine(const WorldConfig& world_cfg,
                                   const UavConfig& uav_cfg)
    : world_cfg_(world_cfg), uav_cfg_(uav_cfg), rng_(world_cfg.seed) {
    load_preset(ScenarioPreset::DefaultEwMission, world_cfg.seed);
}

void SimulationEngine::load_preset(ScenarioPreset preset, std::uint64_t seed) {
    active_preset_ = preset;
    world_cfg_.seed = seed;
    rng_.reseed(seed);

    uavs_.clear();
    navigators_.clear();
    tasks_.clear();
    jammers_.clear();
    nfz_list_.clear();
    metrics_ = {};
    next_jammer_id_ = 1;
    next_task_id_ = 1;

    auto spawn_uav = [&](UavId id, const std::string& callsign, Vec2 pos) {
        Uav u;
        u.id = id;
        u.callsign = callsign;
        u.state = UavState::Idle;
        u.true_pos = pos;
        u.est_pos = pos;
        u.home_pos = pos;
        u.true_heading_rad = 0.0;
        u.battery = 1.0;
        uavs_.push_back(u);

        EkfNavigator nav;
        nav.init(pos, {0.0, 0.0});
        navigators_.push_back(nav);
    };

    if (preset == ScenarioPreset::DefaultEwMission) {
        // 8 autonomous UAVs launching from western tactical airbase
        for (UavId i = 1; i <= 8; ++i) {
            const double row = static_cast<double>((i - 1) % 4);
            const double col = static_cast<double>((i - 1) / 4);
            char cs[16];
            std::snprintf(cs, sizeof(cs), "AKINCI-%02u", i);
            spawn_uav(i, cs, {70.0 + col * 55.0, 220.0 + row * 110.0});
        }

        // No-Fly Zones (SAM coverage / restricted terrain)
        nfz_list_.push_back({1, "SAM-ALPHA", {510.0, 290.0}, 78.0});
        nfz_list_.push_back({2, "SAM-BRAVO", {730.0, 540.0}, 68.0});

        // Electronic Warfare Jammers
        add_jammer(JammerType::RfJammer, {580.0, 420.0}, 190.0, 49.0);
        add_jammer(JammerType::GpsJammer, {870.0, 240.0}, 175.0, 50.0);
        add_jammer(JammerType::GpsSpoofer, {940.0, 560.0}, 160.0, 48.0);

        // ISR / Recon Targets distributed across contested airspace
        add_task({340.0, 150.0}, 2.0, 3.5);
        add_task({410.0, 620.0}, 2.5, 4.0);
        add_task({660.0, 180.0}, 3.5, 4.0);
        add_task({720.0, 370.0}, 4.5, 4.5);
        add_task({910.0, 230.0}, 5.0, 4.5); // Inside GPS Jammer!
        add_task({980.0, 530.0}, 4.0, 4.0); // Inside GPS Spoofer!
        add_task({1070.0, 340.0}, 3.0, 4.0);
        add_task({820.0, 690.0}, 2.5, 3.5);
        add_task({560.0, 690.0}, 2.0, 3.5);
        add_task({1090.0, 140.0}, 4.0, 4.0);
    } else if (preset == ScenarioPreset::GpsSpoofGauntlet) {
        for (UavId i = 1; i <= 6; ++i) {
            char cs[16];
            std::snprintf(cs, sizeof(cs), "KIZIL-%02u", i);
            spawn_uav(i, cs, {85.0, 150.0 + static_cast<double>(i - 1) * 100.0});
        }
        nfz_list_.push_back({1, "RESTRICTED-1", {560.0, 400.0}, 95.0});
        add_jammer(JammerType::GpsSpoofer, {420.0, 260.0}, 190.0, 50.0);
        add_jammer(JammerType::GpsSpoofer, {760.0, 520.0}, 210.0, 50.0);
        add_jammer(JammerType::GpsJammer, {820.0, 230.0}, 190.0, 50.0);
        add_jammer(JammerType::RfJammer, {580.0, 620.0}, 200.0, 50.0);

        add_task({460.0, 240.0}, 4.5, 4.0);
        add_task({800.0, 220.0}, 5.0, 4.5);
        add_task({780.0, 530.0}, 5.0, 4.5);
        add_task({1040.0, 380.0}, 4.0, 4.0);
        add_task({1020.0, 660.0}, 3.5, 4.0);
        add_task({980.0, 140.0}, 3.5, 4.0);
    } else {
        // Stress100Uav: 100 autonomous UAVs + 40 tasks + dense EW environment
        for (UavId i = 1; i <= 100; ++i) {
            const double gx = 60.0 + static_cast<double>((i - 1) % 10) * 35.0;
            const double gy = 70.0 + static_cast<double>((i - 1) / 10) * 68.0;
            char cs[16];
            std::snprintf(cs, sizeof(cs), "SWARM-%03u", i);
            spawn_uav(i, cs, {gx, gy});
        }
        nfz_list_.push_back({1, "SAM-NORTH", {620.0, 240.0}, 75.0});
        nfz_list_.push_back({2, "SAM-SOUTH", {620.0, 560.0}, 75.0});
        add_jammer(JammerType::RfJammer, {640.0, 400.0}, 210.0, 48.0);
        add_jammer(JammerType::GpsJammer, {900.0, 260.0}, 180.0, 48.0);
        add_jammer(JammerType::GpsSpoofer, {900.0, 560.0}, 180.0, 48.0);

        for (int t = 0; t < 40; ++t) {
            const double tx = rng_.uniform(460.0, 1130.0);
            const double ty = rng_.uniform(70.0, 730.0);
            add_task({tx, ty}, rng_.uniform(1.0, 5.0), 3.0);
        }
    }

    comm_network_.update(uavs_, uav_cfg_, jammers_, rng_);
    TaskAllocator::allocate(uavs_, tasks_, comm_network_, 0);
    update_metrics(0.0);
}

void SimulationEngine::reset() {
    load_preset(active_preset_, world_cfg_.seed);
}

JammerId SimulationEngine::add_jammer(JammerType type, Vec2 pos, double radius_m, double power_dbm) {
    constexpr std::size_t kMaxJammers = 32;
    if (jammers_.size() >= kMaxJammers) return 0;
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(radius_m)) return 0;

    Jammer j;
    j.id = next_jammer_id_++;
    j.type = type;
    j.position = {
        std::clamp(pos.x, 0.0, world_cfg_.width_m),
        std::clamp(pos.y, 0.0, world_cfg_.height_m)
    };
    j.radius_m = std::clamp(radius_m, 40.0, 420.0);
    j.power_dbm = std::clamp(power_dbm, 10.0, 70.0);
    j.active = true;
    char lbl[32];
    std::snprintf(lbl, sizeof(lbl), "%s-%u",
                  type == JammerType::RfJammer ? "RF-JAM" :
                  (type == JammerType::GpsJammer ? "GPS-JAM" : "SPOOF"),
                  j.id);
    j.label = lbl;
    jammers_.push_back(j);

    // Force gentle replan on next ticks so UAVs route around newly detected threat
    for (auto& u : uavs_) {
        if (u.state == UavState::Transit) {
            u.planned_path.clear();
        }
    }
    return j.id;
}

bool SimulationEngine::remove_jammer(JammerId id) {
    const auto it = std::remove_if(jammers_.begin(), jammers_.end(),
                                   [id](const Jammer& j) { return j.id == id; });
    if (it == jammers_.end()) return false;
    jammers_.erase(it, jammers_.end());
    return true;
}

bool SimulationEngine::toggle_jammer(JammerId id) {
    for (auto& j : jammers_) {
        if (j.id == id) {
            j.active = !j.active;
            return true;
        }
    }
    return false;
}

bool SimulationEngine::disable_uav(UavId id) {
    for (auto& u : uavs_) {
        if (u.id == id && u.state != UavState::Lost) {
            u.state = UavState::Lost;
            u.true_vel = {0.0, 0.0};
            return true;
        }
    }
    return false;
}

TaskId SimulationEngine::add_task(Vec2 pos, double priority, double loiter_s) {
    constexpr std::size_t kMaxTasks = 100;
    if (tasks_.size() >= kMaxTasks) return kNoTask;
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(priority)) return kNoTask;

    Task t;
    t.id = next_task_id_++;
    char lbl[24];
    std::snprintf(lbl, sizeof(lbl), "TGT-%02u", t.id);
    t.label = lbl;
    t.position = {
        std::clamp(pos.x, 15.0, world_cfg_.width_m - 15.0),
        std::clamp(pos.y, 15.0, world_cfg_.height_m - 15.0)
    };
    t.priority = std::clamp(priority, 1.0, 5.0);
    t.required_loiter_s = std::clamp(loiter_s, 1.0, 20.0);
    t.status = TaskStatus::Unassigned;
    tasks_.push_back(t);
    return t.id;
}

bool SimulationEngine::enable_blackbox(const std::string& filepath) {
    return blackbox_.open(filepath);
}

void SimulationEngine::replan_uav_path(Uav& uav, const Vec2& goal) {
    if (uavs_.size() > 30) {
        // High-density swarm fast path: direct waypoint + reactive obstacle avoidance
        uav.planned_path = {goal};
    } else {
        uav.planned_path = path_planner_.plan(uav.est_pos, goal, world_cfg_, nfz_list_, jammers_);
    }
    uav.path_index = 0;
}

void SimulationEngine::step() {
    const auto t0 = std::chrono::steady_clock::now();

    ++metrics_.tick;
    metrics_.sim_time_s = static_cast<double>(metrics_.tick) * world_cfg_.dt_s;

    // 1. Update RF Mesh Topology under Electronic Warfare
    comm_network_.update(uavs_, uav_cfg_, jammers_, rng_);

    // 2. Run Decentralized Swarm Task Allocation every 5 ticks (4 Hz)
    if (metrics_.tick % 5 == 0) {
        TaskAllocator::allocate(uavs_, tasks_, comm_network_, metrics_.tick);
    }

    // 3. Onboard Sensors + EKF Navigation + Guidance + Collision Avoidance
    std::vector<Vec2> commanded_vels(uavs_.size(), {0.0, 0.0});

    for (std::size_t i = 0; i < uavs_.size(); ++i) {
        Uav& u = uavs_[i];
        if (u.state == UavState::Lost) continue;

        u.rf_snr_db = EwEnvironment::local_rf_quality_db(u.true_pos, jammers_);

        // Sample GPS under EW and update EKF + Spoofing detector
        const GpsMeasurement gps = EwEnvironment::sample_gps(u.true_pos, jammers_, rng_);
        navigators_[i].update(u, gps, world_cfg_.dt_s, rng_,
                              u.est_pos, u.est_vel, u.est_cov_trace,
                              u.gps_denied, u.gps_spoof_detected);

        // Low-battery Return-To-Base (RTB) failsafe
        if (u.battery < 0.16 && u.state != UavState::ReturnToBase) {
            u.state = UavState::ReturnToBase;
            u.assigned_task = kNoTask;
            replan_uav_path(u, u.home_pos);
        }

        // Determine guidance target
        Vec2 goal = u.home_pos;
        Task* active_task = nullptr;
        if (u.assigned_task != kNoTask) {
            for (auto& t : tasks_) {
                if (t.id == u.assigned_task && t.status != TaskStatus::Completed) {
                    active_task = &t;
                    goal = t.position;
                    break;
                }
            }
        }

        if (active_task == nullptr && u.state != UavState::ReturnToBase) {
            // Check if all tasks are completed -> Return to Base
            bool any_open = false;
            for (const auto& t : tasks_) {
                if (t.status != TaskStatus::Completed) {
                    any_open = true;
                    break;
                }
            }
            if (!any_open) {
                u.state = UavState::ReturnToBase;
                goal = u.home_pos;
            } else {
                u.state = UavState::Idle;
            }
        }

        Vec2 preferred_vel{0.0, 0.0};

        if (u.state == UavState::Transit || u.state == UavState::ReturnToBase) {
            if (u.planned_path.empty() || u.path_index >= u.planned_path.size()) {
                replan_uav_path(u, goal);
            }

            // Follow current waypoint using onboard estimated position (realistic GNC!)
            while (u.path_index + 1 < u.planned_path.size() &&
                   u.est_pos.distance_to(u.planned_path[u.path_index]) < 28.0) {
                ++u.path_index;
            }

            const Vec2 wp = (u.path_index < u.planned_path.size()) ? u.planned_path[u.path_index] : goal;
            const Vec2 to_wp = wp - u.est_pos;
            const double dist_wp = to_wp.norm();

            if (active_task != nullptr && u.true_pos.distance_to(active_task->position) < 34.0) {
                u.state = UavState::Loiter;
                active_task->status = TaskStatus::InProgress;
            } else if (u.state == UavState::ReturnToBase && u.true_pos.distance_to(u.home_pos) < 28.0) {
                u.state = UavState::Idle;
                preferred_vel = {0.0, 0.0};
            } else if (dist_wp > 1e-3) {
                const double speed = std::min(uav_cfg_.max_speed_mps, std::max(14.0, dist_wp * 0.9));
                preferred_vel = (to_wp / dist_wp) * speed;
            }
        } else if (u.state == UavState::Loiter && active_task != nullptr) {
            // Orbit around target while performing ISR loiter scan
            const Vec2 rel = u.est_pos - active_task->position;
            const double dist = rel.norm();
            const Vec2 radial = (dist > 1e-3) ? (rel / dist) : Vec2{1.0, 0.0};
            const Vec2 tangent{-radial.y, radial.x};
            const double orbit_r = 24.0;
            const double radial_corr = std::clamp((orbit_r - dist) * 0.6, -10.0, 10.0);
            preferred_vel = tangent * 15.0 + radial * radial_corr;

            // Task progresses only if UAV is physically within sensor footprint
            if (u.true_pos.distance_to(active_task->position) < 55.0) {
                active_task->status = TaskStatus::InProgress;
                active_task->progress_s += world_cfg_.dt_s;
                if (active_task->progress_s >= active_task->required_loiter_s) {
                    active_task->status = TaskStatus::Completed;
                    u.assigned_task = kNoTask;
                    u.state = UavState::Idle;
                    u.planned_path.clear();
                }
            } else {
                // Drifted outside footprint (e.g., severe INS drift) -> re-transit
                u.state = UavState::Transit;
                replan_uav_path(u, active_task->position);
            }
        } else {
            // Idle holding pattern near base
            const Vec2 to_home = u.home_pos - u.est_pos;
            if (to_home.norm() > 40.0) {
                preferred_vel = to_home.normalized() * 14.0;
            }
        }

        commanded_vels[i] = CollisionAvoidance::compute_safe_velocity(
            i, preferred_vel, uavs_, uav_cfg_, nfz_list_);
    }

    // 4. Advance Physical Kinematics
    for (std::size_t i = 0; i < uavs_.size(); ++i) {
        KinematicsModel::step(uavs_[i], commanded_vels[i], uav_cfg_, world_cfg_, world_cfg_.dt_s);
    }

    // 5. Safety Monitor: detect physical separation violations (< safety_radius_m)
    for (std::size_t i = 0; i < uavs_.size(); ++i) {
        if (uavs_[i].state == UavState::Lost) continue;
        for (std::size_t j = i + 1; j < uavs_.size(); ++j) {
            if (uavs_[j].state == UavState::Lost) continue;
            if (uavs_[i].true_pos.distance_to(uavs_[j].true_pos) < uav_cfg_.safety_radius_m * 0.65) {
                ++metrics_.collision_events;
            }
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    const double step_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    update_metrics(step_ms);

    if (blackbox_.is_open()) {
        blackbox_.write_frame(serialize_state_json());
    }
}

void SimulationEngine::update_metrics(double step_ms) {
    metrics_.last_step_ms = step_ms;
    metrics_.active_uavs = 0;
    metrics_.lost_uavs = 0;
    metrics_.gps_denied_uavs = 0;
    metrics_.spoof_alerts = 0;
    metrics_.avg_nav_error_m = 0.0;
    metrics_.max_nav_error_m = 0.0;

    double nav_err_sum = 0.0;
    for (const auto& u : uavs_) {
        if (u.state == UavState::Lost) {
            ++metrics_.lost_uavs;
            continue;
        }
        ++metrics_.active_uavs;
        if (u.gps_denied) ++metrics_.gps_denied_uavs;
        if (u.gps_spoof_detected) ++metrics_.spoof_alerts;
        const double err = u.true_pos.distance_to(u.est_pos);
        nav_err_sum += err;
        metrics_.max_nav_error_m = std::max(metrics_.max_nav_error_m, err);
    }
    if (metrics_.active_uavs > 0) {
        metrics_.avg_nav_error_m = nav_err_sum / static_cast<double>(metrics_.active_uavs);
    }

    metrics_.total_tasks = static_cast<std::uint32_t>(tasks_.size());
    metrics_.completed_tasks = 0;
    for (const auto& t : tasks_) {
        if (t.status == TaskStatus::Completed) ++metrics_.completed_tasks;
    }
    metrics_.active_comm_links = static_cast<std::uint32_t>(comm_network_.links().size());
}

const std::string& SimulationEngine::serialize_state_json() {
    json_.reset();
    json_.begin_object();

    json_.key("world");
    json_.begin_object();
    json_.key("w"); json_.double_val(world_cfg_.width_m, 1); json_.comma();
    json_.key("h"); json_.double_val(world_cfg_.height_m, 1); json_.comma();
    json_.key("dt"); json_.double_val(world_cfg_.dt_s, 3); json_.comma();
    json_.key("seed"); json_.uint_val(world_cfg_.seed);
    json_.end_object();
    json_.comma();

    json_.key("metrics");
    json_.begin_object();
    json_.key("tick"); json_.uint_val(metrics_.tick); json_.comma();
    json_.key("sim_time_s"); json_.double_val(metrics_.sim_time_s, 2); json_.comma();
    json_.key("step_ms"); json_.double_val(metrics_.last_step_ms, 3); json_.comma();
    json_.key("active_uavs"); json_.uint_val(metrics_.active_uavs); json_.comma();
    json_.key("lost_uavs"); json_.uint_val(metrics_.lost_uavs); json_.comma();
    json_.key("gps_denied"); json_.uint_val(metrics_.gps_denied_uavs); json_.comma();
    json_.key("spoof_alerts"); json_.uint_val(metrics_.spoof_alerts); json_.comma();
    json_.key("completed_tasks"); json_.uint_val(metrics_.completed_tasks); json_.comma();
    json_.key("total_tasks"); json_.uint_val(metrics_.total_tasks); json_.comma();
    json_.key("collisions"); json_.uint_val(metrics_.collision_events); json_.comma();
    json_.key("comm_links"); json_.uint_val(metrics_.active_comm_links); json_.comma();
    json_.key("avg_nav_err"); json_.double_val(metrics_.avg_nav_error_m, 2); json_.comma();
    json_.key("max_nav_err"); json_.double_val(metrics_.max_nav_error_m, 2);
    json_.end_object();
    json_.comma();

    // UAVs
    json_.key("uavs");
    json_.begin_array();
    for (std::size_t i = 0; i < uavs_.size(); ++i) {
        if (i > 0) json_.comma();
        const auto& u = uavs_[i];
        json_.begin_object();
        json_.key("id"); json_.uint_val(u.id); json_.comma();
        json_.key("cs"); json_.string_val(u.callsign); json_.comma();
        json_.key("st"); json_.string_val(to_string(u.state)); json_.comma();
        json_.key("x"); json_.double_val(u.true_pos.x, 1); json_.comma();
        json_.key("y"); json_.double_val(u.true_pos.y, 1); json_.comma();
        json_.key("ex"); json_.double_val(u.est_pos.x, 1); json_.comma();
        json_.key("ey"); json_.double_val(u.est_pos.y, 1); json_.comma();
        json_.key("hdg"); json_.double_val(u.true_heading_rad, 3); json_.comma();
        json_.key("cov"); json_.double_val(std::sqrt(std::max(u.est_cov_trace, 0.0)), 1); json_.comma();
        json_.key("bat"); json_.double_val(u.battery * 100.0, 1); json_.comma();
        json_.key("snr"); json_.double_val(u.rf_snr_db, 1); json_.comma();
        json_.key("gps_d"); json_.bool_val(u.gps_denied); json_.comma();
        json_.key("spoof"); json_.bool_val(u.gps_spoof_detected); json_.comma();
        json_.key("tid"); json_.int_val(u.assigned_task == kNoTask ? -1 : static_cast<std::int64_t>(u.assigned_task));
        json_.comma();
        json_.key("path");
        json_.begin_array();
        for (std::size_t p = u.path_index; p < u.planned_path.size(); ++p) {
            if (p > u.path_index) json_.comma();
            json_.begin_array();
            json_.double_val(u.planned_path[p].x, 0);
            json_.comma();
            json_.double_val(u.planned_path[p].y, 0);
            json_.end_array();
        }
        json_.end_array();
        json_.end_object();
    }
    json_.end_array();
    json_.comma();

    // Tasks
    json_.key("tasks");
    json_.begin_array();
    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        if (i > 0) json_.comma();
        const auto& t = tasks_[i];
        json_.begin_object();
        json_.key("id"); json_.uint_val(t.id); json_.comma();
        json_.key("lbl"); json_.string_val(t.label); json_.comma();
        json_.key("x"); json_.double_val(t.position.x, 1); json_.comma();
        json_.key("y"); json_.double_val(t.position.y, 1); json_.comma();
        json_.key("pri"); json_.double_val(t.priority, 1); json_.comma();
        json_.key("pct"); json_.double_val(std::min(100.0, (t.progress_s / std::max(t.required_loiter_s, 0.1)) * 100.0), 1); json_.comma();
        json_.key("st"); json_.string_val(to_string(t.status)); json_.comma();
        json_.key("uav"); json_.int_val(t.assigned_uav == kNoTask ? -1 : static_cast<std::int64_t>(t.assigned_uav));
        json_.end_object();
    }
    json_.end_array();
    json_.comma();

    // Jammers
    json_.key("jammers");
    json_.begin_array();
    for (std::size_t i = 0; i < jammers_.size(); ++i) {
        if (i > 0) json_.comma();
        const auto& j = jammers_[i];
        json_.begin_object();
        json_.key("id"); json_.uint_val(j.id); json_.comma();
        json_.key("lbl"); json_.string_val(j.label); json_.comma();
        json_.key("type"); json_.string_val(to_string(j.type)); json_.comma();
        json_.key("x"); json_.double_val(j.position.x, 1); json_.comma();
        json_.key("y"); json_.double_val(j.position.y, 1); json_.comma();
        json_.key("r"); json_.double_val(j.radius_m, 1); json_.comma();
        json_.key("pwr"); json_.double_val(j.power_dbm, 1); json_.comma();
        json_.key("on"); json_.bool_val(j.active);
        json_.end_object();
    }
    json_.end_array();
    json_.comma();

    // No-Fly Zones
    json_.key("nfz");
    json_.begin_array();
    for (std::size_t i = 0; i < nfz_list_.size(); ++i) {
        if (i > 0) json_.comma();
        const auto& z = nfz_list_[i];
        json_.begin_object();
        json_.key("id"); json_.uint_val(z.id); json_.comma();
        json_.key("lbl"); json_.string_val(z.label); json_.comma();
        json_.key("x"); json_.double_val(z.center.x, 1); json_.comma();
        json_.key("y"); json_.double_val(z.center.y, 1); json_.comma();
        json_.key("r"); json_.double_val(z.radius, 1);
        json_.end_object();
    }
    json_.end_array();
    json_.comma();

    // Active RF Links (capped cleanly in stress mode for UI readability)
    json_.key("links");
    json_.begin_array();
    const auto& links = comm_network_.links();
    const std::size_t max_links = std::min<std::size_t>(links.size(), 250);
    for (std::size_t i = 0; i < max_links; ++i) {
        if (i > 0) json_.comma();
        json_.begin_object();
        json_.key("a"); json_.uint_val(links[i].from); json_.comma();
        json_.key("b"); json_.uint_val(links[i].to); json_.comma();
        json_.key("snr"); json_.double_val(links[i].snr_db, 1);
        json_.end_object();
    }
    json_.end_array();

    json_.end_object();
    return json_.str();
}

} // namespace swarmsim
