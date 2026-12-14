#include "swarmsim/engine/simulation.hpp"
#include "swarmsim/ew/ew_environment.hpp"
#include "swarmsim/gnc/ekf_navigator.hpp"
#include "swarmsim/gnc/path_planner.hpp"
#include "swarmsim/physics/kinematics.hpp"

#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace swarmsim;

int g_passed = 0;
int g_failed = 0;

void require(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error(msg);
    }
}

void run_test(const std::string& name, void (*fn)()) {
    try {
        fn();
        ++g_passed;
        std::cout << "[PASS] " << name << '\n';
    } catch (const std::exception& ex) {
        ++g_failed;
        std::cout << "[FAIL] " << name << " -> " << ex.what() << '\n';
    }
}

void test_determinism() {
    SimulationEngine sim_a;
    SimulationEngine sim_b;
    sim_a.load_preset(ScenarioPreset::DefaultEwMission, 1337);
    sim_b.load_preset(ScenarioPreset::DefaultEwMission, 1337);

    for (int i = 0; i < 200; ++i) {
        sim_a.step();
        sim_b.step();
    }

    require(sim_a.uavs().size() == sim_b.uavs().size(), "UAV count mismatch");
    for (std::size_t i = 0; i < sim_a.uavs().size(); ++i) {
        const double diff = sim_a.uavs()[i].true_pos.distance_to(sim_b.uavs()[i].true_pos);
        require(diff < 1e-9, "Non-deterministic position divergence detected");
    }
    require(sim_a.metrics().completed_tasks == sim_b.metrics().completed_tasks,
            "Non-deterministic task completion mismatch");
}

void test_kinematics_constraints() {
    WorldConfig world;
    UavConfig cfg;
    Uav u;
    u.id = 1;
    u.state = UavState::Transit;
    u.true_pos = {200.0, 200.0};
    u.true_vel = {20.0, 0.0};
    u.true_heading_rad = 0.0;
    u.battery = 1.0;

    // Request an instantaneous 180-degree reversal; turn-rate constraint must limit heading delta
    KinematicsModel::step(u, {-50.0, 0.0}, cfg, world, 0.05);
    require(std::abs(u.true_heading_rad) <= cfg.max_turn_rate_rps * 0.05 + 1e-6,
            "Turn rate constraint violated");
    require(u.true_vel.norm() <= cfg.max_speed_mps + 1e-6,
            "Max speed constraint violated");
    require(u.battery < 1.0, "Battery should deplete during flight");
}

void test_rf_jamming_degrades_link() {
    const Vec2 a{300.0, 300.0};
    const Vec2 b{450.0, 300.0};
    std::vector<Jammer> jammers;

    const double clean_sinr = EwEnvironment::compute_rf_sinr_db(a, b, 360.0, jammers);
    const double clean_loss = EwEnvironment::packet_loss_from_sinr(clean_sinr);

    Jammer j;
    j.id = 1;
    j.type = JammerType::RfJammer;
    j.position = {440.0, 305.0};
    j.power_dbm = 52.0;
    j.radius_m = 200.0;
    j.active = true;
    jammers.push_back(j);

    const double jammed_sinr = EwEnvironment::compute_rf_sinr_db(a, b, 360.0, jammers);
    const double jammed_loss = EwEnvironment::packet_loss_from_sinr(jammed_sinr);

    require(clean_sinr > 10.0, "Clean RF link should have strong SINR");
    require(clean_loss < 0.1, "Clean RF link should have low packet loss");
    require(jammed_sinr < clean_sinr - 15.0, "RF jammer must strongly degrade SINR");
    require(jammed_loss > 0.7, "Severe RF jamming must cause high packet loss");
}

void test_ekf_gps_denied_and_spoof_gate() {
    DeterministicRng rng(99);
    EkfNavigator nav;
    Uav u;
    u.true_pos = {100.0, 100.0};
    u.true_vel = {15.0, 0.0};
    nav.init(u.true_pos, u.true_vel);

    Vec2 est_pos{};
    Vec2 est_vel{};
    double cov_clean = 0.0;
    bool denied = false;
    bool spoofed = false;

    // 1. Clean GPS convergence
    for (int i = 0; i < 40; ++i) {
        u.true_pos += u.true_vel * 0.05;
        const GpsMeasurement g = EwEnvironment::sample_gps(u.true_pos, {}, rng);
        nav.update(u, g, 0.05, rng, est_pos, est_vel, cov_clean, denied, spoofed);
    }
    require(!denied && !spoofed, "Clean GPS should not trigger denial or spoof flags");
    require(u.true_pos.distance_to(est_pos) < 8.0, "EKF error too high under clean GPS");

    // 2. GPS Spoofing injection -> Mahalanobis gate must detect and reject sudden offset
    Jammer spoofer;
    spoofer.id = 1;
    spoofer.type = JammerType::GpsSpoofer;
    spoofer.position = u.true_pos;
    spoofer.radius_m = 200.0;
    spoofer.spoof_offset = {90.0, -70.0};
    spoofer.active = true;

    u.true_pos += u.true_vel * 0.05;
    const GpsMeasurement g_spoof = EwEnvironment::sample_gps(u.true_pos, {spoofer}, rng);
    nav.update(u, g_spoof, 0.05, rng, est_pos, est_vel, cov_clean, denied, spoofed);

    require(spoofed, "EKF Mahalanobis gate failed to detect GPS spoofing jump");
    require(u.true_pos.distance_to(est_pos) < 15.0, "EKF was pulled onto spoofed coordinate");

    // 3. GPS Jammer denial -> covariance must grow during INS dead-reckoning
    Jammer gps_jam;
    gps_jam.id = 2;
    gps_jam.type = JammerType::GpsJammer;
    gps_jam.position = u.true_pos;
    gps_jam.radius_m = 300.0;
    gps_jam.active = true;

    double cov_denied = 0.0;
    for (int i = 0; i < 40; ++i) {
        u.true_pos += u.true_vel * 0.05;
        const GpsMeasurement g_jam = EwEnvironment::sample_gps(u.true_pos, {gps_jam}, rng);
        nav.update(u, g_jam, 0.05, rng, est_pos, est_vel, cov_denied, denied, spoofed);
    }
    require(denied, "GPS jammer must flag gps_denied");
    require(cov_denied > cov_clean * 1.5, "Covariance must grow in GPS-denied INS mode");
}

void test_astar_avoids_no_fly_zone() {
    WorldConfig world;
    PathPlanner planner(25.0);
    std::vector<NoFlyZone> nfz{{1, "SAM", {400.0, 400.0}, 90.0}};

    const Vec2 start{150.0, 400.0};
    const Vec2 goal{650.0, 400.0};
    const auto path = planner.plan(start, goal, world, nfz, {});

    require(path.size() >= 2, "Planner should produce multi-waypoint detour around NFZ");
    for (const auto& wp : path) {
        require(wp.distance_to(nfz[0].center) > nfz[0].radius,
                "Planned waypoint intruded inside No-Fly Zone");
    }
}

void test_swarm_failover_and_completion() {
    SimulationEngine sim;
    sim.load_preset(ScenarioPreset::DefaultEwMission, 42);

    // Run 60 ticks then simulate combat loss of 2 active UAVs
    for (int i = 0; i < 60; ++i) sim.step();
    require(sim.disable_uav(1), "Expected UAV 1 to be disabled");
    require(sim.disable_uav(3), "Expected UAV 3 to be disabled");

    // Continue mission for 1600 ticks (80s simulated time)
    for (int i = 0; i < 1600; ++i) sim.step();

    const auto& m = sim.metrics();
    require(m.lost_uavs == 2, "Expected exactly 2 lost UAVs");
    require(m.completed_tasks >= 8, "Swarm failed to recover and complete majority of tasks after UAV loss");
    require(m.collision_events == 0, "Zero collision requirement violated during failover mission");
}

void test_100_uav_realtime_budget() {
    SimulationEngine sim;
    sim.load_preset(ScenarioPreset::Stress100Uav, 7);

    double total_ms = 0.0;
    constexpr int kTicks = 120;
    for (int i = 0; i < kTicks; ++i) {
        sim.step();
        total_ms += sim.metrics().last_step_ms;
    }
    const double avg_ms = total_ms / static_cast<double>(kTicks);
    std::cout << "  -> 100-UAV Stress Avg Tick: " << avg_ms << " ms (budget: 50.0 ms)\n";
    require(avg_ms < 25.0, "100-UAV simulation exceeded real-time performance target");
}

} // namespace

int main() {
    std::cout << "=== SwarmSim-EW Verification & Validation Suite ===\n";
    run_test("V&V-001 Deterministic Replay Consistency", test_determinism);
    run_test("V&V-002 Kinematics Turn-Rate & Speed Limits", test_kinematics_constraints);
    run_test("V&V-003 RF Jamming SINR & Packet Loss Model", test_rf_jamming_degrades_link);
    run_test("V&V-004 EKF GPS-Denied INS & Spoofing Gate", test_ekf_gps_denied_and_spoof_gate);
    run_test("V&V-005 A* Threat & No-Fly Zone Avoidance", test_astar_avoids_no_fly_zone);
    run_test("V&V-006 Swarm Combat Failover & Zero Collisions", test_swarm_failover_and_completion);
    run_test("V&V-007 100-UAV Real-Time Performance Budget", test_100_uav_realtime_budget);

    std::cout << "Summary: " << g_passed << " passed, " << g_failed << " failed.\n";
    return g_failed == 0 ? 0 : 1;
}
