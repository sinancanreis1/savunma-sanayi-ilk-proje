#include "swarmsim/engine/simulation.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>

namespace {

using namespace swarmsim;

struct SharedCmdState {
    std::mutex mtx;
    std::queue<std::string> queue;
    std::atomic<bool> running{true};
    static constexpr std::size_t kMaxQueuedCommands = 128;
};

std::uint64_t parse_u64_safe(const char* str, std::uint64_t fallback, std::uint64_t max_val) {
    try {
        std::size_t idx = 0;
        const std::string s(str);
        const std::uint64_t v = std::stoull(s, &idx, 10);
        if (idx != s.size()) return fallback;
        return std::min(v, max_val);
    } catch (...) {
        return fallback;
    }
}

void print_usage() {
    std::cout
        << "SwarmSim-EW — C++20 Autonomous UAV Swarm & Electronic Warfare Engine\n"
        << "Usage:\n"
        << "  swarmsim_engine --bridge [--preset default|spoof|stress] [--seed 42]\n"
        << "  swarmsim_engine --benchmark [--ticks 1000] [--preset stress]\n"
        << "  swarmsim_engine --headless [--ticks 1200] [--preset default] [--blackbox out.jsonl]\n";
}

ScenarioPreset parse_preset(const std::string& name) {
    if (name == "spoof") return ScenarioPreset::GpsSpoofGauntlet;
    if (name == "stress") return ScenarioPreset::Stress100Uav;
    return ScenarioPreset::DefaultEwMission;
}

} // namespace

int main(int argc, char** argv) {
    std::string mode = "bridge";
    std::string preset_name = "default";
    std::string blackbox_path;
    std::uint64_t seed = 42;
    std::uint64_t ticks = 1000;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--bridge") mode = "bridge";
        else if (arg == "--benchmark") mode = "benchmark";
        else if (arg == "--headless") mode = "headless";
        else if (arg == "--preset" && i + 1 < argc) preset_name = argv[++i];
        else if (arg == "--seed" && i + 1 < argc) seed = parse_u64_safe(argv[++i], 42, UINT64_MAX);
        else if (arg == "--ticks" && i + 1 < argc) ticks = parse_u64_safe(argv[++i], 1000, 1000000);
        else if (arg == "--blackbox" && i + 1 < argc) blackbox_path = argv[++i];
        else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        }
    }

    SimulationEngine engine;
    engine.load_preset(parse_preset(preset_name), seed);
    if (!blackbox_path.empty()) {
        engine.enable_blackbox(blackbox_path);
    }

    if (mode == "benchmark" || mode == "headless") {
        const auto start = std::chrono::steady_clock::now();
        double max_step_ms = 0.0;
        for (std::uint64_t t = 0; t < ticks; ++t) {
            engine.step();
            if (engine.metrics().last_step_ms > max_step_ms) {
                max_step_ms = engine.metrics().last_step_ms;
            }
        }
        const auto end = std::chrono::steady_clock::now();
        const double total_ms = std::chrono::duration<double, std::milli>(end - start).count();
        const auto& m = engine.metrics();

        std::cout << "=== SwarmSim-EW " << (mode == "benchmark" ? "Benchmark" : "Headless") << " Report ===\n"
                  << "Preset          : " << preset_name << " (seed=" << seed << ")\n"
                  << "Ticks Simulated : " << ticks << " (" << m.sim_time_s << " s sim time)\n"
                  << "Total Wall Time : " << total_ms << " ms\n"
                  << "Avg Tick Time   : " << (total_ms / static_cast<double>(std::max<std::uint64_t>(ticks, 1))) << " ms/tick\n"
                  << "Max Tick Time   : " << max_step_ms << " ms/tick\n"
                  << "Real-Time Ratio : " << ((m.sim_time_s * 1000.0) / std::max(total_ms, 0.001)) << "x\n"
                  << "UAVs Active/Lost: " << m.active_uavs << " / " << m.lost_uavs << "\n"
                  << "Tasks Completed : " << m.completed_tasks << " / " << m.total_tasks << "\n"
                  << "Collisions      : " << m.collision_events << "\n"
                  << "Avg/Max Nav Err : " << m.avg_nav_error_m << " m / " << m.max_nav_error_m << " m\n";
        return 0;
    }

    // Heap-owned shared state eliminates use-after-scope if stdin reader detaches on exit
    auto shared = std::make_shared<SharedCmdState>();

    std::thread reader([shared]() {
        std::string line;
        while (shared->running.load() && std::getline(std::cin, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty() || line.size() > 256) continue;
            std::lock_guard<std::mutex> lock(shared->mtx);
            if (shared->queue.size() < SharedCmdState::kMaxQueuedCommands) {
                shared->queue.push(line);
            }
            if (line == "QUIT") {
                shared->running.store(false);
                break;
            }
        }
        shared->running.store(false);
    });

    bool paused = false;
    int speed_mult = 1;

    std::cout << engine.serialize_state_json() << '\n' << std::flush;

    while (shared->running.load()) {
        {
            std::lock_guard<std::mutex> lock(shared->mtx);
            while (!shared->queue.empty()) {
                std::istringstream iss(shared->queue.front());
                shared->queue.pop();
                std::string cmd;
                iss >> cmd;
                if (cmd == "PAUSE") paused = true;
                else if (cmd == "RESUME") paused = false;
                else if (cmd == "RESET") engine.reset();
                else if (cmd == "SPEED") {
                    int s = 1;
                    if (iss >> s) speed_mult = std::clamp(s, 1, 8);
                } else if (cmd == "PRESET") {
                    std::string p;
                    if (iss >> p) engine.load_preset(parse_preset(p), seed);
                } else if (cmd == "ADD_JAMMER") {
                    std::string type_s;
                    double x = 0, y = 0, r = 180;
                    if (iss >> type_s >> x >> y >> r &&
                        std::isfinite(x) && std::isfinite(y) && std::isfinite(r)) {
                        JammerType jt = JammerType::RfJammer;
                        if (type_s == "GPS") jt = JammerType::GpsJammer;
                        else if (type_s == "SPOOF") jt = JammerType::GpsSpoofer;
                        engine.add_jammer(jt, {x, y}, r);
                    }
                } else if (cmd == "TOGGLE_JAMMER") {
                    JammerId id = 0;
                    if (iss >> id) engine.toggle_jammer(id);
                } else if (cmd == "REMOVE_JAMMER") {
                    JammerId id = 0;
                    if (iss >> id) engine.remove_jammer(id);
                } else if (cmd == "KILL_UAV") {
                    UavId id = 0;
                    if (iss >> id) engine.disable_uav(id);
                } else if (cmd == "ADD_TASK") {
                    double x = 0, y = 0, pri = 3.0;
                    if (iss >> x >> y && std::isfinite(x) && std::isfinite(y)) {
                        double p = 3.0;
                        if (iss >> p && std::isfinite(p)) pri = p;
                        engine.add_task({x, y}, pri, 4.0);
                    }
                } else if (cmd == "QUIT") {
                    shared->running.store(false);
                }
            }
        }

        if (!paused) {
            for (int k = 0; k < speed_mult; ++k) {
                engine.step();
            }
        }

        std::cout << engine.serialize_state_json() << '\n' << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (reader.joinable()) reader.detach();
    return 0;
}
