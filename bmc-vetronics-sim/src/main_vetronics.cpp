#include "vetronics/vehicle_sim.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>

namespace {

struct SharedBridgeState {
    std::mutex mtx;
    std::queue<std::string> cmds;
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

} // namespace

int main(int argc, char** argv) {
    using namespace vetronics;

    std::string mode = "bridge";
    std::uint64_t ticks = 5000;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--benchmark") mode = "benchmark";
        else if (arg == "--bridge") mode = "bridge";
        else if (arg == "--ticks" && i + 1 < argc) ticks = parse_u64_safe(argv[++i], 5000, 1000000);
    }

    VehicleSimulator sim;

    if (mode == "benchmark") {
        sim.set_throttle(80.0);
        const auto t0 = std::chrono::steady_clock::now();
        double max_ms = 0.0;
        for (std::uint64_t i = 0; i < ticks; ++i) {
            sim.step();
            if (sim.last_step_ms() > max_ms) max_ms = sim.last_step_ms();
        }
        const auto t1 = std::chrono::steady_clock::now();
        const double total_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        const double sim_s = static_cast<double>(sim.sim_time_ms()) / 1000.0;

        std::cout << "=== VetronicsSim-J1939 Benchmark Report ===\n"
                  << "Ticks Simulated : " << ticks << " (" << sim_s << " s @ 50 Hz)\n"
                  << "Total Wall Time : " << total_ms << " ms\n"
                  << "Avg Tick Time   : " << (total_ms / static_cast<double>(std::max<std::uint64_t>(ticks, 1))) << " ms/tick\n"
                  << "Max Tick Time   : " << max_ms << " ms/tick\n"
                  << "Real-Time Ratio : " << ((sim_s * 1000.0) / std::max(total_ms, 0.001)) << "x\n"
                  << "CAN Frames Sent : " << sim.can_bus().total_frames() << "\n"
                  << "CAN Bus Load    : " << sim.can_bus().bus_load_pct() << " %\n"
                  << "Final Speed/Gear: " << sim.gateway().rx_ccvs.vehicle_speed_kmh
                  << " km/h (Gear " << static_cast<int>(sim.gateway().rx_etc2.current_gear) << ")\n";
        return 0;
    }

    // Heap-owned shared state eliminates use-after-scope if stdin reader detaches on exit
    auto shared = std::make_shared<SharedBridgeState>();
    std::thread reader([shared]() {
        std::string line;
        while (shared->running.load() && std::getline(std::cin, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty() || line.size() > 256) continue;
            std::lock_guard<std::mutex> lock(shared->mtx);
            if (shared->cmds.size() < SharedBridgeState::kMaxQueuedCommands) {
                shared->cmds.push(line);
            }
            if (line == "QUIT") {
                shared->running.store(false);
                break;
            }
        }
        shared->running.store(false);
    });

    bool paused = false;
    std::cout << sim.serialize_json() << '\n' << std::flush;

    while (shared->running.load()) {
        {
            std::lock_guard<std::mutex> lock(shared->mtx);
            while (!shared->cmds.empty()) {
                std::string full = shared->cmds.front();
                shared->cmds.pop();
                std::istringstream iss(full);
                std::string cmd;
                iss >> cmd;
                if (cmd == "PAUSE") paused = true;
                else if (cmd == "RESUME") paused = false;
                else if (cmd == "RESET") sim.reset();
                else if (cmd == "THROTTLE") {
                    double v = 0.0;
                    if (iss >> v && std::isfinite(v)) sim.set_throttle(v);
                } else if (cmd == "BRAKE") {
                    double v = 0.0;
                    if (iss >> v && std::isfinite(v)) sim.set_brake(v);
                } else if (cmd == "GRADE") {
                    double v = 0.0;
                    if (iss >> v && std::isfinite(v)) sim.set_grade(v);
                } else if (cmd == "FAULT") {
                    std::string name;
                    int on = 0;
                    if (iss >> name >> on) sim.set_fault(name, on != 0);
                } else if (cmd == "UDS") {
                    std::string rest;
                    std::getline(iss, rest);
                    sim.send_uds_hex(rest);
                } else if (cmd == "QUIT") {
                    shared->running.store(false);
                }
            }
        }

        if (!paused) {
            sim.step();
            sim.step();
        }

        std::cout << sim.serialize_json() << '\n' << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }

    if (reader.joinable()) reader.detach();
    return 0;
}
