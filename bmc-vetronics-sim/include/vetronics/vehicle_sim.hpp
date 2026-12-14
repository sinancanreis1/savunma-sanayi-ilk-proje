#pragma once

#include "vetronics/ecu_nodes.hpp"
#include "vetronics/virtual_can_bus.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace vetronics {

struct UdsExchangeLog {
    std::uint64_t ts_ms{0};
    std::string req_hex;
    std::string resp_hex;
    std::string decoded;
};

class VehicleSimulator {
public:
    VehicleSimulator();

    void reset();
    void step();

    // Driver & Fault Controls
    void set_throttle(double pct);
    void set_brake(double pct);
    void set_grade(double pct);
    void set_fault(const std::string& name, bool active);

    // Executes a raw hex ISO 14229 UDS request (e.g. "22 F1 90" or "10 03")
    UdsExchangeLog send_uds_hex(const std::string& hex_req);

    // Helper for automated security unlock (returns key hex for demo/tester convenience)
    std::string compute_key_hex_for_seed(std::uint16_t seed) const;

    // Accessors
    [[nodiscard]] const PowerpackEcu& ecu() const { return ecu_; }
    [[nodiscard]] const TransmissionTcu& tcu() const { return tcu_; }
    [[nodiscard]] const TacticalBms& bms() const { return bms_; }
    [[nodiscard]] const VetronicsGateway& gateway() const { return gateway_; }
    [[nodiscard]] const VirtualCanBus& can_bus() const { return bus_; }
    [[nodiscard]] const DriverInputs& inputs() const { return inputs_; }
    [[nodiscard]] const FaultInjection& faults() const { return faults_; }
    [[nodiscard]] std::uint64_t tick() const { return tick_; }
    [[nodiscard]] std::uint64_t sim_time_ms() const { return tick_ * kStepMs; }
    [[nodiscard]] double last_step_ms() const { return last_step_ms_; }

    // Compact JSON snapshot for live Vetronics C2 UI
    [[nodiscard]] std::string serialize_json() const;

    static constexpr std::uint64_t kStepMs = 20ULL; // 50 Hz deterministic automotive loop
    static constexpr double kStepSec = 0.02;

private:
    VirtualCanBus bus_{500000U, 36U};
    PowerpackEcu ecu_{};
    TransmissionTcu tcu_{};
    TacticalBms bms_{};
    VetronicsGateway gateway_{};
    DriverInputs inputs_{};
    FaultInjection faults_{};
    std::vector<UdsExchangeLog> uds_log_;
    std::uint64_t tick_{0};
    double last_step_ms_{0.0};
};

} // namespace vetronics
