#pragma once

#include "vetronics/can_frame.h"
#include "vetronics/j1939.h"
#include "vetronics/uds.h"
#include "vetronics/virtual_can_bus.hpp"

#include <cstdint>
#include <vector>

namespace vetronics {

enum class SafetyState : std::uint8_t {
    Normal = 0,
    LimpHome = 1,
    EmergencyStop = 2
};

inline const char* to_string(SafetyState s) {
    switch (s) {
        case SafetyState::Normal: return "NORMAL";
        case SafetyState::LimpHome: return "LIMP_HOME";
        case SafetyState::EmergencyStop: return "EMERGENCY_STOP";
    }
    return "UNKNOWN";
}

struct DriverInputs {
    double throttle_pct{0.0};  // 0..100 %
    double brake_pct{0.0};     // 0..100 %
    double road_grade_pct{0.0}; // -15..+25 % slope
};

struct FaultInjection {
    bool cooling_fan_failed{false};    // Triggers progressive coolant overheat (>108C -> Limp-Home)
    bool oil_pump_fault{false};        // Drops oil pressure (<110 kPa -> Critical Stop / Limp-Home)
    bool tcu_can_disconnected{false};  // Cuts TCU CAN TX -> triggers J1939 Heartbeat Watchdog timeout
    bool alternator_fault{false};      // Stops 24V charging -> drops battery voltage
    bool engine_fire_alarm{false};     // Engine bay thermal/fire alert -> Emergency Stop
};

// Node 1: BMC Powerpack ECU (1500 HP V12-class Armored Vehicle Diesel Engine Control Unit)
struct PowerpackEcu {
    double rpm{750.0};
    double torque_pct{10.0};
    double coolant_temp_c{82.0};
    double oil_temp_c{88.0};
    double oil_pressure_kpa{380.0};
    double coolant_level_pct{98.0};
    double vehicle_speed_kmh{0.0};
    SafetyState safety_state{SafetyState::Normal};
    bool tcu_comm_lost{false};

    void step(const DriverInputs& in,
              const FaultInjection& faults,
              int8_t current_gear,
              bool tcu_timeout,
              double dt_s,
              std::uint64_t tick,
              std::uint64_t ts_ms,
              VirtualCanBus& bus);
};

// Node 2: Automatic 6-Speed Armored Transmission Control Unit (TCU)
struct TransmissionTcu {
    int8_t selected_gear{1};
    int8_t current_gear{1};
    double shift_timer_s{0.0};

    void step(double engine_rpm,
              double vehicle_speed_kmh,
              double throttle_pct,
              bool limp_home,
              const FaultInjection& faults,
              double dt_s,
              std::uint64_t tick,
              std::uint64_t ts_ms,
              VirtualCanBus& bus);
};

// Node 3: 24V Tactical Power & Battery Management System (BMS)
struct TacticalBms {
    double battery_voltage_v{26.4};
    double alternator_v{27.8};
    double soc_pct{92.0};

    void step(double engine_rpm,
              const FaultInjection& faults,
              double dt_s,
              std::uint64_t tick,
              std::uint64_t ts_ms,
              VirtualCanBus& bus);
};

// Node 4: Vetronics Central Gateway / BCM (CAN RX monitor, Heartbeat Watchdog, ISO 14229 UDS Server)
struct VetronicsGateway {
    UdsServerState uds{};
    std::uint64_t last_tcu_rx_ms{0};
    bool tcu_heartbeat_timeout{false};

    // Decoded CAN bus tactical picture (strictly reconstructed from received J1939 frames!)
    J1939Eec1 rx_eec1{};
    J1939Et1 rx_et1{};
    J1939EflP1 rx_eflp1{};
    J1939Etc2 rx_etc2{};
    J1939Ccvs rx_ccvs{};
    J1939Vep1 rx_vep1{};
    J1939Dm1 last_dm1{};

    bool mil_lamp{false};
    bool amber_lamp{false};
    bool red_stop_lamp{false};

    void init();

    void process_bus_frames(const std::vector<VetCanFrame>& frames,
                            const FaultInjection& faults,
                            SafetyState ecu_safety,
                            std::uint64_t ts_ms,
                            VirtualCanBus& bus);

    [[nodiscard]] UdsLiveSnapshot live_snapshot(SafetyState safety) const;
};

} // namespace vetronics
