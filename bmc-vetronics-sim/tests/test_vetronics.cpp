#include "vetronics/j1939.h"
#include "vetronics/uds.h"
#include "vetronics/vehicle_sim.hpp"
#include "vetronics/virtual_can_bus.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

using namespace vetronics;

int g_passed = 0;
int g_failed = 0;

void require(bool cond, const std::string& msg) {
    if (!cond) throw std::runtime_error(msg);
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

void test_j1939_bit_level_encode_decode() {
    // EEC1 (PGN 61444): 1850.5 RPM, 78% actual torque
    J1939Eec1 in_eec{1850.5, 78, 85};
    VetCanFrame f{};
    require(j1939_encode_eec1(&in_eec, 1000, &f), "EEC1 encode failed");
    require(f.id == 0x0CF00400U, "EEC1 29-bit CAN ID mismatch (expected 0x0CF00400)");
    require(vet_j1939_get_pgn(f.id) == J1939_PGN_EEC1, "PGN extraction mismatch");

    J1939Eec1 out_eec{};
    require(j1939_decode_eec1(&f, &out_eec), "EEC1 decode failed");
    require(std::abs(out_eec.engine_rpm - 1850.5) < 0.2, "RPM scaling accuracy failed");
    require(out_eec.actual_torque_pct == 78, "Torque offset decoding failed");

    // ET1 (PGN 65262): Coolant 112 C, Oil 119.5 C
    J1939Et1 in_et{112.0, 119.5};
    require(j1939_encode_et1(&in_et, 1000, &f), "ET1 encode failed");
    J1939Et1 out_et{};
    require(j1939_decode_et1(&f, &out_et), "ET1 decode failed");
    require(std::abs(out_et.coolant_temp_c - 112.0) < 0.5, "Coolant temp decode mismatch");
    require(std::abs(out_et.oil_temp_c - 119.5) < 0.1, "Oil temp decode mismatch");

    // DM1 (PGN 65226): 19-bit SPN + 5-bit FMI packing
    J1939Dm1 in_dm{true, true, false, J1939_SPN_FIRE_SENSOR, J1939_FMI_SPECIAL_CONDITION, 3};
    require(j1939_encode_dm1(&in_dm, J1939_SA_BCM_CHASSIS, 2000, &f), "DM1 encode failed");
    J1939Dm1 out_dm{};
    require(j1939_decode_dm1(&f, &out_dm), "DM1 decode failed");
    require(out_dm.spn == J1939_SPN_FIRE_SENSOR, "DM1 19-bit SPN mismatch");
    require(out_dm.fmi == J1939_FMI_SPECIAL_CONDITION, "DM1 FMI mismatch");
    require(out_dm.red_stop_lamp && out_dm.mil_lamp, "DM1 lamp bits mismatch");
}

void test_can_bus_id_arbitration() {
    VirtualCanBus bus;
    VetCanFrame low_prio{};
    low_prio.id = 0x18FEEE00U; // Priority 6 (ET1)
    low_prio.dlc = 8;

    VetCanFrame high_prio{};
    high_prio.id = 0x0CF00400U; // Priority 3 (EEC1)
    high_prio.dlc = 8;

    bus.transmit(low_prio);
    bus.transmit(high_prio);

    const auto delivered = bus.arbitrate_and_deliver(0.02);
    require(delivered.size() == 2, "Expected 2 arbitrated frames");
    require(delivered[0].id == high_prio.id, "Lowest CAN ID must win bus arbitration first");
}

void test_uds_security_and_dtc_flow() {
    VehicleSimulator sim;
    for (int i = 0; i < 20; ++i) sim.step();

    // 1. Read VIN (0x22 F1 90)
    const auto vin = sim.send_uds_hex("22 F1 90");
    require(vin.resp_hex.rfind("62 F1 90", 0) == 0, "Expected positive response 62 F1 90 for VIN");
    require(vin.decoded.find("BMC-ALTAY") != std::string::npos, "VIN payload mismatch");

    // 2. Attempting ClearDTC (0x14) while locked must return NRC 0x33 SecurityAccessDenied
    const auto denied = sim.send_uds_hex("14 FF FF FF");
    require(denied.resp_hex == "7F 14 33", "Expected NRC 7F 14 33 when security is locked");

    // 3. Switch to Extended Session (10 03) -> Request Seed (27 01) -> Send Key (27 02) -> Clear DTC (14)
    const auto ext = sim.send_uds_hex("10 03");
    require(ext.resp_hex.rfind("50 03", 0) == 0, "Failed to enter Extended Session");

    const auto seed_res = sim.send_uds_hex("27 01");
    require(seed_res.resp_hex.rfind("67 01", 0) == 0, "Failed to get security seed");

    // Extract seed bytes from "67 01 HI LO"
    const std::uint16_t hi = static_cast<std::uint16_t>(std::stoul(seed_res.resp_hex.substr(6, 2), nullptr, 16));
    const std::uint16_t lo = static_cast<std::uint16_t>(std::stoul(seed_res.resp_hex.substr(9, 2), nullptr, 16));
    const std::uint16_t seed = static_cast<std::uint16_t>((hi << 8) | lo);
    const std::string key_hex = sim.compute_key_hex_for_seed(seed);

    const auto unlock = sim.send_uds_hex("27 02 " + key_hex);
    require(unlock.resp_hex == "67 02", "Valid security key must unlock Level 1");

    const auto cleared = sim.send_uds_hex("14 FF FF FF");
    require(cleared.resp_hex == "54", "Unlocked ClearDTC must return positive response 54");
}

void test_iso26262_overheat_limp_home() {
    VehicleSimulator sim;
    sim.set_throttle(95.0);
    sim.set_fault("COOLING", true);

    // Simulate 15 seconds under full throttle with failed cooling fan
    for (int i = 0; i < 750; ++i) {
        sim.step();
    }

    require(sim.ecu().coolant_temp_c >= 108.0, "Coolant must overheat when fan fails under load");
    require(sim.ecu().safety_state == SafetyState::LimpHome,
            "ISO 26262 failsafe must transition to LIMP_HOME on overheat");
    require(sim.gateway().rx_ccvs.vehicle_speed_kmh <= 25.0,
            "Limp-Home speed cap (<=24 km/h) violated");
    require(sim.gateway().uds.dtc_count >= 1, "Overheat must record SPN 110 DTC");
}

void test_can_heartbeat_watchdog_failover() {
    VehicleSimulator sim;
    // Run 0.6s normally so TCU heartbeat is established
    for (int i = 0; i < 30; ++i) sim.step();
    require(!sim.gateway().tcu_heartbeat_timeout, "TCU heartbeat should be healthy initially");

    // Cut TCU CAN wire -> watchdog must trigger within 500 ms and engage Limp-Home
    sim.set_fault("TCU_CAN", true);
    for (int i = 0; i < 35; ++i) sim.step();

    require(sim.gateway().tcu_heartbeat_timeout, "CAN Heartbeat Watchdog failed to detect lost TCU");
    require(sim.ecu().safety_state == SafetyState::LimpHome, "Lost TCU must engage Limp-Home failsafe");
}

void test_fire_alarm_emergency_stop() {
    VehicleSimulator sim;
    sim.set_throttle(80.0);
    for (int i = 0; i < 100; ++i) sim.step();
    sim.set_fault("FIRE", true);
    for (int i = 0; i < 150; ++i) sim.step();

    require(sim.ecu().safety_state == SafetyState::EmergencyStop, "Fire alarm must trigger EMERGENCY_STOP");
    require(sim.ecu().rpm < 50.0, "Engine must shut down in EMERGENCY_STOP");
    require(sim.gateway().red_stop_lamp, "Red Stop Lamp must illuminate");
}

void test_50hz_realtime_performance() {
    VehicleSimulator sim;
    sim.set_throttle(75.0);
    double sum_ms = 0.0;
    constexpr int kTicks = 1000;
    for (int i = 0; i < kTicks; ++i) {
        sim.step();
        sum_ms += sim.last_step_ms();
    }
    const double avg_ms = sum_ms / static_cast<double>(kTicks);
    std::cout << "  -> 50 Hz Multi-ECU CAN Loop Avg Tick: " << avg_ms << " ms (budget: 20.0 ms)\n";
    require(avg_ms < 2.0, "Multi-ECU CAN simulation exceeded 2 ms performance target");
}

void test_security_sequence_and_nan_safety() {
    // 1. UDS SendKey (27 02) without RequestSeed (27 01) must fail with NRC 0x24
    VehicleSimulator sim;
    (void)sim.send_uds_hex("10 03");
    const auto seq_err = sim.send_uds_hex("27 02 12 34");
    require(seq_err.resp_hex == "7F 27 24", "SendKey without RequestSeed must return NRC 0x24");

    // 2. RequestSeed response must not leak expected key bytes
    const auto seed_res = sim.send_uds_hex("27 01");
    require(seed_res.decoded.find("27 02 ") == std::string::npos,
            "UDS server response must not disclose expected security key");

    // 3. NaN input in J1939 encoder must clamp safely to 0 without UB
    J1939Eec1 nan_msg{std::nan(""), 0, 0};
    VetCanFrame f{};
    require(j1939_encode_eec1(&nan_msg, 100, &f), "NaN J1939 encode failed");
    J1939Eec1 dec{};
    require(j1939_decode_eec1(&f, &dec), "NaN J1939 decode failed");
    require(dec.engine_rpm == 0.0, "NaN RPM must safely clamp to 0");
}

} // namespace

int main() {
    std::cout << "=== VetronicsSim-J1939 Verification & Validation Suite ===\n";
    run_test("V&V-001 SAE J1939 Bit-Level PGN/SPN Encode/Decode", test_j1939_bit_level_encode_decode);
    run_test("V&V-002 CAN 2.0B 29-bit ID Priority Arbitration", test_can_bus_id_arbitration);
    run_test("V&V-003 ISO 14229 UDS Session, Security Seed/Key & DTC", test_uds_security_and_dtc_flow);
    run_test("V&V-004 ISO 26262 Thermal Overheat -> Limp-Home Failsafe", test_iso26262_overheat_limp_home);
    run_test("V&V-005 TCU CAN Heartbeat Watchdog Timeout Detection", test_can_heartbeat_watchdog_failover);
    run_test("V&V-006 Engine Bay Fire Alarm -> Emergency Shutdown", test_fire_alarm_emergency_stop);
    run_test("V&V-007 50 Hz Multi-ECU Real-Time Performance Budget", test_50hz_realtime_performance);
    run_test("V&V-008 Security Hardening (UDS Sequence Gate & NaN Clamp)", test_security_sequence_and_nan_safety);

    std::cout << "Summary: " << g_passed << " passed, " << g_failed << " failed.\n";
    return g_failed == 0 ? 0 : 1;
}
