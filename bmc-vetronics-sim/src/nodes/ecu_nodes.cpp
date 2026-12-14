#include "vetronics/ecu_nodes.hpp"

#include <algorithm>
#include <cmath>

namespace vetronics {

void PowerpackEcu::step(const DriverInputs& in,
                        const FaultInjection& faults,
                        int8_t current_gear,
                        bool tcu_timeout,
                        double dt_s,
                        std::uint64_t tick,
                        std::uint64_t ts_ms,
                        VirtualCanBus& bus) {
    tcu_comm_lost = tcu_timeout;

    // 1. ISO 26262 Functional Safety State Machine
    if (faults.engine_fire_alarm) {
        safety_state = SafetyState::EmergencyStop;
    } else if (coolant_temp_c >= 108.0 || oil_pressure_kpa <= 115.0 || tcu_timeout) {
        safety_state = SafetyState::LimpHome;
    } else if (coolant_temp_c < 98.0 && oil_pressure_kpa > 160.0 && !tcu_timeout) {
        safety_state = SafetyState::Normal;
    }

    // 2. Effective Torque & Speed Caps under Safety Degradation
    double effective_throttle = std::clamp(in.throttle_pct, 0.0, 100.0);
    double max_speed_kmh = 72.0; // Main Battle Tank / Armored 8x8 road top speed
    if (safety_state == SafetyState::LimpHome) {
        effective_throttle = std::min(effective_throttle, 42.0);
        max_speed_kmh = 24.0;
    } else if (safety_state == SafetyState::EmergencyStop) {
        effective_throttle = 0.0;
        max_speed_kmh = 0.0;
    }

    // 3. Longitudinal Vehicle Dynamics & Powerpack RPM/Torque
    const double brake = std::clamp(in.brake_pct, 0.0, 100.0);
    const double gear_ratio = std::max(1.0, 7.0 - static_cast<double>(std::max<int8_t>(current_gear, 1)));
    const double drive_accel = (effective_throttle / 100.0) * (1.8 + 0.35 * gear_ratio);
    const double drag_decel = 0.45 + 0.0008 * vehicle_speed_kmh * vehicle_speed_kmh;
    const double grade_decel = in.road_grade_pct * 0.25;
    const double brake_decel = (brake / 100.0) * 14.0;

    const double net_accel_kmh_s = (drive_accel * 3.6) - drag_decel - grade_decel - brake_decel;
    vehicle_speed_kmh = std::clamp(vehicle_speed_kmh + net_accel_kmh_s * dt_s, 0.0, max_speed_kmh);

    if (safety_state == SafetyState::EmergencyStop) {
        rpm = std::max(0.0, rpm - 900.0 * dt_s);
        torque_pct = 0.0;
    } else {
        const double wheel_coupled_rpm = 750.0 + (vehicle_speed_kmh * 26.0 * (gear_ratio / 3.2));
        const double target_rpm = std::clamp(
            std::max(wheel_coupled_rpm, 750.0 + effective_throttle * 14.5), 720.0, 2400.0);
        rpm += (target_rpm - rpm) * std::min(1.0, dt_s * 4.0);
        torque_pct = std::clamp(12.0 + effective_throttle * 0.85, 0.0, 100.0);
    }

    // 4. Thermal & Lubrication Physics
    const double heat_gen = (torque_pct / 100.0) * 2.8 + (rpm / 2400.0) * 1.4;
    const double cooling = faults.cooling_fan_failed ? 0.35 : (2.2 + (coolant_temp_c - 75.0) * 0.14);
    const double target_coolant_delta = (heat_gen - cooling) * 2.4;
    coolant_temp_c = std::clamp(coolant_temp_c + target_coolant_delta * dt_s, 65.0, 128.0);
    oil_temp_c = std::clamp(oil_temp_c + ((coolant_temp_c + 7.0) - oil_temp_c) * dt_s * 0.5, 65.0, 138.0);

    const double nominal_oil_kpa = faults.oil_pump_fault
                                       ? (75.0 + (rpm / 2400.0) * 25.0)
                                       : (240.0 + (rpm / 2400.0) * 320.0 - std::max(0.0, coolant_temp_c - 95.0) * 2.0);
    oil_pressure_kpa += (nominal_oil_kpa - oil_pressure_kpa) * std::min(1.0, dt_s * 3.5);
    oil_pressure_kpa = std::clamp(oil_pressure_kpa, 0.0, 650.0);

    // 5. Transmit SAE J1939 PGNs at authentic automotive repetition rates
    // EEC1 (PGN 61444) every 20 ms (50 Hz)
    J1939Eec1 eec1{};
    eec1.engine_rpm = rpm;
    eec1.driver_demand_pct = static_cast<int8_t>(std::round(in.throttle_pct));
    eec1.actual_torque_pct = static_cast<int8_t>(std::round(torque_pct));
    VetCanFrame f{};
    if (j1939_encode_eec1(&eec1, ts_ms, &f)) bus.transmit(f);

    // CCVS (PGN 65265) every 100 ms (10 Hz)
    if (tick % 5 == 0) {
        J1939Ccvs ccvs{};
        ccvs.vehicle_speed_kmh = vehicle_speed_kmh;
        ccvs.brake_switch = brake > 5.0;
        ccvs.limp_home_active = (safety_state != SafetyState::Normal);
        if (j1939_encode_ccvs(&ccvs, ts_ms, &f)) bus.transmit(f);
    }

    // ET1 (PGN 65262) & EFL/P1 (PGN 65263) every 200 ms (5 Hz)
    if (tick % 10 == 0) {
        J1939Et1 et1{coolant_temp_c, oil_temp_c};
        if (j1939_encode_et1(&et1, ts_ms, &f)) bus.transmit(f);

        J1939EflP1 efl{oil_pressure_kpa, coolant_level_pct};
        if (j1939_encode_eflp1(&efl, ts_ms, &f)) bus.transmit(f);
    }
}

void TransmissionTcu::step(double engine_rpm,
                           double vehicle_speed_kmh,
                           double throttle_pct,
                           bool limp_home,
                           const FaultInjection& faults,
                           double dt_s,
                           std::uint64_t tick,
                           std::uint64_t ts_ms,
                           VirtualCanBus& bus) {
    // If CAN wire to TCU is severed, TCU drops off the bus completely (no TX!)
    if (faults.tcu_can_disconnected) {
        return;
    }

    shift_timer_s = std::max(0.0, shift_timer_s - dt_s);
    const int8_t max_gear = limp_home ? 2 : 6;

    if (shift_timer_s <= 0.0) {
        if (vehicle_speed_kmh < 2.0 && throttle_pct < 3.0) {
            selected_gear = 1;
        } else if (engine_rpm > 1950.0 && selected_gear < max_gear) {
            ++selected_gear;
            shift_timer_s = 0.8;
        } else if (engine_rpm < 1100.0 && selected_gear > 1) {
            --selected_gear;
            shift_timer_s = 0.8;
        }
        if (selected_gear > max_gear) {
            selected_gear = max_gear;
        }
    }
    current_gear = selected_gear;

    // Transmit ETC2 (PGN 61445) every 100 ms (10 Hz) — acts as TCU CAN Heartbeat
    if (tick % 5 == 0) {
        J1939Etc2 etc2{selected_gear, current_gear};
        VetCanFrame f{};
        if (j1939_encode_etc2(&etc2, ts_ms, &f)) bus.transmit(f);
    }
}

void TacticalBms::step(double engine_rpm,
                       const FaultInjection& faults,
                       double dt_s,
                       std::uint64_t tick,
                       std::uint64_t ts_ms,
                       VirtualCanBus& bus) {
    if (faults.alternator_fault || engine_rpm < 400.0) {
        alternator_v = 0.0;
        soc_pct = std::max(10.0, soc_pct - 0.8 * dt_s);
        const double target_v = 20.5 + (soc_pct / 100.0) * 4.5;
        battery_voltage_v += (target_v - battery_voltage_v) * std::min(1.0, dt_s * 1.5);
    } else {
        alternator_v = 27.6 + std::min(0.6, engine_rpm / 4000.0);
        soc_pct = std::min(100.0, soc_pct + 0.35 * dt_s);
        const double target_v = 26.8 + (soc_pct / 100.0) * 1.1;
        battery_voltage_v += (target_v - battery_voltage_v) * std::min(1.0, dt_s * 1.5);
    }

    // Transmit VEP1 (PGN 65271) every 200 ms (5 Hz)
    if (tick % 10 == 0) {
        J1939Vep1 vep{battery_voltage_v, alternator_v, soc_pct};
        VetCanFrame f{};
        if (j1939_encode_vep1(&vep, ts_ms, &f)) bus.transmit(f);
    }
}

void VetronicsGateway::init() {
    uds_server_init(&uds);
    last_tcu_rx_ms = 0;
    tcu_heartbeat_timeout = false;
    rx_eec1 = {750.0, 10, 0};
    rx_et1 = {82.0, 88.0};
    rx_eflp1 = {380.0, 98.0};
    rx_etc2 = {1, 1};
    rx_ccvs = {0.0, false, false};
    rx_vep1 = {26.4, 27.8, 92.0};
    last_dm1 = {};
    mil_lamp = false;
    amber_lamp = false;
    red_stop_lamp = false;
}

void VetronicsGateway::process_bus_frames(const std::vector<VetCanFrame>& frames,
                                          const FaultInjection& faults,
                                          SafetyState ecu_safety,
                                          std::uint64_t ts_ms,
                                          VirtualCanBus& bus) {
    // Decode every delivered J1939 frame off the CAN bus
    for (const auto& f : frames) {
        const std::uint32_t pgn = vet_j1939_get_pgn(f.id);
        switch (pgn) {
            case J1939_PGN_EEC1:   (void)j1939_decode_eec1(&f, &rx_eec1); break;
            case J1939_PGN_ET1:    (void)j1939_decode_et1(&f, &rx_et1); break;
            case J1939_PGN_EFL_P1: (void)j1939_decode_eflp1(&f, &rx_eflp1); break;
            case J1939_PGN_ETC2:
                if (j1939_decode_etc2(&f, &rx_etc2)) {
                    last_tcu_rx_ms = ts_ms;
                }
                break;
            case J1939_PGN_CCVS:   (void)j1939_decode_ccvs(&f, &rx_ccvs); break;
            case J1939_PGN_VEP1:   (void)j1939_decode_vep1(&f, &rx_vep1); break;
            default: break;
        }
    }

    // CAN Heartbeat Watchdog: TCU ETC2 expected every 100 ms -> timeout at 350 ms
    tcu_heartbeat_timeout = (ts_ms > 400ULL) && ((ts_ms - last_tcu_rx_ms) > 350ULL);

    // Fault Supervision -> Record J1939/UDS DTCs and drive MIL/Amber/Red Stop Lamps
    const bool overheat = rx_et1.coolant_temp_c >= 108.0;
    const bool low_oil = rx_eflp1.oil_pressure_kpa <= 115.0;
    const bool low_volt = rx_vep1.battery_voltage_v < 23.0;

    if (overheat) uds_record_dtc(&uds, J1939_SPN_COOLANT_TEMP, J1939_FMI_DATA_HIGH_MOST_SEVERE, true);
    else          uds_record_dtc(&uds, J1939_SPN_COOLANT_TEMP, J1939_FMI_DATA_HIGH_MOST_SEVERE, false);

    if (low_oil)  uds_record_dtc(&uds, J1939_SPN_OIL_PRESSURE, J1939_FMI_DATA_LOW_MOST_SEVERE, true);
    else          uds_record_dtc(&uds, J1939_SPN_OIL_PRESSURE, J1939_FMI_DATA_LOW_MOST_SEVERE, false);

    if (tcu_heartbeat_timeout) uds_record_dtc(&uds, J1939_SPN_TRANS_COMM, J1939_FMI_ABNORMAL_UPDATE_RATE, true);
    else                       uds_record_dtc(&uds, J1939_SPN_TRANS_COMM, J1939_FMI_ABNORMAL_UPDATE_RATE, false);

    if (low_volt) uds_record_dtc(&uds, J1939_SPN_BATTERY_VOLT, J1939_FMI_DATA_LOW_MOST_SEVERE, true);
    else          uds_record_dtc(&uds, J1939_SPN_BATTERY_VOLT, J1939_FMI_DATA_LOW_MOST_SEVERE, false);

    if (faults.engine_fire_alarm) uds_record_dtc(&uds, J1939_SPN_FIRE_SENSOR, J1939_FMI_SPECIAL_CONDITION, true);
    else                          uds_record_dtc(&uds, J1939_SPN_FIRE_SENSOR, J1939_FMI_SPECIAL_CONDITION, false);

    amber_lamp = (ecu_safety == SafetyState::LimpHome) || low_volt || tcu_heartbeat_timeout;
    red_stop_lamp = (ecu_safety == SafetyState::EmergencyStop) || low_oil || overheat;
    mil_lamp = (uds.dtc_count > 0);

    // Emit J1939 DM1 (PGN 65226) every 500 ms when any fault is active
    if ((ts_ms % 500ULL == 0ULL) && (uds.dtc_count > 0)) {
        const UdsDtcRecord& top = uds.dtcs[uds.dtc_count - 1];
        last_dm1.mil_lamp = mil_lamp;
        last_dm1.amber_warn_lamp = amber_lamp;
        last_dm1.red_stop_lamp = red_stop_lamp;
        last_dm1.spn = top.spn;
        last_dm1.fmi = top.fmi;
        last_dm1.oc = top.occurrence;
        VetCanFrame dm1_frame{};
        if (j1939_encode_dm1(&last_dm1, J1939_SA_BCM_CHASSIS, ts_ms, &dm1_frame)) {
            bus.transmit(dm1_frame);
        }
    }
}

UdsLiveSnapshot VetronicsGateway::live_snapshot(SafetyState safety) const {
    UdsLiveSnapshot snap{};
    snap.engine_rpm = static_cast<std::uint16_t>(std::clamp(rx_eec1.engine_rpm, 0.0, 65535.0));
    snap.coolant_temp_c = static_cast<std::int16_t>(std::round(rx_et1.coolant_temp_c));
    snap.oil_pressure_kpa = static_cast<std::uint16_t>(std::clamp(rx_eflp1.oil_pressure_kpa, 0.0, 65535.0));
    snap.battery_mv = static_cast<std::uint16_t>(std::clamp(rx_vep1.battery_voltage_v * 1000.0, 0.0, 65535.0));
    snap.safety_state = static_cast<std::uint8_t>(safety);
    return snap;
}

} // namespace vetronics
