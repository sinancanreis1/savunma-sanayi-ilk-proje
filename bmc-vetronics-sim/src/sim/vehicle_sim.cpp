#include "vetronics/vehicle_sim.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace vetronics {

namespace {

std::string bytes_to_hex(const std::uint8_t* data, std::size_t len) {
    std::string out;
    out.reserve(len * 3);
    char buf[4];
    for (std::size_t i = 0; i < len; ++i) {
        if (i > 0) out.push_back(' ');
        std::snprintf(buf, sizeof(buf), "%02X", data[i]);
        out.append(buf);
    }
    return out;
}

std::vector<std::uint8_t> parse_hex_bytes(const std::string& text) {
    std::vector<std::uint8_t> out;
    std::istringstream iss(text);
    std::string tok;
    while (iss >> tok && out.size() < UDS_MAX_PDU_LEN) {
        if (tok.size() > 2) break;
        try {
            std::size_t idx = 0;
            const unsigned long v = std::stoul(tok, &idx, 16);
            if (idx != tok.size()) break;
            out.push_back(static_cast<std::uint8_t>(v & 0xFFU));
        } catch (...) {
            break;
        }
    }
    return out;
}

std::string escape_json(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else {
            out.push_back(c);
        }
    }
    return out;
}

const char* pgn_name(std::uint32_t pgn) {
    switch (pgn) {
        case J1939_PGN_EEC1:   return "EEC1 (Engine RPM/Torque)";
        case J1939_PGN_ETC2:   return "ETC2 (Transmission Gear)";
        case J1939_PGN_ET1:    return "ET1 (Coolant/Oil Temp)";
        case J1939_PGN_EFL_P1: return "EFL/P1 (Oil Pressure)";
        case J1939_PGN_CCVS:   return "CCVS (Vehicle Speed)";
        case J1939_PGN_VEP1:   return "VEP1 (24V Tactical Power)";
        case J1939_PGN_DM1:    return "DM1 (Active DTC Alert)";
        default:               return "J1939";
    }
}

std::string decode_uds_human(const std::uint8_t* resp, std::size_t len) {
    if (len == 0) return "No response";
    const std::uint8_t sid = resp[0];
    if (sid == UDS_SID_NEGATIVE_RESPONSE && len >= 3) {
        const char* nrc_txt = "Unknown NRC";
        switch (resp[2]) {
            case UDS_NRC_SERVICE_NOT_SUPPORTED: nrc_txt = "ServiceNotSupported"; break;
            case UDS_NRC_SUBFUNCTION_NOT_SUPPORTED: nrc_txt = "SubFunctionNotSupported"; break;
            case UDS_NRC_INCORRECT_MESSAGE_LENGTH: nrc_txt = "IncorrectMessageLength"; break;
            case UDS_NRC_CONDITIONS_NOT_CORRECT: nrc_txt = "ConditionsNotCorrect (Need 10 03 Extended Session)"; break;
            case UDS_NRC_REQUEST_SEQUENCE_ERROR: nrc_txt = "RequestSequenceError (Call 27 01 RequestSeed first)"; break;
            case UDS_NRC_REQUEST_OUT_OF_RANGE: nrc_txt = "RequestOutOfRange"; break;
            case UDS_NRC_SECURITY_ACCESS_DENIED: nrc_txt = "SecurityAccessDenied (Unlock via 27 01 / 27 02)"; break;
            case UDS_NRC_INVALID_KEY: nrc_txt = "InvalidKey"; break;
            case UDS_NRC_EXCEEDED_NUMBER_OF_ATTEMPTS: nrc_txt = "ExceededAttempts"; break;
            default: break;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "NEGATIVE RESPONSE (SID 0x%02X): %s [0x%02X]", resp[1], nrc_txt, resp[2]);
        return buf;
    }
    if (sid == 0x50 && len >= 2) {
        return resp[1] == 0x03 ? "Extended Diagnostic Session ACTIVE" : "Default Diagnostic Session ACTIVE";
    }
    if (sid == 0x67 && len >= 2) {
        if (resp[1] == 0x01 && len >= 4) {
            const std::uint16_t seed = static_cast<std::uint16_t>((resp[2] << 8) | resp[3]);
            char buf[96];
            if (seed == 0) {
                return "Security already UNLOCKED (Seed 00 00)";
            }
            // Server never discloses expected secret key in diagnostic responses
            std::snprintf(buf, sizeof(buf), "Challenge Seed=0x%04X (Submit Key via 27 02)", seed);
            return buf;
        }
        if (resp[1] == 0x02) return "Security Access UNLOCKED (Level 1)";
    }
    if (sid == 0x62 && len >= 4) {
        const std::uint16_t did = static_cast<std::uint16_t>((resp[1] << 8) | resp[2]);
        if (did == UDS_DID_VIN || did == UDS_DID_SW_VERSION) {
            std::string ascii(reinterpret_cast<const char*>(&resp[3]), len - 3);
            return (did == UDS_DID_VIN ? "VIN: " : "SW Version: ") + ascii;
        }
        if (did == UDS_DID_ENGINE_RPM && len >= 5) {
            const unsigned v = (static_cast<unsigned>(resp[3]) << 8) | resp[4];
            return "Live Engine RPM = " + std::to_string(v) + " rpm";
        }
        if (did == UDS_DID_COOLANT_TEMP && len >= 4) {
            return "Live Coolant Temp = " + std::to_string(static_cast<int>(resp[3]) - 40) + " C";
        }
        if (did == UDS_DID_OIL_PRESSURE && len >= 5) {
            const unsigned v = (static_cast<unsigned>(resp[3]) << 8) | resp[4];
            return "Live Oil Pressure = " + std::to_string(v) + " kPa";
        }
        if (did == UDS_DID_BATT_VOLTAGE && len >= 5) {
            const unsigned v = (static_cast<unsigned>(resp[3]) << 8) | resp[4];
            char buf[64];
            std::snprintf(buf, sizeof(buf), "Live Battery = %.2f V", static_cast<double>(v) / 1000.0);
            return buf;
        }
        if (did == UDS_DID_SAFETY_STATE && len >= 4) {
            const char* st = resp[3] == 0 ? "NORMAL" : (resp[3] == 1 ? "LIMP_HOME" : "EMERGENCY_STOP");
            return std::string("ISO 26262 Safety State = ") + st;
        }
    }
    if (sid == 0x59 && len >= 3) {
        const std::size_t count = (len - 3) / 4;
        return "ReadDTCInformation: " + std::to_string(count) + " DTC(s) reported";
    }
    if (sid == 0x54) {
        return "ClearDiagnosticInformation: ALL DTCs CLEARED";
    }
    if (sid == 0x7E) {
        return "TesterPresent OK";
    }
    return "Positive Response";
}

} // namespace

VehicleSimulator::VehicleSimulator() {
    reset();
}

void VehicleSimulator::reset() {
    bus_.clear();
    ecu_ = {};
    tcu_ = {};
    bms_ = {};
    gateway_.init();
    inputs_ = {25.0, 0.0, 0.0}; // Start cruising gently so CAN frames show dynamic motion immediately
    faults_ = {};
    uds_log_.clear();
    tick_ = 0;
    last_step_ms_ = 0.0;
}

void VehicleSimulator::set_throttle(double pct) {
    if (!std::isfinite(pct)) return;
    inputs_.throttle_pct = std::clamp(pct, 0.0, 100.0);
}

void VehicleSimulator::set_brake(double pct) {
    if (!std::isfinite(pct)) return;
    inputs_.brake_pct = std::clamp(pct, 0.0, 100.0);
}

void VehicleSimulator::set_grade(double pct) {
    if (!std::isfinite(pct)) return;
    inputs_.road_grade_pct = std::clamp(pct, -15.0, 25.0);
}

void VehicleSimulator::set_fault(const std::string& name, bool active) {
    if (name == "COOLING") faults_.cooling_fan_failed = active;
    else if (name == "OIL") faults_.oil_pump_fault = active;
    else if (name == "TCU_CAN") faults_.tcu_can_disconnected = active;
    else if (name == "ALT") faults_.alternator_fault = active;
    else if (name == "FIRE") faults_.engine_fire_alarm = active;
}

void VehicleSimulator::step() {
    const auto t0 = std::chrono::steady_clock::now();

    ++tick_;
    const std::uint64_t ts_ms = sim_time_ms();

    // 1. All 4 ECUs execute their 50 Hz cycle and queue SAE J1939 CAN frames
    ecu_.step(inputs_, faults_, tcu_.current_gear, gateway_.tcu_heartbeat_timeout,
              kStepSec, tick_, ts_ms, bus_);

    tcu_.step(ecu_.rpm, ecu_.vehicle_speed_kmh, inputs_.throttle_pct,
              ecu_.safety_state != SafetyState::Normal, faults_, kStepSec, tick_, ts_ms, bus_);

    bms_.step(ecu_.rpm, faults_, kStepSec, tick_, ts_ms, bus_);

    // 2. Virtual CAN 2.0B Bus Arbitrates frames by lowest 29-bit CAN ID
    const std::vector<VetCanFrame> delivered = bus_.arbitrate_and_deliver(kStepSec);

    // 3. Vetronics Gateway receives CAN frames, runs Heartbeat Watchdog & DTC supervision
    gateway_.process_bus_frames(delivered, faults_, ecu_.safety_state, ts_ms, bus_);

    const auto t1 = std::chrono::steady_clock::now();
    last_step_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();
}

UdsExchangeLog VehicleSimulator::send_uds_hex(const std::string& hex_req) {
    const std::vector<std::uint8_t> req = parse_hex_bytes(hex_req);
    std::uint8_t resp[UDS_MAX_PDU_LEN]{};
    const UdsLiveSnapshot snap = gateway_.live_snapshot(ecu_.safety_state);
    const std::size_t resp_len = uds_handle_request(
        &gateway_.uds, &snap, req.data(), req.size(), resp, sizeof(resp));

    UdsExchangeLog entry;
    entry.ts_ms = sim_time_ms();
    entry.req_hex = bytes_to_hex(req.data(), req.size());
    entry.resp_hex = bytes_to_hex(resp, resp_len);
    entry.decoded = decode_uds_human(resp, resp_len);

    uds_log_.push_back(entry);
    if (uds_log_.size() > 14) {
        uds_log_.erase(uds_log_.begin());
    }
    return entry;
}

std::string VehicleSimulator::compute_key_hex_for_seed(std::uint16_t seed) const {
    const std::uint16_t key = uds_compute_security_key(seed);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%02X %02X", (key >> 8) & 0xFF, key & 0xFF);
    return buf;
}

std::string VehicleSimulator::serialize_json() const {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(2);

    os << "{"
       << "\"tick\":" << tick_
       << ",\"time_s\":" << (static_cast<double>(sim_time_ms()) / 1000.0)
       << ",\"step_ms\":" << last_step_ms_
       << ",\"safety\":\"" << to_string(ecu_.safety_state) << "\""
       << ",\"inputs\":{\"throttle\":" << inputs_.throttle_pct
       << ",\"brake\":" << inputs_.brake_pct
       << ",\"grade\":" << inputs_.road_grade_pct << "}"
       << ",\"faults\":{\"cooling\":" << (faults_.cooling_fan_failed ? "true" : "false")
       << ",\"oil\":" << (faults_.oil_pump_fault ? "true" : "false")
       << ",\"tcu_can\":" << (faults_.tcu_can_disconnected ? "true" : "false")
       << ",\"alt\":" << (faults_.alternator_fault ? "true" : "false")
       << ",\"fire\":" << (faults_.engine_fire_alarm ? "true" : "false") << "}"
       // Vetronics dashboard values strictly decoded from J1939 CAN Bus!
       << ",\"veh\":{"
       << "\"rpm\":" << gateway_.rx_eec1.engine_rpm
       << ",\"torque\":" << static_cast<int>(gateway_.rx_eec1.actual_torque_pct)
       << ",\"speed\":" << gateway_.rx_ccvs.vehicle_speed_kmh
       << ",\"gear\":" << static_cast<int>(gateway_.rx_etc2.current_gear)
       << ",\"coolant\":" << gateway_.rx_et1.coolant_temp_c
       << ",\"oil_temp\":" << gateway_.rx_et1.oil_temp_c
       << ",\"oil_kpa\":" << gateway_.rx_eflp1.oil_pressure_kpa
       << ",\"batt_v\":" << gateway_.rx_vep1.battery_voltage_v
       << ",\"alt_v\":" << gateway_.rx_vep1.alternator_v
       << ",\"soc\":" << gateway_.rx_vep1.soc_pct
       << ",\"tcu_timeout\":" << (gateway_.tcu_heartbeat_timeout ? "true" : "false")
       << ",\"mil\":" << (gateway_.mil_lamp ? "true" : "false")
       << ",\"amber\":" << (gateway_.amber_lamp ? "true" : "false")
       << ",\"red\":" << (gateway_.red_stop_lamp ? "true" : "false")
       << "}"
       << ",\"bus\":{"
       << "\"load_pct\":" << bus_.bus_load_pct()
       << ",\"total_frames\":" << bus_.total_frames()
       << ",\"frames\":[";

    const auto& ring = bus_.sniffer_ring();
    const std::size_t start_idx = ring.size() > 14 ? ring.size() - 14 : 0;
    for (std::size_t i = start_idx; i < ring.size(); ++i) {
        if (i > start_idx) os << ",";
        const auto& f = ring[i];
        const std::uint32_t pgn = vet_j1939_get_pgn(f.id);
        char id_hex[16];
        std::snprintf(id_hex, sizeof(id_hex), "0x%08X", f.id);
        os << "{\"ts\":" << f.timestamp_ms
           << ",\"id\":\"" << id_hex << "\""
           << ",\"pgn\":" << pgn
           << ",\"name\":\"" << pgn_name(pgn) << "\""
           << ",\"sa\":" << static_cast<unsigned>(vet_j1939_get_sa(f.id))
           << ",\"data\":\"" << bytes_to_hex(f.data, f.dlc) << "\"}";
    }
    os << "]}";

    // Active DTC list from UDS server
    os << ",\"uds\":{\"session\":" << static_cast<unsigned>(gateway_.uds.session)
       << ",\"unlocked\":" << (gateway_.uds.security_unlocked ? "true" : "false")
       << ",\"dtcs\":[";
    for (std::size_t i = 0; i < gateway_.uds.dtc_count; ++i) {
        if (i > 0) os << ",";
        const auto& d = gateway_.uds.dtcs[i];
        char dtc_hex[16];
        std::snprintf(dtc_hex, sizeof(dtc_hex), "0x%06X", d.dtc_code);
        os << "{\"code\":\"" << dtc_hex << "\""
           << ",\"spn\":" << d.spn
           << ",\"fmi\":" << static_cast<unsigned>(d.fmi)
           << ",\"oc\":" << static_cast<unsigned>(d.occurrence)
           << ",\"active\":" << ((d.status_mask & 0x01U) ? "true" : "false") << "}";
    }
    os << "],\"log\":[";
    for (std::size_t i = 0; i < uds_log_.size(); ++i) {
        if (i > 0) os << ",";
        const auto& l = uds_log_[i];
        os << "{\"ts\":" << l.ts_ms
           << ",\"req\":\"" << escape_json(l.req_hex) << "\""
           << ",\"resp\":\"" << escape_json(l.resp_hex) << "\""
           << ",\"text\":\"" << escape_json(l.decoded) << "\"}";
    }
    os << "]}}";

    return os.str();
}

} // namespace vetronics
