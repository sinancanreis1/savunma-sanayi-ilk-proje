#include "vetronics/j1939.h"

#include <math.h>
#include <string.h>

static uint16_t clamp_u16(double val) {
    if (isnan(val) || (val <= 0.0)) {
        return 0U;
    }
    if (val >= 65535.0) {
        return 65535U;
    }
    return (uint16_t)(val + 0.5);
}

static uint8_t clamp_u8(double val) {
    if (isnan(val) || (val <= 0.0)) {
        return 0U;
    }
    if (val >= 255.0) {
        return 255U;
    }
    return (uint8_t)(val + 0.5);
}

static void init_j1939_frame(VetCanFrame* f, uint8_t prio, uint32_t pgn, uint8_t sa, uint64_t ts_ms) {
    f->id = vet_j1939_build_id(prio, pgn, sa);
    f->dlc = 8U;
    f->timestamp_ms = ts_ms;
    f->is_extended = true;
    /* SAE J1939 specifies 0xFF for unused/not-available bytes */
    memset(f->data, 0xFF, VET_CAN_MAX_DLC);
}

bool j1939_encode_eec1(const J1939Eec1* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 3U, J1939_PGN_EEC1, J1939_SA_ECU_ENGINE, ts_ms);

    /* Byte 1 (SPN 512): Driver's demand engine torque (-125% offset) */
    out_frame->data[1] = clamp_u8((double)msg->driver_demand_pct + 125.0);
    /* Byte 2 (SPN 513): Actual engine percent torque (-125% offset) */
    out_frame->data[2] = clamp_u8((double)msg->actual_torque_pct + 125.0);
    /* Bytes 3..4 (SPN 190): Engine speed, 0.125 rpm/bit, little-endian */
    const uint16_t raw_rpm = clamp_u16(msg->engine_rpm * 8.0);
    out_frame->data[3] = (uint8_t)(raw_rpm & 0xFFU);
    out_frame->data[4] = (uint8_t)((raw_rpm >> 8U) & 0xFFU);
    return true;
}

bool j1939_decode_eec1(const VetCanFrame* frame, J1939Eec1* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 5U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_EEC1) {
        return false;
    }
    out_msg->driver_demand_pct = (int8_t)((int32_t)frame->data[1] - 125);
    out_msg->actual_torque_pct = (int8_t)((int32_t)frame->data[2] - 125);
    const uint16_t raw_rpm = (uint16_t)frame->data[3] | ((uint16_t)frame->data[4] << 8U);
    out_msg->engine_rpm = (double)raw_rpm * 0.125;
    return true;
}

bool j1939_encode_et1(const J1939Et1* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 6U, J1939_PGN_ET1, J1939_SA_ECU_ENGINE, ts_ms);

    /* Byte 0 (SPN 110): Coolant temp, 1 C/bit, -40 C offset */
    out_frame->data[0] = clamp_u8(msg->coolant_temp_c + 40.0);
    /* Bytes 2..3 (SPN 175): Engine oil temp, 0.03125 C/bit, -273 C offset */
    const uint16_t raw_oil = clamp_u16((msg->oil_temp_c + 273.0) * 32.0);
    out_frame->data[2] = (uint8_t)(raw_oil & 0xFFU);
    out_frame->data[3] = (uint8_t)((raw_oil >> 8U) & 0xFFU);
    return true;
}

bool j1939_decode_et1(const VetCanFrame* frame, J1939Et1* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 4U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_ET1) {
        return false;
    }
    out_msg->coolant_temp_c = (double)frame->data[0] - 40.0;
    const uint16_t raw_oil = (uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8U);
    out_msg->oil_temp_c = ((double)raw_oil * 0.03125) - 273.0;
    return true;
}

bool j1939_encode_eflp1(const J1939EflP1* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 6U, J1939_PGN_EFL_P1, J1939_SA_ECU_ENGINE, ts_ms);

    /* Byte 3 (SPN 100): Engine oil pressure, 4 kPa/bit */
    out_frame->data[3] = clamp_u8(msg->oil_pressure_kpa / 4.0);
    /* Byte 7 (SPN 111): Coolant level, 0.4 %/bit */
    out_frame->data[7] = clamp_u8(msg->coolant_level_pct / 0.4);
    return true;
}

bool j1939_decode_eflp1(const VetCanFrame* frame, J1939EflP1* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 8U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_EFL_P1) {
        return false;
    }
    out_msg->oil_pressure_kpa = (double)frame->data[3] * 4.0;
    out_msg->coolant_level_pct = (double)frame->data[7] * 0.4;
    return true;
}

bool j1939_encode_etc2(const J1939Etc2* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 3U, J1939_PGN_ETC2, J1939_SA_TCU_TRANS, ts_ms);

    out_frame->data[0] = clamp_u8((double)msg->selected_gear + 125.0);
    out_frame->data[3] = clamp_u8((double)msg->current_gear + 125.0);
    return true;
}

bool j1939_decode_etc2(const VetCanFrame* frame, J1939Etc2* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 4U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_ETC2) {
        return false;
    }
    out_msg->selected_gear = (int8_t)((int32_t)frame->data[0] - 125);
    out_msg->current_gear = (int8_t)((int32_t)frame->data[3] - 125);
    return true;
}

bool j1939_encode_ccvs(const J1939Ccvs* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 6U, J1939_PGN_CCVS, J1939_SA_ECU_ENGINE, ts_ms);

    /* Bytes 1..2 (SPN 84): Wheel-based vehicle speed, 1/256 km/h per bit */
    const uint16_t raw_spd = clamp_u16(msg->vehicle_speed_kmh * 256.0);
    out_frame->data[1] = (uint8_t)(raw_spd & 0xFFU);
    out_frame->data[2] = (uint8_t)((raw_spd >> 8U) & 0xFFU);
    /* Byte 3: Brake switch (bits 4..5), tactical limp-home flag (bits 0..1) */
    uint8_t switches = 0U;
    if (msg->brake_switch) {
        switches |= (1U << 4U);
    }
    if (msg->limp_home_active) {
        switches |= 1U;
    }
    out_frame->data[3] = switches;
    return true;
}

bool j1939_decode_ccvs(const VetCanFrame* frame, J1939Ccvs* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 4U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_CCVS) {
        return false;
    }
    const uint16_t raw_spd = (uint16_t)frame->data[1] | ((uint16_t)frame->data[2] << 8U);
    out_msg->vehicle_speed_kmh = (double)raw_spd / 256.0;
    out_msg->brake_switch = ((frame->data[3] >> 4U) & 0x03U) == 1U;
    out_msg->limp_home_active = (frame->data[3] & 0x03U) == 1U;
    return true;
}

bool j1939_encode_vep1(const J1939Vep1* msg, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 6U, J1939_PGN_VEP1, J1939_SA_BMS_POWER, ts_ms);

    /* Bytes 2..3 (SPN 167): Alternator potential, 0.05 V/bit */
    const uint16_t raw_alt = clamp_u16(msg->alternator_v * 20.0);
    out_frame->data[2] = (uint8_t)(raw_alt & 0xFFU);
    out_frame->data[3] = (uint8_t)((raw_alt >> 8U) & 0xFFU);
    /* Bytes 4..5 (SPN 168): Battery potential, 0.05 V/bit */
    const uint16_t raw_bat = clamp_u16(msg->battery_voltage_v * 20.0);
    out_frame->data[4] = (uint8_t)(raw_bat & 0xFFU);
    out_frame->data[5] = (uint8_t)((raw_bat >> 8U) & 0xFFU);
    /* Byte 7: Tactical battery SoC (0.4%/bit) */
    out_frame->data[7] = clamp_u8(msg->soc_pct / 0.4);
    return true;
}

bool j1939_decode_vep1(const VetCanFrame* frame, J1939Vep1* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 8U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_VEP1) {
        return false;
    }
    const uint16_t raw_alt = (uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8U);
    const uint16_t raw_bat = (uint16_t)frame->data[4] | ((uint16_t)frame->data[5] << 8U);
    out_msg->alternator_v = (double)raw_alt * 0.05;
    out_msg->battery_voltage_v = (double)raw_bat * 0.05;
    out_msg->soc_pct = (double)frame->data[7] * 0.4;
    return true;
}

bool j1939_encode_dm1(const J1939Dm1* msg, uint8_t sa, uint64_t ts_ms, VetCanFrame* out_frame) {
    if ((msg == NULL) || (out_frame == NULL)) {
        return false;
    }
    init_j1939_frame(out_frame, 6U, J1939_PGN_DM1, sa, ts_ms);

    /* Byte 0: Lamp status (MIL bits 6..7, RSL bits 4..5, AWL bits 2..3) */
    uint8_t lamps = 0U;
    if (msg->mil_lamp)        lamps |= (1U << 6U);
    if (msg->red_stop_lamp)   lamps |= (1U << 4U);
    if (msg->amber_warn_lamp) lamps |= (1U << 2U);
    out_frame->data[0] = lamps;
    out_frame->data[1] = 0xFFU; /* Flash status: no flash */

    /* Bytes 2..5: SAE J1939 Version 4 DTC format (19-bit SPN + 5-bit FMI + 7-bit OC) */
    out_frame->data[2] = (uint8_t)(msg->spn & 0xFFU);
    out_frame->data[3] = (uint8_t)((msg->spn >> 8U) & 0xFFU);
    out_frame->data[4] = (uint8_t)((((msg->spn >> 16U) & 0x07U) << 5U) | (msg->fmi & 0x1FU));
    out_frame->data[5] = (uint8_t)(msg->oc & 0x7FU);
    return true;
}

bool j1939_decode_dm1(const VetCanFrame* frame, J1939Dm1* out_msg) {
    if ((frame == NULL) || (out_msg == NULL) || (frame->dlc < 6U)) {
        return false;
    }
    if (vet_j1939_get_pgn(frame->id) != J1939_PGN_DM1) {
        return false;
    }
    out_msg->mil_lamp = ((frame->data[0] >> 6U) & 0x03U) == 1U;
    out_msg->red_stop_lamp = ((frame->data[0] >> 4U) & 0x03U) == 1U;
    out_msg->amber_warn_lamp = ((frame->data[0] >> 2U) & 0x03U) == 1U;

    const uint32_t spn_lo = (uint32_t)frame->data[2];
    const uint32_t spn_mid = ((uint32_t)frame->data[3]) << 8U;
    const uint32_t spn_hi = ((uint32_t)((frame->data[4] >> 5U) & 0x07U)) << 16U;
    out_msg->spn = spn_lo | spn_mid | spn_hi;
    out_msg->fmi = frame->data[4] & 0x1FU;
    out_msg->oc = frame->data[5] & 0x7FU;
    return true;
}
