#ifndef VETRONICS_J1939_H
#define VETRONICS_J1939_H

#include "vetronics/can_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Standard SAE J1939 Source Addresses (SA) */
#define J1939_SA_ECU_ENGINE      0x00U  /* Engine #1 (BMC Powerpack ECU) */
#define J1939_SA_TCU_TRANS       0x03U  /* Transmission #1 (TCU) */
#define J1939_SA_BCM_CHASSIS     0x21U  /* Body / Vetronics Controller */
#define J1939_SA_BMS_POWER       0x27U  /* 24V Tactical Power / BMS */
#define J1939_SA_TESTER_DIAG     0xF9U  /* Off-board Diagnostic Service Tool */

/* Standard SAE J1939 Parameter Group Numbers (PGN) */
#define J1939_PGN_EEC1           61444U /* 0xF004: Electronic Engine Controller 1 (RPM, Torque) */
#define J1939_PGN_ETC2           61445U /* 0xF005: Electronic Transmission Controller 2 (Gear) */
#define J1939_PGN_DM1            65226U /* 0xFECA: Active Diagnostic Trouble Codes */
#define J1939_PGN_ET1            65262U /* 0xFEEE: Engine Temperature 1 (Coolant, Oil Temp) */
#define J1939_PGN_EFL_P1         65263U /* 0xFEEF: Engine Fluid Level/Pressure 1 (Oil Pressure) */
#define J1939_PGN_CCVS           65265U /* 0xFEF1: Cruise Control / Vehicle Speed */
#define J1939_PGN_VEP1           65271U /* 0xFEF7: Vehicle Electrical Power 1 (24V Battery) */

/* Standard SAE J1939 Suspect Parameter Numbers (SPN) & Failure Mode Identifiers (FMI) */
#define J1939_SPN_COOLANT_TEMP   110U
#define J1939_SPN_OIL_PRESSURE   100U
#define J1939_SPN_BATTERY_VOLT   168U
#define J1939_SPN_TRANS_COMM     639U   /* J1939 Network #1 / TCU Heartbeat Timeout */
#define J1939_SPN_FIRE_SENSOR    520192U /* Proprietary Tactical Fire/CBRN Alert */

#define J1939_FMI_DATA_HIGH_MOST_SEVERE  0U
#define J1939_FMI_DATA_LOW_MOST_SEVERE   1U
#define J1939_FMI_ABNORMAL_UPDATE_RATE   9U
#define J1939_FMI_SPECIAL_CONDITION      14U

/* Decoded J1939 payload structures */
typedef struct {
    double engine_rpm;        /* SPN 190: 0.125 rpm/bit */
    int8_t actual_torque_pct; /* SPN 513: 1 %/bit, -125% offset */
    int8_t driver_demand_pct; /* SPN 512: 1 %/bit, -125% offset */
} J1939Eec1;

typedef struct {
    double coolant_temp_c;    /* SPN 110: 1 C/bit, -40 C offset */
    double oil_temp_c;        /* SPN 175: 0.03125 C/bit, -273 C offset */
} J1939Et1;

typedef struct {
    double oil_pressure_kpa;  /* SPN 100: 4 kPa/bit */
    double coolant_level_pct; /* SPN 111: 0.4 %/bit */
} J1939EflP1;

typedef struct {
    int8_t selected_gear;     /* SPN 524: 1 gear/bit, -125 offset (0=N, 1..6=Fwd, -1=R) */
    int8_t current_gear;      /* SPN 523: 1 gear/bit, -125 offset */
} J1939Etc2;

typedef struct {
    double vehicle_speed_kmh; /* SPN 84: 1/256 km/h per bit */
    bool   brake_switch;      /* SPN 597 */
    bool   limp_home_active;  /* Tactical status flag */
} J1939Ccvs;

typedef struct {
    double battery_voltage_v; /* SPN 168: 0.05 V/bit */
    double alternator_v;      /* SPN 167: 0.05 V/bit */
    double soc_pct;           /* Tactical extension: 0.4 %/bit */
} J1939Vep1;

typedef struct {
    bool     mil_lamp;        /* Malfunction Indicator Lamp */
    bool     red_stop_lamp;   /* Red Stop Lamp (Critical / ISO 26262) */
    bool     amber_warn_lamp; /* Amber Warning Lamp */
    uint32_t spn;             /* 19-bit SPN */
    uint8_t  fmi;             /* 5-bit FMI */
    uint8_t  oc;              /* 7-bit Occurrence Count */
} J1939Dm1;

/* Zero-allocation encode/decode API (MISRA-C compliant) */
bool j1939_encode_eec1(const J1939Eec1* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_eec1(const VetCanFrame* frame, J1939Eec1* out_msg);

bool j1939_encode_et1(const J1939Et1* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_et1(const VetCanFrame* frame, J1939Et1* out_msg);

bool j1939_encode_eflp1(const J1939EflP1* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_eflp1(const VetCanFrame* frame, J1939EflP1* out_msg);

bool j1939_encode_etc2(const J1939Etc2* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_etc2(const VetCanFrame* frame, J1939Etc2* out_msg);

bool j1939_encode_ccvs(const J1939Ccvs* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_ccvs(const VetCanFrame* frame, J1939Ccvs* out_msg);

bool j1939_encode_vep1(const J1939Vep1* msg, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_vep1(const VetCanFrame* frame, J1939Vep1* out_msg);

bool j1939_encode_dm1(const J1939Dm1* msg, uint8_t sa, uint64_t ts_ms, VetCanFrame* out_frame);
bool j1939_decode_dm1(const VetCanFrame* frame, J1939Dm1* out_msg);

#ifdef __cplusplus
}
#endif

#endif /* VETRONICS_J1939_H */
