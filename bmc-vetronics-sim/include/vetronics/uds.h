#ifndef VETRONICS_UDS_H
#define VETRONICS_UDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ISO 14229 Unified Diagnostic Services (UDS) Service IDs (SID) */
#define UDS_SID_DIAG_SESSION_CTRL  0x10U
#define UDS_SID_CLEAR_DTC          0x14U
#define UDS_SID_READ_DTC_INFO      0x19U
#define UDS_SID_READ_DATA_BY_ID    0x22U
#define UDS_SID_SECURITY_ACCESS    0x27U
#define UDS_SID_TESTER_PRESENT     0x3EU
#define UDS_SID_NEGATIVE_RESPONSE  0x7FU

/* ISO 14229 Negative Response Codes (NRC) */
#define UDS_NRC_SERVICE_NOT_SUPPORTED          0x11U
#define UDS_NRC_SUBFUNCTION_NOT_SUPPORTED      0x12U
#define UDS_NRC_INCORRECT_MESSAGE_LENGTH       0x13U
#define UDS_NRC_CONDITIONS_NOT_CORRECT         0x22U
#define UDS_NRC_REQUEST_SEQUENCE_ERROR         0x24U
#define UDS_NRC_REQUEST_OUT_OF_RANGE           0x31U
#define UDS_NRC_SECURITY_ACCESS_DENIED         0x33U
#define UDS_NRC_INVALID_KEY                    0x35U
#define UDS_NRC_EXCEEDED_NUMBER_OF_ATTEMPTS    0x36U

/* Diagnostic Sessions */
#define UDS_SESSION_DEFAULT   0x01U
#define UDS_SESSION_EXTENDED  0x03U

/* Data Identifiers (DIDs) for Armored Vehicle Vetronics */
#define UDS_DID_VIN           0xF190U /* Vehicle Identification Number */
#define UDS_DID_SW_VERSION    0xF195U /* ECU Software Version */
#define UDS_DID_ENGINE_RPM    0x010CU /* Live Engine RPM (2 bytes) */
#define UDS_DID_COOLANT_TEMP  0x0105U /* Live Coolant Temp + 40 offset */
#define UDS_DID_OIL_PRESSURE  0x010AU /* Live Oil Pressure (2 bytes kPa) */
#define UDS_DID_BATT_VOLTAGE  0x0142U /* Live Battery Voltage (mV, 2 bytes) */
#define UDS_DID_SAFETY_STATE  0xD001U /* ISO 26262 Safety State (0=OK, 1=LimpHome, 2=Emergency) */

#define UDS_MAX_DTCS          16U
#define UDS_MAX_PDU_LEN       64U

typedef struct {
    uint32_t dtc_code;     /* 24-bit DTC (derived from J1939 SPN/FMI) */
    uint8_t  status_mask;  /* Bit 0: testFailed, Bit 3: confirmedDTC */
    uint32_t spn;
    uint8_t  fmi;
    uint8_t  occurrence;
} UdsDtcRecord;

typedef struct {
    uint16_t engine_rpm;
    int16_t  coolant_temp_c;
    uint16_t oil_pressure_kpa;
    uint16_t battery_mv;
    uint8_t  safety_state; /* 0=NORMAL, 1=LIMP_HOME, 2=EMERGENCY_STOP */
} UdsLiveSnapshot;

typedef struct {
    uint8_t      session;
    bool         security_unlocked;
    bool         seed_requested;
    uint16_t     pending_seed;
    uint8_t      failed_key_attempts;
    UdsDtcRecord dtcs[UDS_MAX_DTCS];
    size_t       dtc_count;
} UdsServerState;

void uds_server_init(UdsServerState* srv);

/* Computes deterministic security key for ISO 14229 0x27 Seed/Key handshake */
uint16_t uds_compute_security_key(uint16_t seed);

/* Records or increments an active DTC in non-volatile simulated fault memory */
bool uds_record_dtc(UdsServerState* srv, uint32_t spn, uint8_t fmi, bool active);

/* Clears all DTCs (internal helper or triggered via UDS 0x14) */
void uds_clear_all_dtcs(UdsServerState* srv);

/* Processes a raw ISO 14229 UDS request PDU and writes response PDU (zero heap allocation) */
size_t uds_handle_request(UdsServerState* srv,
                          const UdsLiveSnapshot* live,
                          const uint8_t* req,
                          size_t req_len,
                          uint8_t* resp,
                          size_t resp_cap);

#ifdef __cplusplus
}
#endif

#endif /* VETRONICS_UDS_H */
