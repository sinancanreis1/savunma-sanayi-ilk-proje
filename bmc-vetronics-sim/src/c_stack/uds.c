#include "vetronics/uds.h"

#include <string.h>

static size_t write_nrc(uint8_t sid, uint8_t nrc, uint8_t* resp, size_t cap) {
    if (cap < 3U) {
        return 0U;
    }
    resp[0] = UDS_SID_NEGATIVE_RESPONSE;
    resp[1] = sid;
    resp[2] = nrc;
    return 3U;
}

void uds_server_init(UdsServerState* srv) {
    if (srv == NULL) {
        return;
    }
    memset(srv, 0, sizeof(*srv));
    srv->session = UDS_SESSION_DEFAULT;
    srv->security_unlocked = false;
    srv->pending_seed = 0x5A3CU;
}

uint16_t uds_compute_security_key(uint16_t seed) {
    /* Deterministic OEM-style seed-to-key transformation (XOR + bit rotation) */
    const uint16_t mixed = (uint16_t)(seed ^ 0xA5C3U);
    return (uint16_t)(((mixed << 5U) | (mixed >> 11U)) + 0x1357U);
}

bool uds_record_dtc(UdsServerState* srv, uint32_t spn, uint8_t fmi, bool active) {
    if (srv == NULL) {
        return false;
    }
    /* Encode 24-bit ISO 14229 DTC code from J1939 SPN + FMI */
    const uint32_t dtc_code = ((spn & 0x7FFFFU) << 5U) | ((uint32_t)(fmi & 0x1FU));

    for (size_t i = 0U; i < srv->dtc_count; ++i) {
        if (srv->dtcs[i].dtc_code == dtc_code) {
            if (active) {
                srv->dtcs[i].status_mask |= 0x09U; /* testFailed + confirmedDTC */
                if (srv->dtcs[i].occurrence < 126U) {
                    srv->dtcs[i].occurrence++;
                }
            } else {
                srv->dtcs[i].status_mask &= (uint8_t)(~0x01U); /* Clear active bit, keep confirmed */
            }
            return true;
        }
    }

    if (!active || (srv->dtc_count >= UDS_MAX_DTCS)) {
        return false;
    }

    UdsDtcRecord* rec = &srv->dtcs[srv->dtc_count++];
    rec->dtc_code = dtc_code;
    rec->status_mask = 0x09U;
    rec->spn = spn;
    rec->fmi = fmi;
    rec->occurrence = 1U;
    return true;
}

void uds_clear_all_dtcs(UdsServerState* srv) {
    if (srv == NULL) {
        return;
    }
    srv->dtc_count = 0U;
    memset(srv->dtcs, 0, sizeof(srv->dtcs));
}

size_t uds_handle_request(UdsServerState* srv,
                          const UdsLiveSnapshot* live,
                          const uint8_t* req,
                          size_t req_len,
                          uint8_t* resp,
                          size_t resp_cap) {
    if ((srv == NULL) || (live == NULL) || (req == NULL) || (resp == NULL) || (req_len == 0U)) {
        return 0U;
    }

    const uint8_t sid = req[0];

    /* 0x10 DiagnosticSessionControl */
    if (sid == UDS_SID_DIAG_SESSION_CTRL) {
        if (req_len != 2U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        const uint8_t sub = req[1] & 0x7FU;
        if ((sub != UDS_SESSION_DEFAULT) && (sub != UDS_SESSION_EXTENDED)) {
            return write_nrc(sid, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED, resp, resp_cap);
        }
        srv->session = sub;
        if (sub == UDS_SESSION_DEFAULT) {
            srv->security_unlocked = false;
            srv->seed_requested = false;
        }
        if (resp_cap < 6U) {
            return 0U;
        }
        resp[0] = (uint8_t)(sid + 0x40U);
        resp[1] = sub;
        /* P2Server_max = 50ms (0x0032), P2*Server_max = 5000ms (0x01F4) */
        resp[2] = 0x00U; resp[3] = 0x32U;
        resp[4] = 0x01U; resp[5] = 0xF4U;
        return 6U;
    }

    /* 0x3E TesterPresent */
    if (sid == UDS_SID_TESTER_PRESENT) {
        if (req_len != 2U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        if (resp_cap < 2U) {
            return 0U;
        }
        resp[0] = (uint8_t)(sid + 0x40U);
        resp[1] = 0x00U;
        return 2U;
    }

    /* 0x27 SecurityAccess (Level 1: 0x01 RequestSeed, 0x02 SendKey) */
    if (sid == UDS_SID_SECURITY_ACCESS) {
        if (srv->session != UDS_SESSION_EXTENDED) {
            return write_nrc(sid, UDS_NRC_CONDITIONS_NOT_CORRECT, resp, resp_cap);
        }
        if (req_len < 2U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        const uint8_t sub = req[1];
        if (sub == 0x01U) {
            if (req_len != 2U) {
                return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
            }
            if (resp_cap < 4U) {
                return 0U;
            }
            resp[0] = (uint8_t)(sid + 0x40U);
            resp[1] = 0x01U;
            if (srv->security_unlocked) {
                /* ISO 14229: return seed 0x0000 when already unlocked */
                srv->seed_requested = false;
                resp[2] = 0x00U;
                resp[3] = 0x00U;
            } else {
                /* Non-linear LFSR-style step (demo only; production ISO/SAE 21434 requires HSM CSPRNG) */
                uint16_t s = (uint16_t)(srv->pending_seed ^ (srv->pending_seed << 7U));
                s = (uint16_t)(s ^ (s >> 9U));
                s = (uint16_t)(s ^ (s << 8U));
                srv->pending_seed = (s == 0U) ? 0x4B2AU : s;
                srv->seed_requested = true;
                resp[2] = (uint8_t)((srv->pending_seed >> 8U) & 0xFFU);
                resp[3] = (uint8_t)(srv->pending_seed & 0xFFU);
            }
            return 4U;
        }
        if (sub == 0x02U) {
            if (req_len != 4U) {
                return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
            }
            if (!srv->seed_requested) {
                /* ISO 14229: SendKey without a preceding RequestSeed must fail with NRC 0x24 */
                return write_nrc(sid, UDS_NRC_REQUEST_SEQUENCE_ERROR, resp, resp_cap);
            }
            if (srv->failed_key_attempts >= 3U) {
                return write_nrc(sid, UDS_NRC_EXCEEDED_NUMBER_OF_ATTEMPTS, resp, resp_cap);
            }
            /* Single-use seed prevents replay across attempts */
            srv->seed_requested = false;
            const uint16_t supplied_key = (uint16_t)(((uint16_t)req[2] << 8U) | (uint16_t)req[3]);
            const uint16_t expected_key = uds_compute_security_key(srv->pending_seed);
            if (supplied_key != expected_key) {
                srv->failed_key_attempts++;
                return write_nrc(sid, UDS_NRC_INVALID_KEY, resp, resp_cap);
            }
            srv->security_unlocked = true;
            srv->failed_key_attempts = 0U;
            if (resp_cap < 2U) {
                return 0U;
            }
            resp[0] = (uint8_t)(sid + 0x40U);
            resp[1] = 0x02U;
            return 2U;
        }
        return write_nrc(sid, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED, resp, resp_cap);
    }

    /* 0x22 ReadDataByIdentifier */
    if (sid == UDS_SID_READ_DATA_BY_ID) {
        if (req_len != 3U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        const uint16_t did = (uint16_t)(((uint16_t)req[1] << 8U) | (uint16_t)req[2]);
        if (resp_cap < 24U) {
            return 0U;
        }
        resp[0] = (uint8_t)(sid + 0x40U);
        resp[1] = req[1];
        resp[2] = req[2];

        switch (did) {
            case UDS_DID_VIN: {
                static const char kVin[] = "BMC-ALTAY-VET-001";
                const size_t len = sizeof(kVin) - 1U;
                memcpy(&resp[3], kVin, len);
                return 3U + len;
            }
            case UDS_DID_SW_VERSION: {
                static const char kVer[] = "BMCPWR-ECU-1.0.0";
                const size_t len = sizeof(kVer) - 1U;
                memcpy(&resp[3], kVer, len);
                return 3U + len;
            }
            case UDS_DID_ENGINE_RPM:
                resp[3] = (uint8_t)((live->engine_rpm >> 8U) & 0xFFU);
                resp[4] = (uint8_t)(live->engine_rpm & 0xFFU);
                return 5U;
            case UDS_DID_COOLANT_TEMP:
                resp[3] = (uint8_t)(live->coolant_temp_c + 40);
                return 4U;
            case UDS_DID_OIL_PRESSURE:
                resp[3] = (uint8_t)((live->oil_pressure_kpa >> 8U) & 0xFFU);
                resp[4] = (uint8_t)(live->oil_pressure_kpa & 0xFFU);
                return 5U;
            case UDS_DID_BATT_VOLTAGE:
                resp[3] = (uint8_t)((live->battery_mv >> 8U) & 0xFFU);
                resp[4] = (uint8_t)(live->battery_mv & 0xFFU);
                return 5U;
            case UDS_DID_SAFETY_STATE:
                resp[3] = live->safety_state;
                return 4U;
            default:
                return write_nrc(sid, UDS_NRC_REQUEST_OUT_OF_RANGE, resp, resp_cap);
        }
    }

    /* 0x19 ReadDTCInformation (Sub-function 0x02: reportDTCByStatusMask) */
    if (sid == UDS_SID_READ_DTC_INFO) {
        if (req_len != 3U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        if (req[1] != 0x02U) {
            return write_nrc(sid, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED, resp, resp_cap);
        }
        const uint8_t mask = req[2];
        if (resp_cap < 3U) {
            return 0U;
        }
        resp[0] = (uint8_t)(sid + 0x40U);
        resp[1] = 0x02U;
        resp[2] = 0x09U; /* Availability mask */
        size_t pos = 3U;
        for (size_t i = 0U; i < srv->dtc_count; ++i) {
            if ((srv->dtcs[i].status_mask & mask) != 0U) {
                if ((pos + 4U) > resp_cap) {
                    break;
                }
                const uint32_t code = srv->dtcs[i].dtc_code;
                resp[pos++] = (uint8_t)((code >> 16U) & 0xFFU);
                resp[pos++] = (uint8_t)((code >> 8U) & 0xFFU);
                resp[pos++] = (uint8_t)(code & 0xFFU);
                resp[pos++] = srv->dtcs[i].status_mask;
            }
        }
        return pos;
    }

    /* 0x14 ClearDiagnosticInformation (Requires SecurityAccess Unlocked!) */
    if (sid == UDS_SID_CLEAR_DTC) {
        if (req_len != 4U) {
            return write_nrc(sid, UDS_NRC_INCORRECT_MESSAGE_LENGTH, resp, resp_cap);
        }
        if (!srv->security_unlocked) {
            return write_nrc(sid, UDS_NRC_SECURITY_ACCESS_DENIED, resp, resp_cap);
        }
        uds_clear_all_dtcs(srv);
        if (resp_cap < 1U) {
            return 0U;
        }
        resp[0] = (uint8_t)(sid + 0x40U);
        return 1U;
    }

    return write_nrc(sid, UDS_NRC_SERVICE_NOT_SUPPORTED, resp, resp_cap);
}
