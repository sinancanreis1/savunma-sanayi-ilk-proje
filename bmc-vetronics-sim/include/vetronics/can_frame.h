#ifndef VETRONICS_CAN_FRAME_H
#define VETRONICS_CAN_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VET_CAN_MAX_DLC 8U

/* Standard 29-bit Extended CAN 2.0B frame (MISRA-C friendly fixed-width layout) */
typedef struct {
    uint32_t id;                   /* 29-bit identifier (bit 28..0) */
    uint8_t  dlc;                  /* Data Length Code: 0..8 */
    uint8_t  data[VET_CAN_MAX_DLC];
    uint64_t timestamp_ms;         /* Deterministic simulation timestamp */
    bool     is_extended;          /* True for J1939 (29-bit) */
} VetCanFrame;

/* Extracts 29-bit J1939 header fields from CAN ID */
static inline uint8_t vet_j1939_get_priority(uint32_t can_id) {
    return (uint8_t)((can_id >> 26U) & 0x07U);
}

static inline uint32_t vet_j1939_get_pgn(uint32_t can_id) {
    const uint32_t pf = (can_id >> 16U) & 0xFFU;
    const uint32_t ps = (can_id >> 8U) & 0xFFU;
    const uint32_t dp = (can_id >> 24U) & 0x03U;
    /* PDU1 (PF < 240): PS is Destination Address, excluded from PGN */
    if (pf < 240U) {
        return (dp << 16U) | (pf << 8U);
    }
    /* PDU2 (PF >= 240): broadcast, PS is Group Extension included in PGN */
    return (dp << 16U) | (pf << 8U) | ps;
}

static inline uint8_t vet_j1939_get_sa(uint32_t can_id) {
    return (uint8_t)(can_id & 0xFFU);
}

static inline uint32_t vet_j1939_build_id(uint8_t priority, uint32_t pgn, uint8_t sa) {
    return (((uint32_t)(priority & 0x07U)) << 26U) |
           ((pgn & 0x3FFFFU) << 8U) |
           ((uint32_t)sa);
}

#ifdef __cplusplus
}
#endif

#endif /* VETRONICS_CAN_FRAME_H */
