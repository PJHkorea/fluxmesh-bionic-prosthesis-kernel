%%writefile fluxmesh_intent_bridge.h
/**
 * @file fluxmesh_intent_bridge.h
 * @brief Lock-free ascending-to-descending intent bridge with ping-pong double buffering and O(1) CRC8.
 * @details Transfers decoded sEMG grasp intent (mode, alive channels, base torque, confidence)
 *          from the ascending sEMG layer to the descending 3D tactile slip-torque kernel
 *          without locks, heap allocation, or frame tearing.
 * @warning Compile with -O2 or -O3. Do not use -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#ifndef FLUXMESH_INTENT_BRIDGE_H
#define FLUXMESH_INTENT_BRIDGE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "fluxmesh_emg_intent_mapper.h"

#define INTENT_SYNC_HEADER      0xAA55U
#define INTENT_STATUS_NOMINAL   0x00U
#define INTENT_STATUS_FAILSAFE  0xFFU

/* J1850 256-byte branchless CRC8 lookup table */
static const uint8_t intent_crc8_table[256] = {
    0x00,0x1D,0x3A,0x27,0x74,0x69,0x4E,0x53,0xE8,0xF5,0xD2,0xCF,0x9C,0x81,0xA6,0xBB,
    0xCD,0xD0,0xF7,0xEA,0xB9,0xA4,0x83,0x9E,0x25,0x38,0x1F,0x02,0x51,0x4C,0x6B,0x76,
    0x87,0x9A,0xBD,0xA0,0xF3,0xEE,0xC9,0xD4,0x6F,0x72,0x55,0x48,0x1B,0x06,0x21,0x3C,
    0x4A,0x57,0x70,0x6D,0x3E,0x23,0x04,0x19,0xA2,0xBF,0x98,0x85,0xD6,0xCB,0xEC,0xF1,
    0x13,0x0E,0x29,0x34,0x67,0x7A,0x5D,0x40,0xFB,0xE6,0xC1,0xDC,0x8F,0x92,0xB5,0xA8,
    0xDE,0xC3,0xE4,0xF9,0xAA,0xB7,0x90,0x8D,0x36,0x2B,0x0C,0x11,0x42,0x5F,0x78,0x65,
    0x94,0x89,0xAE,0xB3,0xE0,0xFD,0xDA,0xC7,0x7C,0x61,0x46,0x5B,0x08,0x15,0x32,0x2F,
    0x59,0x44,0x63,0x7E,0x2D,0x30,0x17,0x0A,0xB1,0xAC,0x8B,0x96,0xC5,0xD8,0xFF,0xE2,
    0x26,0x3B,0x1C,0x01,0x52,0x4F,0x68,0x75,0xCE,0xD3,0xF4,0xE9,0xBA,0xA7,0x80,0x9D,
    0xEB,0xF6,0xD1,0xCC,0x9F,0x82,0xA5,0xB8,0x03,0x1E,0x39,0x24,0x77,0x6A,0x4D,0x50,
    0xA1,0xBC,0x9B,0x86,0xD5,0xC8,0xEF,0xF2,0x49,0x54,0x73,0x6E,0x3D,0x20,0x07,0x1A,
    0x6C,0x71,0x56,0x4B,0x18,0x05,0x22,0x3F,0x84,0x99,0xBE,0xA3,0xF0,0xED,0xCA,0xD7,
    0x35,0x28,0x0F,0x12,0x41,0x5C,0x7B,0x66,0xDD,0xC0,0xE7,0xFA,0xA9,0xB4,0x93,0x8E,
    0xF8,0xE5,0xC2,0xDF,0x8C,0x91,0xB6,0xAB,0x10,0x0D,0x2A,0x37,0x64,0x79,0x5E,0x43,
    0xB2,0xAF,0x88,0x95,0xC6,0xDB,0xFC,0xE1,0x5A,0x47,0x60,0x7D,0x2E,0x33,0x14,0x09,
    0x7F,0x62,0x45,0x58,0x0B,0x16,0x31,0x2C,0x97,0x8A,0xAD,0xB0,0xE3,0xFE,0xD9,0xC4
};

/**
 * @brief Computes J1850 CRC8 checksum in O(1) per byte via lookup table.
 */
static inline uint8_t calc_intent_crc8(const volatile uint8_t* data, size_t len) {
    uint8_t crc = 0x00U;
    for (size_t i = 0; i < len; ++i) {
        crc = intent_crc8_table[crc ^ data[i]];
    }
    return crc;
}

/**
 * @struct IntentPacket
 * @brief Packed 25-byte binary frame preserving strict 32-bit field alignment.
 */
#pragma pack(push, 1)
typedef struct {
    uint16_t sync;                  /**< Offset 0: Sync header (0xAA55) */
    uint8_t  active_mode;           /**< Offset 2: Decoded grasp synergy mode (0..3) */
    uint8_t  alive_channels;        /**< Offset 3: Surviving sEMG electrode count */
    uint8_t  status;                /**< Offset 4: 0x00 nominal, 0xFF fail-safe isolated */
    uint8_t  reserved[3];           /**< Offset 5..7: Explicit 32-bit alignment padding */
    uint32_t sequence;              /**< Offset 8..11: Monotonic packet counter */
    float    target_base_torque_nm; /**< Offset 12..15: Base actuator torque command (Nm) */
    float    confidence;            /**< Offset 16..19: Normalized synergy confidence [0, 1] */
    float    reserved_f32;          /**< Offset 20..23: Reserved telemetry slot (0.0f) */
    uint8_t  crc8;                  /**< Offset 24: J1850 CRC8 integrity checksum */
} IntentPacket;
#pragma pack(pop)

/* Lock-free ping-pong double buffer state */
static volatile IntentPacket g_intent_ping_pong[2];
static volatile uint8_t g_intent_active_idx = 0U;
static uint32_t g_intent_tx_seq = 0U;

/**
 * @brief Producer (Ascending sEMG Core): serializes intent, signs CRC8, and flips buffer atomically.
 * @param intent Decoded output from fluxmesh_emg_map_intent().
 */
static inline void fluxmesh_intent_bridge_publish(const EmgIntentOutput* const intent) {
    uint8_t back_idx = g_intent_active_idx ^ 1U;
    volatile IntentPacket* const pkt = &g_intent_ping_pong[back_idx];

    bool is_healthy = (intent != NULL)
                   && (intent->alive_channels >= EMG_MIN_ALIVE_CHANNELS)
                   && (intent->target_base_torque_nm == intent->target_base_torque_nm);

    pkt->sync           = INTENT_SYNC_HEADER;
    pkt->active_mode    = is_healthy ? intent->active_mode : 0U;
    pkt->alive_channels = (intent != NULL) ? intent->alive_channels : 0U;
    pkt->status         = is_healthy ? INTENT_STATUS_NOMINAL : INTENT_STATUS_FAILSAFE;
    pkt->reserved[0]    = 0U;
    pkt->reserved[1]    = 0U;
    pkt->reserved[2]    = 0U;
    pkt->sequence       = g_intent_tx_seq++;

    pkt->target_base_torque_nm = is_healthy ? intent->target_base_torque_nm : 0.0f;
    pkt->confidence            = is_healthy ? intent->confidence : 0.0f;
    pkt->reserved_f32          = 0.0f;

    pkt->crc8 = calc_intent_crc8((const volatile uint8_t*)pkt, sizeof(IntentPacket) - 1U);

    /* Enforce compiler memory barrier prior to atomic ping-pong buffer swap */
    __asm__ volatile("" ::: "memory");
    g_intent_active_idx = back_idx;
}

/**
 * @brief Consumer (Descending Tactile Torque Core): reads snapshot and verifies CRC8 in O(1).
 * @param out_intent Destination struct populated on valid frame; zeroed on corruption/fail-safe.
 * @param out_seq Optional pointer to store verified packet sequence number (can be NULL).
 * @return true if frame passed header, CRC8, and health checks; false otherwise.
 */
static inline bool fluxmesh_intent_bridge_consume(
    EmgIntentOutput* const out_intent,
    uint32_t* const out_seq
) {
    if (out_intent == NULL) {
        return false;
    }

    uint8_t read_idx = g_intent_active_idx;
    __asm__ volatile("" ::: "memory");

    /* Copy 25-byte snapshot into local non-volatile struct */
    IntentPacket snap;
    const volatile uint8_t* src = (const volatile uint8_t*)&g_intent_ping_pong[read_idx];
    uint8_t* dst = (uint8_t*)&snap;
    for (size_t i = 0; i < sizeof(IntentPacket); ++i) {
        dst[i] = src[i];
    }

    uint8_t expected_crc = calc_intent_crc8((const volatile uint8_t*)&snap, sizeof(IntentPacket) - 1U);
    bool valid = (snap.sync == INTENT_SYNC_HEADER)
              && (expected_crc == snap.crc8)
              && (snap.status == INTENT_STATUS_NOMINAL)
              && (snap.target_base_torque_nm == snap.target_base_torque_nm);

    if (valid) {
        out_intent->active_mode           = snap.active_mode;
        out_intent->alive_channels        = snap.alive_channels;
        out_intent->target_base_torque_nm = snap.target_base_torque_nm;
        out_intent->confidence            = snap.confidence;
        if (out_seq != NULL) {
            *out_seq = snap.sequence;
        }
        return true;
    }

    /* Fail-safe zero torque on corrupted frame or isolated sEMG array */
    out_intent->active_mode           = 0U;
    out_intent->alive_channels        = snap.alive_channels;
    out_intent->target_base_torque_nm = 0.0f;
    out_intent->confidence            = 0.0f;
    return false;
}

#endif /* FLUXMESH_INTENT_BRIDGE_H */
