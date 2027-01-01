/* %%writefile sensory_feedback_port.c */
/**
 * @file sensory_feedback_port.c
 * @brief Charge-Balanced Biphasic TENS Sensory Feedback Safety Interlock & Shadow Bridge.
 * @details Maps 48-Ch 3D tactile contact pressure and incipient slip vectors into
 *          non-blocking, charge-balanced biphasic transcutaneous electrical nerve
 *          stimulation (TENS) commands via a 16-byte lock-free shadow packet bridge:
 *          1. Word-Aligned 16-Byte TactileShadowPacket (0x55AA sync + J1850 CRC8).
 *          2. Lock-Free Ping-Pong Double Buffer with compiler memory barriers.
 *          3. Symmetric Biphasic Waveform (+I 1ms -> 0mA 1ms -> -I 1ms) -> Zero Net DC Charge.
 *          4. Mid-Pulse Cathodic Balance Completion on CRC8 corruption or Mode 0 release.
 *          5. Cumulative Net-Charge Drift Fuse (Permanent E-Stop if |Q_net| > 2.0 uC).
 *
 * Compile & Run (Host SIL Verification):
 *   gcc -O3 -std=c11 -Wall -Wextra examples/sensory_feedback_port.c -lm -o tens_sil && ./tens_sil
 *
 * @warning Compile with -O2 or -O3. Never use -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ========================================================================== */
/* Medical Safety Constants & Shadow Bridge Definitions                       */
/* ========================================================================== */
#define TENS_SHADOW_SYNC_HEADER   0x55AAU
#define TENS_MAX_CURRENT_MA       15.0f   /* Hard physiological ceiling (15 mA) */
#define TENS_MIN_FREQ_HZ          5.0f    /* Base contact pulse rate (5 Hz) */
#define TENS_MAX_FREQ_HZ          50.0f   /* Max slip-alert pulse rate (50 Hz) */
#define TENS_CONTACT_THRESH       8.0f    /* Minimum tactile pressure to initiate feedback */
#define TENS_PRESSURE_FULL_SCALE  60.0f   /* Tactile pressure mapping to 15.0 mA */
#define TENS_NET_CHARGE_FUSE_UC   2.0f    /* Max allowed DC charge imbalance (2.0 uC) */
#define TENS_BLANKING_HOLD_MS     5U      /* Post-pulse sEMG artifact blanking window (5 ms) */
#define TENS_SHADOW_TIMEOUT_MS    30U     /* Max allowed stale interval (~3x 100 Hz tx period) */


/* 16-Byte Word-Aligned Shadow Telemetry Packet (Zero HardFault risk on Cortex-M/RISC-V) */
typedef struct __attribute__((aligned(4))) {
    uint16_t sync;            /* Offset 0..1:   0x55AA sync header */
    uint8_t  active_mode;     /* Offset 2:      Grasp mode (0 = open/release, 1..3 = active) */
    uint8_t  contact_mask;    /* Offset 3:      5-bit digit contact mask (0x01..0x1F) */
    float    peak_pressure;   /* Offset 4..7:   Max fingertip normal pressure */
    float    max_slip_score;  /* Offset 8..11:  Max tangential slip metric */
    uint16_t seq_num;         /* Offset 12..13: Rolling packet counter */
    uint8_t  reserved;        /* Offset 14:     Explicit alignment padding */
    uint8_t  crc8;            /* Offset 15:     J1850 CRC8 over bytes 0..14 */
} TactileShadowPacket;

_Static_assert(sizeof(TactileShadowPacket) == 16U, "TactileShadowPacket must be exactly 16 bytes");

/* J1850 256-byte branchless CRC8 lookup table */
static const uint8_t tens_crc8_table[256] = {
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

static inline uint8_t tens_calc_crc8(const volatile uint8_t *data, size_t len) {
    uint8_t crc = 0x00U;
    for (size_t i = 0U; i < len; ++i) {
        crc = tens_crc8_table[crc ^ data[i]];
    }
    return crc;
}

/* Lock-Free Ping-Pong Shadow Bridge State */
static volatile TactileShadowPacket g_tens_shadow_buf[2];
static volatile uint8_t             g_tens_shadow_active_idx = 0U;
static uint16_t                     g_tens_shadow_tx_seq = 0U;

/**
 * @brief Hot-Path Producer: Publishes 16-byte tactile snapshot without blocking.
 */
static inline void fluxmesh_tens_shadow_publish(
    uint8_t active_mode,
    uint8_t contact_mask,
    float peak_pressure,
    float max_slip_score
) {
    uint8_t back_idx = g_tens_shadow_active_idx ^ 1U;
    volatile TactileShadowPacket *const pkt = &g_tens_shadow_buf[back_idx];

    pkt->sync           = TENS_SHADOW_SYNC_HEADER;
    pkt->active_mode    = active_mode;
    pkt->contact_mask   = contact_mask;
    pkt->peak_pressure  = peak_pressure;
    pkt->max_slip_score = max_slip_score;
    pkt->seq_num        = g_tens_shadow_tx_seq++;
    pkt->reserved       = 0U;
    pkt->crc8           = tens_calc_crc8((const volatile uint8_t *)pkt, sizeof(TactileShadowPacket) - 1U);

    __asm__ volatile("" ::: "memory");
    g_tens_shadow_active_idx = back_idx;
}


/**
 * @brief Non-Intrusive 2-MCU Wire Serializer: Packs a 16-byte CRC8 frame into
 *        a UART/SPI DMA TX buffer without coupling to any vendor HAL.
 */
static inline void fluxmesh_tens_shadow_pack_tx(
    uint8_t out_wire_buf[16],
    uint8_t active_mode,
    uint8_t contact_mask,
    float peak_pressure,
    float max_slip_score,
    uint16_t *const io_seq
) {
    if ((out_wire_buf == NULL) || (io_seq == NULL)) {
        return;
    }
    TactileShadowPacket frame = {
        .sync           = TENS_SHADOW_SYNC_HEADER,
        .active_mode    = active_mode,
        .contact_mask   = contact_mask,
        .peak_pressure  = peak_pressure,
        .max_slip_score = max_slip_score,
        .seq_num        = (*io_seq)++,
        .reserved       = 0U,
        .crc8           = 0U
    };
    frame.crc8 = tens_calc_crc8((const volatile uint8_t *)&frame, sizeof(TactileShadowPacket) - 1U);
    __builtin_memcpy(out_wire_buf, &frame, sizeof(TactileShadowPacket));
}


/**
 * @brief Shadow Consumer: Reads latest 16-byte snapshot and verifies CRC8 & NaN safety.
 */
static inline bool fluxmesh_tens_shadow_consume(TactileShadowPacket *const out_pkt) {
    if (out_pkt == NULL) {
        return false;
    }

    uint8_t read_idx = g_tens_shadow_active_idx;
    __asm__ volatile("" ::: "memory");

    const volatile uint8_t *src = (const volatile uint8_t *)&g_tens_shadow_buf[read_idx];
    uint8_t *dst = (uint8_t *)out_pkt;
    for (size_t i = 0U; i < sizeof(TactileShadowPacket); ++i) {
        dst[i] = src[i];
    }

    uint8_t expected_crc = tens_calc_crc8((const volatile uint8_t *)out_pkt, sizeof(TactileShadowPacket) - 1U);
    bool healthy = (out_pkt->sync == TENS_SHADOW_SYNC_HEADER)
                && (expected_crc == out_pkt->crc8)
                && (out_pkt->peak_pressure == out_pkt->peak_pressure)
                && (out_pkt->max_slip_score == out_pkt->max_slip_score);

    if (!healthy) {
        out_pkt->active_mode    = 0U;
        out_pkt->contact_mask   = 0U;
        out_pkt->peak_pressure  = 0.0f;
        out_pkt->max_slip_score = 0.0f;
        return false;
    }
    return true;
}

/* ========================================================================== */
/* Charge-Balanced Biphasic State Machine                                     */
/* ========================================================================== */
typedef enum {
    TENS_PHASE_IDLE       = 0U,
    TENS_PHASE_ANODIC     = 1U, /* +I_ma for 1 ms */
    TENS_PHASE_INTERPHASE = 2U, /*  0 mA for 1 ms (charge-separation gap) */
    TENS_PHASE_CATHODIC   = 3U, /* -I_ma for 1 ms (exact charge balance) */
    TENS_PHASE_REFRACTORY = 4U  /* Cooldown until next inter-pulse interval */
} TensPhase;

typedef struct {
    TensPhase phase;
    float     locked_amp_ma;      /* Amplitude locked across anodic & cathodic phases */
    float     net_charge_uc;      /* Running integral of Q = sum(I_ma * 1ms) in uC */
    uint16_t  refractory_rem_ms;  /* Remaining inter-pulse interval (ms) */
    uint8_t   blanking_rem_ms;    /* Remaining sEMG crosstalk blanking counter (ms) */
    bool      fault_latched;      /* Permanent safety lockout on NaN or charge imbalance */

    /* Bridge freshness watchdog state (prevents stale packet stimulation) */
    uint16_t  last_rx_seq;        /* Last valid sequence number received from bridge */
    uint8_t   stale_ticks;        /* Consecutive 1 kHz ticks without a new sequence number */
    bool      has_rx_once;        /* True after initial valid packet reception */
} TensInterlockState;

typedef struct {
    float dac_current_ma;         /* Signed biphasic DAC command [-15.0f, +15.0f] mA */
    bool  emg_blanking_active;    /* True during pulse + 5 ms recovery to block sEMG artifacts */
    bool  fault_latched;          /* True if safety interlock tripped */
} TensStimOutput;


static inline float tens_clamp_f32(float x, float lo, float hi) {
    x = (x < lo) ? lo : x;
    return (x > hi) ? hi : x;
}

static inline float tens_abs_f32(float x) {
    return (x < 0.0f) ? -x : x;
}

static inline void fluxmesh_tens_init(TensInterlockState *const st) {
    st->phase             = TENS_PHASE_IDLE;
    st->locked_amp_ma     = 0.0f;
    st->net_charge_uc     = 0.0f;
    st->refractory_rem_ms = 0U;
    st->blanking_rem_ms   = 0U;
    st->fault_latched     = false;
    st->last_rx_seq       = 0U;
    st->stale_ticks       = 0U;
    st->has_rx_once       = false;
}


static inline TensStimOutput fluxmesh_tens_step(
    TensInterlockState *const st,
    float peak_pressure,
    float max_slip,
    bool enable
) {
    TensStimOutput out = { 0.0f, false, st->fault_latched };

    /* 1. Hard NaN / Infinite Input Guard -> Permanent Safety Lockout */
    if ((peak_pressure != peak_pressure) || (max_slip != max_slip) ||
        (peak_pressure > 1e6f) || (peak_pressure < -1e6f) ||
        (max_slip > 1e6f) || (max_slip < -1e6f)) {
        st->fault_latched = true;
    }

    /* 2. Net DC Charge Imbalance Fuse (Checked after biphasic cycle completion) */
    if (((st->phase == TENS_PHASE_IDLE) || (st->phase == TENS_PHASE_REFRACTORY)) &&
        (tens_abs_f32(st->net_charge_uc) > TENS_NET_CHARGE_FUSE_UC)) {
        st->fault_latched = true;
    }

    if (st->fault_latched || !enable) {
        /* Complete cathodic balance if disabled/corrupted mid-pulse before parking at 0.0 mA */
        if (!st->fault_latched && (st->phase == TENS_PHASE_ANODIC || st->phase == TENS_PHASE_INTERPHASE)) {
            st->phase = TENS_PHASE_CATHODIC;
        } else {
            st->phase          = TENS_PHASE_IDLE;
            st->locked_amp_ma  = 0.0f;
            out.dac_current_ma = 0.0f;
            out.fault_latched = st->fault_latched;
            return out;
        }
    }



    /* 3. Non-Blocking Biphasic State Machine (1 ms per state) */
    switch (st->phase) {
        case TENS_PHASE_IDLE: {
            if (peak_pressure >= TENS_CONTACT_THRESH) {
                float norm_p = (peak_pressure - TENS_CONTACT_THRESH) /
                               (TENS_PRESSURE_FULL_SCALE - TENS_CONTACT_THRESH);
                norm_p = tens_clamp_f32(norm_p, 0.0f, 1.0f);
                st->locked_amp_ma = tens_clamp_f32(1.5f + (norm_p * 13.5f), 0.0f, TENS_MAX_CURRENT_MA);

                float norm_s = tens_clamp_f32(max_slip * 0.5f, 0.0f, 1.0f);
                float freq_hz = TENS_MIN_FREQ_HZ + (norm_s * (TENS_MAX_FREQ_HZ - TENS_MIN_FREQ_HZ));
                uint16_t period_ms = (uint16_t)(1000.0f / freq_hz);
                st->refractory_rem_ms = (period_ms > 3U) ? (uint16_t)(period_ms - 3U) : 17U;

                out.dac_current_ma  = st->locked_amp_ma;
                st->net_charge_uc  += out.dac_current_ma * 1.0f;
                st->blanking_rem_ms = TENS_BLANKING_HOLD_MS;
                st->phase           = TENS_PHASE_INTERPHASE;
            }
            break;
        }

        case TENS_PHASE_INTERPHASE: {
            out.dac_current_ma  = 0.0f;
            st->blanking_rem_ms = TENS_BLANKING_HOLD_MS;
            st->phase           = TENS_PHASE_CATHODIC;
            break;
        }

        case TENS_PHASE_CATHODIC: {
            out.dac_current_ma  = -st->locked_amp_ma;
            st->net_charge_uc  += out.dac_current_ma * 1.0f;
            st->blanking_rem_ms = TENS_BLANKING_HOLD_MS;
            st->phase           = TENS_PHASE_REFRACTORY;
            break;
        }

        case TENS_PHASE_REFRACTORY: {
            out.dac_current_ma = 0.0f;
            if (st->refractory_rem_ms > 0U) {
                st->refractory_rem_ms--;
            }
            if (st->refractory_rem_ms == 0U) {
                st->locked_amp_ma = 0.0f;
                st->phase         = TENS_PHASE_IDLE;
            }
            break;
        }

        default:
            st->fault_latched = true;
            break;
    }

    /* 4. Update sEMG Crosstalk Blanking Window */
    if ((out.dac_current_ma != 0.0f) || (st->phase == TENS_PHASE_INTERPHASE) || (st->blanking_rem_ms > 0U)) {
        out.emg_blanking_active = true;
        if ((out.dac_current_ma == 0.0f) && (st->phase != TENS_PHASE_INTERPHASE) && (st->blanking_rem_ms > 0U)) {
            st->blanking_rem_ms--;
        }
    }

    out.fault_latched = st->fault_latched;
    return out;
}

/**
 * @brief Convenience 1 kHz Shadow Tick: Consumes 16-byte bridge packet, enforces
 *        sequence-number freshness watchdog, and steps the charge-balanced TENS FSM.
 */
static inline TensStimOutput fluxmesh_tens_shadow_tick(TensInterlockState *const st) {
    TactileShadowPacket pkt;
    bool valid = fluxmesh_tens_shadow_consume(&pkt);

    /* Bridge freshness watchdog: track monotonic sequence updates */
    if (valid && (!st->has_rx_once || (pkt.seq_num != st->last_rx_seq))) {
        st->last_rx_seq = pkt.seq_num;
        st->stale_ticks = 0U;
        st->has_rx_once = true;
    } else if (st->stale_ticks < 255U) {
        st->stale_ticks++;
    }

    bool fresh  = st->has_rx_once && (st->stale_ticks <= TENS_SHADOW_TIMEOUT_MS);
    bool enable = valid && fresh && (pkt.active_mode > 0U) && (pkt.contact_mask != 0U);

    return fluxmesh_tens_step(st, pkt.peak_pressure, pkt.max_slip_score, enable);
}


/* ========================================================================== */
/* Self-Contained Host SIL & Medical Safety Verification Suite                */
/* ========================================================================== */
#ifndef SENSORY_FEEDBACK_NO_MAIN
#include <stdio.h>
#include <assert.h>

int main(void) {
    printf("=== FluxMesh Charge-Balanced TENS Sensory Feedback Verification ===\n\n");

    TensInterlockState tens;
    fluxmesh_tens_init(&tens);

    /* [TEST 1] Below contact threshold -> Zero output, no blanking */
    TensStimOutput o0 = fluxmesh_tens_step(&tens, 3.0f, 0.0f, true);
    assert(o0.dac_current_ma == 0.0f && !o0.emg_blanking_active && !o0.fault_latched);
    printf("[PASS] Test 1: Sub-threshold contact (3.0 < 8.0) gated -> 0.00 mA\n");

    /* [TEST 2] Full Biphasic Pulse Cycle (+I -> 0 -> -I) & Exact Zero Net Charge */
    TensStimOutput p1 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true);
    TensStimOutput p2 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true);
    TensStimOutput p3 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true);
    assert(p1.dac_current_ma > 8.0f && p1.dac_current_ma <= 15.0f);
    assert(p2.dac_current_ma == 0.0f);
    assert(tens_abs_f32(p1.dac_current_ma + p3.dac_current_ma) < 1e-6f);
    assert(tens_abs_f32(tens.net_charge_uc) < 1e-6f);
    assert(p3.emg_blanking_active);
    printf("[PASS] Test 2: Biphasic pulse (+%.2f / 0 / %.2f mA) -> Net DC Charge: %.6f uC\n",
           p1.dac_current_ma, p3.dac_current_ma, tens.net_charge_uc);

    /* [TEST 3] Hard Amplitude Clamp (15.0 mA) & Slip Frequency Modulation (50 Hz -> 20 ms) */
    fluxmesh_tens_init(&tens);
    TensStimOutput hi = fluxmesh_tens_step(&tens, 500.0f, 5.0f, true);
    assert(hi.dac_current_ma == TENS_MAX_CURRENT_MA);
    assert(tens.refractory_rem_ms == 17U);
    printf("[PASS] Test 3: Over-pressure clamped to %.1f mA & High-slip modulated to 50 Hz (20 ms)\n",
           hi.dac_current_ma);

    /* [TEST 4] Net DC Charge Drift Fuse & NaN Fault Lockout */
    fluxmesh_tens_init(&tens);
    tens.net_charge_uc = 2.5f;
    TensStimOutput f1 = fluxmesh_tens_step(&tens, 30.0f, 0.0f, true);
    assert(f1.fault_latched && f1.dac_current_ma == 0.0f);

    fluxmesh_tens_init(&tens);
    TensStimOutput f2 = fluxmesh_tens_step(&tens, 0.0f / 0.0f, 0.0f, true);
    assert(f2.fault_latched && f2.dac_current_ma == 0.0f);
    printf("[PASS] Test 4: DC Charge Drift Fuse (>2.0 uC) & NaN fault latched permanent 0.00 mA E-Stop\n");

    /* [TEST 5 & 6] 16-Byte Shadow Bridge + Mid-Pulse CRC8 Corruption Cathodic Balance Recovery */
    fluxmesh_tens_init(&tens);
    fluxmesh_tens_shadow_publish(1U, 0x03U, 34.0f, 0.5f); /* Valid Mode 1 contact */
    TensStimOutput s1 = fluxmesh_tens_shadow_tick(&tens);    /* Delivers +8.25 mA anodic */
    assert(s1.dac_current_ma > 8.0f);

    /* Inject 1-bit EMI corruption into active shadow buffer mid-pulse */
    g_tens_shadow_buf[g_tens_shadow_active_idx].peak_pressure = 999.0f;
    TensStimOutput s2 = fluxmesh_tens_shadow_tick(&tens);    /* Must complete -8.25 mA cathodic balance! */
    TensStimOutput s3 = fluxmesh_tens_shadow_tick(&tens);    /* Then safely park at 0.00 mA */
    assert(tens_abs_f32(s1.dac_current_ma + s2.dac_current_ma) < 1e-6f);
    assert(tens_abs_f32(tens.net_charge_uc) < 1e-6f);
    assert(s3.dac_current_ma == 0.0f);
    printf("[PASS] Test 5 & 6: 16B Shadow CRC8 EMI corruption completed cathodic balance (%.6f uC) -> 0.00 mA\n",
           tens.net_charge_uc);

    /* [TEST 7] Bridge Freshness Watchdog Timeout (Stale Packet Cutoff + Charge Balance) */
    fluxmesh_tens_init(&tens);
    fluxmesh_tens_shadow_publish(1U, 0x03U, 45.0f, 1.0f); /* Fresh packet with high slip */

    TensStimOutput w_out = { 0.0f, false, false };
    /* Advance (TENS_SHADOW_TIMEOUT_MS + 2) ticks without publishing new packets */
    for (uint32_t t = 0U; t <= (TENS_SHADOW_TIMEOUT_MS + 1U); ++t) {
        w_out = fluxmesh_tens_shadow_tick(&tens);
    }

    assert(tens.stale_ticks > TENS_SHADOW_TIMEOUT_MS);
    assert(w_out.dac_current_ma == 0.0f);
    assert(tens_abs_f32(tens.net_charge_uc) < 1e-6f);
    printf("[PASS] Test 7: Bridge freshness watchdog (> %u ms stale) -> 0.00 mA & %.6f uC net charge\n",
           TENS_SHADOW_TIMEOUT_MS, tens.net_charge_uc);

    /* [TEST 8] Non-Intrusive 2-MCU Wire Serializer (fluxmesh_tens_shadow_pack_tx) */
    uint8_t wire_tx[16] = {0};
    uint16_t wire_seq = 42U;
    fluxmesh_tens_shadow_pack_tx(NULL, 1U, 0x03U, 34.0f, 0.5f, &wire_seq); /* Must safely ignore NULL */
    assert(wire_seq == 42U);

    fluxmesh_tens_shadow_pack_tx(wire_tx, 1U, 0x1FU, 48.0f, 1.2f, &wire_seq);
    assert(wire_seq == 43U);
    assert(tens_calc_crc8(wire_tx, 15U) == wire_tx[15]);
    printf("[PASS] Test 8: 2-MCU UART/SPI wire serializer verified (16B CRC8 0x%02X, Seq 42->43)\n",
           wire_tx[15]);

    return 0;
}
#endif /* SENSORY_FEEDBACK_NO_MAIN */




/* !gcc -O3 -std=c11 -Wall -Wextra sensory_feedback_port.c -lm -o tens_sil && ./tens_sil */
