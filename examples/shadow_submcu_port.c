/* %%writefile shadow_submcu_port.c  */
/**
 * @file shadow_submcu_port.c
 * @brief Galvanically Isolated Shadow-Path Sub-MCU Firmware Template
 *        (1 kHz Charge-Balanced TENS + 10 Hz BLE Telemetry + 1 Hz BMS Safety Interlock)
 *
 * @details Unity-builds `sensory_feedback_port.c` without duplicating safety state machines.
 *          Target: Bare-metal Cortex-M0+ / RISC-V (ESP32-C3, CH32V) without RTOS.
 *
 * Host SIL Build & Run:
 *   gcc -O2 -std=c11 -Wall -Wextra -DHOST_SIL_TEST examples/shadow_submcu_port.c -lm -o shadow_sil && ./shadow_sil
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* ========================================================================== */
/* 1. Unity Build: Include Core Charge-Balanced TENS Engine                   */
/* ========================================================================== */
#define SENSORY_FEEDBACK_NO_MAIN
#include "sensory_feedback_port.c"

/* ========================================================================== */
/* 2. Sub-MCU Hardware & Safety Threshold Constants                           */
/* ========================================================================== */
#define SUBMCU_RX_RING_SIZE          64U     /* Power-of-2 UART/SPI DMA RX ring buffer */
#define SUBMCU_RX_RING_MASK          (SUBMCU_RX_RING_SIZE - 1U)

/* LiPo 1S Battery Safety Thresholds (with Hysteresis to prevent boost chattering) */
#define BMS_UVLO_CUTOFF_MV           3300U   /* 3.30 V: Immediate HV Boost & TENS cutoff */
#define BMS_UVLO_RECOVER_MV          3450U   /* 3.45 V: Hysteresis recovery threshold */
#define BMS_CELL_EMPTY_MV            3200U   /* 0% SoC reference */
#define BMS_CELL_FULL_MV             4200U   /* 100% SoC reference */

/* ========================================================================== */
/* 3. Galvanically Isolated 16-Byte Stream Framing Parser (UART/SPI RX)       */
/* ========================================================================== */
typedef struct {
    uint8_t  ring[SUBMCU_RX_RING_SIZE];
    volatile uint16_t head;                  /* Written by UART/SPI RX ISR */
    uint16_t tail;                           /* Read by parser */
    uint8_t  frame_buf[sizeof(TactileShadowPacket)];
    uint8_t  frame_idx;
    uint32_t rx_ok_frames;
    uint32_t rx_crc_errors;
} ShadowStreamParser;

static ShadowStreamParser g_rx_parser;

static inline void submcu_rx_parser_init(ShadowStreamParser * const p) {
    memset(p, 0, sizeof(*p));
}

/**
 * @brief Called from UART/SPI RX Interrupt or DMA Half/Full Callback.
 */
static inline void submcu_rx_isr_push_byte(ShadowStreamParser * const p, uint8_t byte) {
    uint16_t next_head = (uint16_t)((p->head + 1U) & SUBMCU_RX_RING_MASK);
    if (next_head != p->tail) {              /* Drop byte safely on overflow */
        p->ring[p->head] = byte;
        __asm__ volatile("" ::: "memory");
        p->head = next_head;
    }
}

/**
 * @brief Drains RX ring buffer, aligns 0x55AA sync header, verifies J1850 CRC8,
 *        and atomically swaps the Ping-Pong shadow buffer in sensory_feedback_port.c.
 */
static inline void submcu_rx_poll_frames(ShadowStreamParser * const p) {
    while (p->tail != p->head) {
        uint8_t b = p->ring[p->tail];
        p->tail = (uint16_t)((p->tail + 1U) & SUBMCU_RX_RING_MASK);

        /* Byte 0..1: Little-endian 0x55AA sync header check (0xAA then 0x55) */
        if (p->frame_idx == 0U) {
            if (b == (uint8_t)(TENS_SHADOW_SYNC_HEADER & 0xFFU)) {
                p->frame_buf[p->frame_idx++] = b;
            }
            continue;
        }
        if (p->frame_idx == 1U) {
            if (b == (uint8_t)((TENS_SHADOW_SYNC_HEADER >> 8U) & 0xFFU)) {
                p->frame_buf[p->frame_idx++] = b;
            } else {
                p->frame_idx = (b == (uint8_t)(TENS_SHADOW_SYNC_HEADER & 0xFFU)) ? 1U : 0U;
            }
            continue;
        }

        /* Collect remaining payload & CRC8 (Bytes 2..15) */
        p->frame_buf[p->frame_idx++] = b;

        if (p->frame_idx == sizeof(TactileShadowPacket)) {
            p->frame_idx = 0U;

            uint8_t calc_crc = tens_calc_crc8(p->frame_buf, sizeof(TactileShadowPacket) - 1U);
            uint8_t rx_crc   = p->frame_buf[sizeof(TactileShadowPacket) - 1U];

            if (calc_crc == rx_crc) {
                /* Atomic Ping-Pong publish to lock-free bridge */
                uint8_t back_idx = g_tens_shadow_active_idx ^ 1U;
                memcpy((void *)&g_tens_shadow_buf[back_idx], p->frame_buf, sizeof(TactileShadowPacket));
                __asm__ volatile("" ::: "memory");
                g_tens_shadow_active_idx = back_idx;
                p->rx_ok_frames++;
            } else {
                p->rx_crc_errors++;
            }
        }
    }
}

/* ========================================================================== */
/* 4. Battery Management (BMS) & High-Voltage Boost Safety Interlock          */
/* ========================================================================== */
typedef struct {
    uint16_t vbat_mv;                        /* Filtered battery voltage in mV */
    uint8_t  soc_percent;                    /* Estimated State of Charge (0..100%) */
    volatile bool low_voltage_lock;          /* True when Vbat < 3.30 V (cuts HV boost) */
    bool     hv_boost_enabled;               /* Physical DC-DC boost converter enable state */
} SubMcuBmsState;

static SubMcuBmsState g_bms;

static inline void submcu_bms_init(SubMcuBmsState * const bms, uint16_t initial_mv) {
    bms->vbat_mv = initial_mv;
    bms->low_voltage_lock = (initial_mv < BMS_UVLO_CUTOFF_MV);
    bms->hv_boost_enabled = !bms->low_voltage_lock;
    if (initial_mv <= BMS_CELL_EMPTY_MV) {
        bms->soc_percent = 0U;
    } else if (initial_mv >= BMS_CELL_FULL_MV) {
        bms->soc_percent = 100U;
    } else {
        bms->soc_percent = (uint8_t)(((uint32_t)(initial_mv - BMS_CELL_EMPTY_MV) * 100U) /
                                     (BMS_CELL_FULL_MV - BMS_CELL_EMPTY_MV));
    }
}

/**
 * @brief 1 Hz BMS Evaluation: Updates SoC and enforces 3.30 V UVLO with hysteresis.
 */
static inline void submcu_bms_update_mv(SubMcuBmsState * const bms, uint16_t measured_mv) {
    /* Simple IIR low-pass filter (3/4 old + 1/4 new) to reject transient load dips */
    bms->vbat_mv = (uint16_t)(((uint32_t)bms->vbat_mv * 3U + (uint32_t)measured_mv) >> 2U);

    if (bms->vbat_mv < BMS_UVLO_CUTOFF_MV) {
        bms->low_voltage_lock = true;
    } else if (bms->vbat_mv >= BMS_UVLO_RECOVER_MV) {
        bms->low_voltage_lock = false;
    }

    if (bms->vbat_mv <= BMS_CELL_EMPTY_MV) {
        bms->soc_percent = 0U;
    } else if (bms->vbat_mv >= BMS_CELL_FULL_MV) {
        bms->soc_percent = 100U;
    } else {
        bms->soc_percent = (uint8_t)(((uint32_t)(bms->vbat_mv - BMS_CELL_EMPTY_MV) * 100U) /
                                     (BMS_CELL_FULL_MV - BMS_CELL_EMPTY_MV));
    }
}

/* ========================================================================== */
/* 5. Hardware Abstraction Layer (HAL) Hooks (Override for Target MCU)        */
/* ========================================================================== */
#ifndef HOST_SIL_TEST
extern void     hal_dac_write_ma(float current_ma);
extern void     hal_gpio_blanking_set(bool active);
extern void     hal_gpio_hv_boost_set(bool enable);
extern uint16_t hal_adc_read_vbat_mv(void);
extern void     hal_ble_notify_send(const uint8_t *data, size_t len);
extern uint32_t hal_get_tick_ms(void);
#else
/* Host SIL Hardware Simulation State */
static float    g_sil_dac_ma = 0.0f;
static bool     g_sil_blanking_pin = false;
static bool     g_sil_hv_boost_pin = false;
static uint16_t g_sil_sim_vbat_mv = 3850U;
static uint32_t g_sil_ble_tx_count = 0U;
static uint8_t  g_sil_last_ble_pkt[16];

static inline void     hal_dac_write_ma(float current_ma)      { g_sil_dac_ma = current_ma; }
static inline void     hal_gpio_blanking_set(bool active)      { g_sil_blanking_pin = active; }
static inline void     hal_gpio_hv_boost_set(bool enable)      { g_sil_hv_boost_pin = enable; }
static inline uint16_t hal_adc_read_vbat_mv(void)              { return g_sil_sim_vbat_mv; }
static inline void     hal_ble_notify_send(const uint8_t *data, size_t len) {
    if (len == sizeof(g_sil_last_ble_pkt)) {
        memcpy(g_sil_last_ble_pkt, data, len);
        g_sil_ble_tx_count++;
    }
}
#endif

/* ========================================================================== */
/* 6. 1 kHz Hard Real-Time ISR (TENS + Blanking Sync + Charge-Safe HV Cutoff) */
/* ========================================================================== */
static TensInterlockState g_tens;

/**
 * @brief Executes inside 1 kHz Hardware Timer ISR.
 * @details Enforces BMS UVLO without aborting mid-pulse cathodic charge balance.
 *          HV boost converter is enabled BEFORE starting a pulse from IDLE,
 *          and cut ONLY after state machine returns to TENS_PHASE_IDLE.
 */
static inline TensStimOutput submcu_tick_1khz_isr(
    TensInterlockState * const st,
    SubMcuBmsState * const bms
) {
    TactileShadowPacket pkt;
    bool valid = fluxmesh_tens_shadow_consume(&pkt);

    /* Bridge freshness watchdog (30 ms timeout) */
    if (valid && (!st->has_rx_once || (pkt.seq_num != st->last_rx_seq))) {
        st->last_rx_seq = pkt.seq_num;
        st->stale_ticks = 0U;
        st->has_rx_once = true;
    } else if (st->stale_ticks < 255U) {
        st->stale_ticks++;
    }

    bool fresh  = st->has_rx_once && (st->stale_ticks <= TENS_SHADOW_TIMEOUT_MS);
    bool enable = valid && fresh && !bms->low_voltage_lock &&
                  (pkt.active_mode > 0U) && (pkt.contact_mask != 0U);

    /* 1. Enable HV Boost BEFORE starting a new biphasic pulse from IDLE */
    if (!st->fault_latched && (st->phase == TENS_PHASE_IDLE) && !bms->low_voltage_lock) {
        if (!bms->hv_boost_enabled) {
            bms->hv_boost_enabled = true;
            hal_gpio_hv_boost_set(true);
        }
    }

    /* 2. Step core charge-balanced biphasic FSM (completes -I balance if disabled mid-pulse) */
    TensStimOutput out = fluxmesh_tens_step(st, pkt.peak_pressure, pkt.max_slip_score, enable);

    /* 3. Immediately drive physical hardware pins */
    hal_dac_write_ma(out.dac_current_ma);
    hal_gpio_blanking_set(out.emg_blanking_active);

    /* 4. Cut HV Boost ONLY after fault latch or full return to TENS_PHASE_IDLE under UVLO */
    if (st->fault_latched || ((st->phase == TENS_PHASE_IDLE) && bms->low_voltage_lock)) {
        if (bms->hv_boost_enabled) {
            bms->hv_boost_enabled = false;
            hal_gpio_hv_boost_set(false);
        }
    }

    return out;
}


/* ========================================================================== */
/* 7. 10 Hz BLE Binary Telemetry (16-Byte Word-Aligned) & 1 Hz BMS Poll       */
/* ========================================================================== */
#define SUBMCU_BLE_SYNC_HEADER       0xAA55U

/* Fault & Status Bitmask Flags */
#define TELEM_FLAG_UVLO_LOCK         (1U << 0)
#define TELEM_FLAG_WATCHDOG_STALE    (1U << 1)
#define TELEM_FLAG_CHARGE_FUSE_TRIP  (1U << 2)
#define TELEM_FLAG_HV_BOOST_ACTIVE   (1U << 3)

typedef struct __attribute__((aligned(4))) {
    uint16_t sync;               /* Offset 0..1:  0xAA55 telemetry header */
    uint16_t vbat_mv;            /* Offset 2..3:  Filtered battery voltage (mV) */
    uint8_t  soc_percent;        /* Offset 4:     Battery SoC (0..100%) */
    uint8_t  fault_flags;        /* Offset 5:     TELEM_FLAG_* bitmask */
    int16_t  net_charge_nc;      /* Offset 6..7:  Cumulative net DC charge in nC */
    uint32_t rx_ok_frames;       /* Offset 8..11: Valid 16B frames received */
    uint16_t rx_crc_errors;      /* Offset 12..13: Saturated CRC8 error count */
    uint8_t  active_mode;        /* Offset 14:    Last active grasp mode */
    uint8_t  crc8;               /* Offset 15:    J1850 CRC8 over bytes 0..14 */
} SubMcuBleTelemetryPacket;

_Static_assert(sizeof(SubMcuBleTelemetryPacket) == 16U, "BLE Telemetry Packet must be 16 bytes");

static inline void submcu_ble_notify_10hz(
    const TensInterlockState * const st,
    const SubMcuBmsState * const bms,
    const ShadowStreamParser * const rx
) {
    SubMcuBleTelemetryPacket tp;
    tp.sync        = SUBMCU_BLE_SYNC_HEADER;
    tp.vbat_mv     = bms->vbat_mv;
    tp.soc_percent = bms->soc_percent;

    uint8_t flags = 0U;
    if (bms->low_voltage_lock)                      flags |= TELEM_FLAG_UVLO_LOCK;
    if (!st->has_rx_once || (st->stale_ticks > TENS_SHADOW_TIMEOUT_MS))
                                                    flags |= TELEM_FLAG_WATCHDOG_STALE;
    if (st->fault_latched)                          flags |= TELEM_FLAG_CHARGE_FUSE_TRIP;
    if (bms->hv_boost_enabled)                      flags |= TELEM_FLAG_HV_BOOST_ACTIVE;
    tp.fault_flags = flags;

    /* Convert uC to nC (clamped to int16_t range) */
    float nc_f = st->net_charge_uc * 1000.0f;
    if (nc_f > 32767.0f)       tp.net_charge_nc = 32767;
    else if (nc_f < -32768.0f) tp.net_charge_nc = -32768;
    else                       tp.net_charge_nc = (int16_t)nc_f;

    tp.rx_ok_frames  = rx->rx_ok_frames;
    tp.rx_crc_errors = (rx->rx_crc_errors > 0xFFFFU) ? 0xFFFFU : (uint16_t)rx->rx_crc_errors;

    uint8_t idx = g_tens_shadow_active_idx;
    tp.active_mode = g_tens_shadow_buf[idx].active_mode;
    tp.crc8 = tens_calc_crc8((const volatile uint8_t *)&tp, sizeof(tp) - 1U);

    hal_ble_notify_send((const uint8_t *)&tp, sizeof(tp));
}

static inline void submcu_bms_poll_1hz(SubMcuBmsState * const bms) {
    uint16_t raw_mv = hal_adc_read_vbat_mv();
    submcu_bms_update_mv(bms, raw_mv);
}
/* ========================================================================== */
/* 8. Bare-Metal Target Main Loop vs. Host SIL Verification Suite             */
/* ========================================================================== */
#ifndef HOST_SIL_TEST

/**
 * @brief Example 1 kHz Hardware Timer Interrupt Handler (e.g. TIM2_IRQHandler).
 */
void SUBMCU_TIM_1KHZ_IRQHandler(void) {
    (void)submcu_tick_1khz_isr(&g_tens, &g_bms);
}

/**
 * @brief Example UART/SPI RX Interrupt Handler (e.g. USART1_IRQHandler).
 */
void SUBMCU_UART_RX_IRQHandler(uint8_t rx_byte) {
    submcu_rx_isr_push_byte(&g_rx_parser, rx_byte);
}

int main(void) {
    submcu_rx_parser_init(&g_rx_parser);
    fluxmesh_tens_init(&g_tens);
    submcu_bms_init(&g_bms, hal_adc_read_vbat_mv());
    hal_gpio_hv_boost_set(g_bms.hv_boost_enabled);

    uint32_t last_ble_ms = hal_get_tick_ms();
    uint32_t last_bms_ms = last_ble_ms;

    while (1) {
        /* 1. Drain UART/SPI ring buffer & publish validated 16B packets */
        submcu_rx_poll_frames(&g_rx_parser);

        uint32_t now_ms = hal_get_tick_ms();

        /* 2. 10 Hz Non-Blocking BLE Binary Telemetry */
        if ((now_ms - last_ble_ms) >= 100U) {
            submcu_ble_notify_10hz(&g_tens, &g_bms, &g_rx_parser);
            last_ble_ms = now_ms;
        }

        /* 3. 1 Hz Battery Voltage & UVLO Interlock Update */
        if ((now_ms - last_bms_ms) >= 1000U) {
            submcu_bms_poll_1hz(&g_bms);
            last_bms_ms = now_ms;
        }
    }
    return 0;
}

#else /* HOST_SIL_TEST */

#include <stdio.h>
#include <assert.h>

/* Helper: Simulates Main MCU serializing & transmitting 16B packet over isolated UART */
static void sil_inject_uart_packet(uint8_t mode, uint8_t mask, float pressure, float slip, uint16_t seq) {
    TactileShadowPacket pkt;
    pkt.sync           = TENS_SHADOW_SYNC_HEADER;
    pkt.active_mode    = mode;
    pkt.contact_mask   = mask;
    pkt.peak_pressure  = pressure;
    pkt.max_slip_score = slip;
    pkt.seq_num        = seq;
    pkt.reserved       = 0U;
    pkt.crc8           = tens_calc_crc8((const volatile uint8_t *)&pkt, sizeof(pkt) - 1U);

    const uint8_t *raw = (const uint8_t *)&pkt;
    for (size_t i = 0U; i < sizeof(pkt); ++i) {
        submcu_rx_isr_push_byte(&g_rx_parser, raw[i]);
    }
    submcu_rx_poll_frames(&g_rx_parser);
}

int main(void) {
    printf("=== FluxMesh Shadow-Path Sub-MCU SIL Verification ===\n\n");

    submcu_rx_parser_init(&g_rx_parser);
    fluxmesh_tens_init(&g_tens);
    submcu_bms_init(&g_bms, 3850U);
    hal_gpio_hv_boost_set(g_bms.hv_boost_enabled);

    uint16_t tx_seq = 1U;
    TensStimOutput out = { 0.0f, false, false };

    /* [SCENARIO 1] Normal 100 Hz UART Stream + 1 kHz TENS + 10 Hz BLE Telemetry (0..200 ms) */
    for (uint32_t ms = 0U; ms < 200U; ++ms) {
        if ((ms % 10U) == 0U) {
            sil_inject_uart_packet(1U, 0x03U, 34.0f, 0.4f, tx_seq++);
        }
        out = submcu_tick_1khz_isr(&g_tens, &g_bms);
        if ((ms % 100U) == 99U) {
            submcu_ble_notify_10hz(&g_tens, &g_bms, &g_rx_parser);
        }
    }
    assert(g_rx_parser.rx_ok_frames == 20U);
    assert(g_rx_parser.rx_crc_errors == 0U);
    assert(g_sil_ble_tx_count == 2U);
    assert(g_sil_hv_boost_pin == true);

    /* Verify BLE 16-Byte Binary Packet Integrity & CRC8 */
    SubMcuBleTelemetryPacket ble_rx;
    memcpy(&ble_rx, g_sil_last_ble_pkt, sizeof(ble_rx));
    uint8_t ble_crc = tens_calc_crc8((const volatile uint8_t *)&ble_rx, sizeof(ble_rx) - 1U);
    assert(ble_rx.sync == SUBMCU_BLE_SYNC_HEADER);
    assert(ble_rx.crc8 == ble_crc);
    assert((ble_rx.fault_flags & TELEM_FLAG_HV_BOOST_ACTIVE) != 0U);
    printf("[PASS] Scenario 1: UART 16B Framing (%u OK) & 10 Hz BLE Binary Telemetry (CRC8 0x%02X)\n",
           g_rx_parser.rx_ok_frames, ble_rx.crc8);

    /* [SCENARIO 2] Mid-Pulse Battery Voltage Sag (< 3.30 V) -> Cathodic Balance -> Safe HV Boost Cutoff */
    /* Pre-condition battery near threshold (3320 mV) while IDLE */
    while (g_tens.phase != TENS_PHASE_IDLE) {
        sil_inject_uart_packet(1U, 0x03U, 34.0f, 0.4f, tx_seq++);
        out = submcu_tick_1khz_isr(&g_tens, &g_bms);
    }
    g_sil_sim_vbat_mv = 3320U;
    for (int i = 0; i < 12; ++i) {
        submcu_bms_poll_1hz(&g_bms);
    }
    assert(g_bms.low_voltage_lock == false);

    /* Fire fresh anodic pulse (+I) */
    sil_inject_uart_packet(1U, 0x03U, 34.0f, 0.4f, tx_seq++);
    out = submcu_tick_1khz_isr(&g_tens, &g_bms); /* Fires +8.25 mA Anodic */
    assert(out.dac_current_ma > 8.0f);
    assert(out.emg_blanking_active == true);

    /* Inject motor-torque voltage sag (2800 mV) -> filtered Vbat drops below 3300 mV mid-pulse */
    g_sil_sim_vbat_mv = 2800U;
    submcu_bms_poll_1hz(&g_bms);
    assert(g_bms.low_voltage_lock == true);


    /* Next 2 ticks MUST complete Cathodic (-8.25 mA) immediately and then cut HV boost */
    TensStimOutput sag_t1 = submcu_tick_1khz_isr(&g_tens, &g_bms); /* Immediate Cathodic -8.25 mA */
    assert(tens_abs_f32(out.dac_current_ma + sag_t1.dac_current_ma) < 1e-6f);
    assert(tens_abs_f32(g_tens.net_charge_uc) < 1e-6f);
    assert(g_sil_hv_boost_pin == true); /* Boost still active during cathodic balance! */

    /* Next tick reaches TENS_PHASE_IDLE -> HV Boost safely shuts down */
    TensStimOutput sag_t2 = submcu_tick_1khz_isr(&g_tens, &g_bms);
    assert(sag_t2.dac_current_ma == 0.0f);
    assert(g_tens.phase == TENS_PHASE_IDLE);
    assert(g_sil_hv_boost_pin == false);
    printf("[PASS] Scenario 2: Mid-Pulse UVLO (%u mV) completed -I balance (%.6f uC) before HV cutoff\n",
           g_bms.vbat_mv, g_tens.net_charge_uc);


    /* [SCENARIO 3] Hysteresis Recovery (>= 3.45 V) -> HV Boost & TENS Auto-Resume */
    g_sil_sim_vbat_mv = 3900U;
    for (int i = 0; i < 6; ++i) {
        submcu_bms_poll_1hz(&g_bms);
    }
    assert(g_bms.vbat_mv >= BMS_UVLO_RECOVER_MV);
    assert(g_bms.low_voltage_lock == false);

    sil_inject_uart_packet(1U, 0x03U, 34.0f, 0.4f, tx_seq++);
    TensStimOutput rec_out = submcu_tick_1khz_isr(&g_tens, &g_bms);
    assert(g_sil_hv_boost_pin == true);
    assert(rec_out.dac_current_ma > 8.0f);
    printf("[PASS] Scenario 3: Battery Hysteresis Recovery (%u mV >= 3450 mV) auto-restored HV & TENS\n",
           g_bms.vbat_mv);

    /* [SCENARIO 4] 30 ms Galvanic Link Watchdog Timeout */
    for (uint32_t t = 0U; t <= (TENS_SHADOW_TIMEOUT_MS + 2U); ++t) {
        out = submcu_tick_1khz_isr(&g_tens, &g_bms);
    }
    assert(out.dac_current_ma == 0.0f);
    assert(tens_abs_f32(g_tens.net_charge_uc) < 1e-6f);
    printf("[PASS] Scenario 4: Isolation Link Watchdog (> %u ms stale) -> 0.00 mA E-Stop\n",
           TENS_SHADOW_TIMEOUT_MS);

    printf("\nAll Sub-MCU Shadow-Path SIL Verification Tests PASSED!\n");
    return 0;
}

#endif /* HOST_SIL_TEST */

/* !gcc -O2 -std=c11 -Wall -Wextra -DHOST_SIL_TEST shadow_submcu_port.c -lm -o shadow_sil && ./shadow_sil */

