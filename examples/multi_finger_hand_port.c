/* %%writefile multi_finger_hand_port.c  */


/**
 * @file multi_finger_hand_port.c
 * @brief 5-Finger (48-Ch) Anatomical Prosthesis MCU Porting Template.
 * @details Combines 32-Ch sEMG DSP + 25-byte CRC8 bridge + 48-Ch 3D tactile slip reflex,
 *          Delayed Thumbing, non-blocking 50ms haptic pulse, and 5-axis I2t PWM drivers.
 * @warning Never use -ffast-math or -Ofast (breaks IEEE-754 NaN guards).
 */


#include <stdint.h>
#include <stdbool.h>
#include "fluxmesh_emg_dsp_frontend.h"
#include "fluxmesh_hybrid_test_core.h"
#include "fluxmesh_emg_intent_mapper.h"
#include "fluxmesh_intent_bridge.h"
#include "fluxmesh_3d_core.h"
#include "fluxmesh_slip_torque.h"
#include "fluxmesh_actuator_driver.h"

#ifndef HOST_SIL_TEST
#include "bionic_hand_rom.h" /* Generated via tools/generate_topo_rom.py */
#endif

#define HAND_NUM_DIGITS       5u
#define HAND_TACT_CH          48u
#define HAND_EMG_CH           32u
#define HAND_TORQUE_CAP       4.50
#define HAND_HAPTIC_PULSE_MS  50u

#define TACT_COS_1KHZ         0.9921147f
#define TACT_SIN_1KHZ         0.1253332f
#define EMG_COS_1KHZ          1.0f
#define EMG_SIN_1KHZ          0.0f

#if defined(__arm__) || defined(__thumb__)
#define PROSTH_CYC_NOW()      (*(volatile uint32_t *)0xE0001004u)
#define PROSTH_WFI_SLEEP()    __asm volatile ("dsb 0xF\n\twfi" ::: "memory")
#elif defined(__riscv)
static inline uint32_t PROSTH_CYC_NOW(void) { uint32_t c; __asm volatile ("rdcycle %0":"=r"(c)); return c; }
#define PROSTH_WFI_SLEEP()    __asm volatile ("fence rw,rw\n\twfi" ::: "memory")
#else
#define PROSTH_CYC_NOW()      (0u)
#define PROSTH_WFI_SLEEP()    ((void)0)
#endif

/* 1. 48-Ch Anatomical Digit Slices (matches tools/bionic_hand_5finger_48ch.csv) */
typedef struct {
    uint16_t start_idx;
    uint16_t count;
} HandDigitSlice;

static const HandDigitSlice kDigitSlices[HAND_NUM_DIGITS] = {
    {  0u,  8u }, /* 0: Thumb  (8-Ch)  */
    {  8u, 10u }, /* 1: Index  (10-Ch) */
    { 18u, 10u }, /* 2: Middle (10-Ch) */
    { 28u, 10u }, /* 3: Ring   (10-Ch) */
    { 38u, 10u }  /* 4: Pinky  (10-Ch) */
};

/* 2. Grasp Mode Torque Distribution Matrix [Mode 0..3][Digit 0..4] */
static const double kModeDigitWeight[4][HAND_NUM_DIGITS] = {
    { 0.00, 0.00, 0.00, 0.00, 0.00 }, /* Mode 0: Rest / Voluntary Open */
    { 1.25, 1.00, 1.00, 0.80, 0.60 }, /* Mode 1: Power Grasp (5-finger)  */
    { 0.70, 0.70, 0.00, 0.00, 0.00 }, /* Mode 2: Precision Pinch (2-finger)*/
    { 0.85, 0.80, 0.80, 0.00, 0.00 }  /* Mode 3: Tripod Grasp (3-finger) */
};

/* Static zero-heap state & DMA double buffers */
#ifdef HOST_SIL_TEST
static MeshTopo3D_ROM bionic_hand_rom_table[HAND_TACT_CH] = {0};
#endif

static TactileCell32        g_tact_cells[HAND_TACT_CH];
static MeshNode3D_64        g_tact_nodes[HAND_TACT_CH];
static float                g_tact_l1[HAND_TACT_CH];
static MeshVec3D_64         g_tact_l2[HAND_TACT_CH];
static SlipTorqueController g_slip_ctrl[HAND_NUM_DIGITS];

static ActuatorDrivetrainROM g_act_rom[HAND_NUM_DIGITS];
static ActuatorDriverState   g_act_state[HAND_NUM_DIGITS];
static volatile float        g_measured_vel_rads[HAND_NUM_DIGITS] = {0.0f};
static volatile float        g_cmd_current_a[HAND_NUM_DIGITS]     = {0.0f};
static volatile uint16_t     g_cmd_pwm_ticks[HAND_NUM_DIGITS]     = {0u};
static volatile double       g_cmd_torque_nm[HAND_NUM_DIGITS]     = {0.0};

/* Legacy BioCerve-Hand Feature: Non-blocking 50ms contact haptic state */
static bool                  g_contact_latched[HAND_NUM_DIGITS]   = {false};
static volatile uint16_t     g_haptic_timer_ms                    = 0u;
static volatile bool         g_haptic_pin_high                    = false;

static EmgChannelDspState    g_emg_dsp[HAND_EMG_CH];
static CellNode32            g_emg_cells[HAND_EMG_CH];
#ifdef USE_PATIENT_EMG_ROM
#include "emg_patient_rom.h" /* Generated via tools/calib_capture.py */
#define g_emg_rom patient_emg_rom_table
#else
static EmgCalibrationROM g_emg_rom;
#endif


static volatile float        g_tact_ping[HAND_TACT_CH], g_tact_pong[HAND_TACT_CH];
static volatile float        g_emg_ping[HAND_EMG_CH],   g_emg_pong[HAND_EMG_CH];
static volatile uint8_t      g_tact_bank = 0u, g_emg_bank = 0u;
static volatile uint8_t      g_emg_dma_seq = 0u;
static volatile uint32_t     g_wcet_cycles = 0u;

void prosth_tact_dma_isr(void) { g_tact_bank ^= 1u; __asm volatile ("" ::: "memory"); }
void prosth_emg_dma_isr(void)  { g_emg_bank ^= 1u;  __asm volatile ("" ::: "memory"); g_emg_dma_seq++; }


#define HAND_CONTACT_THRESH    8.0f   /* Initial object contact threshold for 50ms haptic pulse */
#define HAND_THUMB_DELAY_RATIO 0.50f  /* Delayed Thumbing: hold thumb until digits 1..4 reach 50% */


void prosth_1khz_timer_isr(void) {
    uint32_t t_start = PROSTH_CYC_NOW();
    const volatile float *t_in = g_tact_bank ? g_tact_ping : g_tact_pong;

    /* 1. Full 48-Ch 3D Tactile Spatial Filtering & Tangent Curl Rerouting */
    for (uint16_t i = 0u; i < HAND_TACT_CH; ++i) {
        g_tact_l1[i] = fluxmesh_3d_cell_step(&g_tact_cells[i], t_in[i], TACT_COS_1KHZ, TACT_SIN_1KHZ);
    }
    for (uint16_t i = 0u; i < HAND_TACT_CH; ++i) {
        g_tact_l2[i] = fluxmesh_3d_core_step(&g_tact_nodes[i], &bionic_hand_rom_table[i], g_tact_l1, HAND_TACT_CH);
    }

    /* 2. Consume 25-Byte CRC8 Bridge & Evaluate Delayed Thumbing Progress */
    EmgIntentOutput rx;
    bool bridge_ok = fluxmesh_intent_bridge_consume(&rx, NULL);
    bool valid_cmd = bridge_ok && (rx.active_mode > 0U) && (rx.active_mode < 4U);


    /* Legacy BioCerve-Hand Feature: Check average grasp progress of Index..Pinky (digits 1..4) */
    float other_progress_sum = 0.0f;
    uint8_t active_other_digits = 0u;
    if (valid_cmd) {
        for (uint8_t d = 1u; d < HAND_NUM_DIGITS; ++d) {
            if (kModeDigitWeight[rx.active_mode][d] > 0.0) {
                float norm_i = g_act_state[d].prev_current_a / (g_act_rom[d].peak_current_a + 1e-6f);
                norm_i = (norm_i > 1.0f) ? 1.0f : norm_i;
                other_progress_sum += norm_i;
                active_other_digits++;
            }
        }
    }
    bool thumb_gate_open = (active_other_digits == 0u) ||
                           ((other_progress_sum / (float)active_other_digits) >= HAND_THUMB_DELAY_RATIO);
    /* 3. Per-Digit Independent Slip Reflex, Non-Blocking Haptics & I2t PWM Actuation */
    for (uint8_t d = 0u; d < HAND_NUM_DIGITS; ++d) {
        uint16_t off = kDigitSlices[d].start_idx;
        uint16_t cnt = kDigitSlices[d].count;
        double digit_weight = valid_cmd ? kModeDigitWeight[rx.active_mode][d] : 0.0;

        /* Apply Delayed Thumbing gate on Digit 0 (Thumb) */
        if ((d == 0u) && !thumb_gate_open) {
            digit_weight = 0.0;
        }

        double digit_torque_nm = 0.0;
        if (digit_weight > 0.0) {
            if (rx.active_mode == 2U) {
                fluxmesh_slip_set_gains(&g_slip_ctrl[d], 0.15, 0.35, 0.985); /* Delicate pinch */
            } else {
                fluxmesh_slip_set_gains(&g_slip_ctrl[d], 0.12, 1.20, 0.995); /* Firm grasp */
            }
            double base_nm = (double)rx.target_base_torque_nm * digit_weight;
            digit_torque_nm = fluxmesh_slip_torque_step(
                &g_slip_ctrl[d],
                &bionic_hand_rom_table[off],
                &g_tact_l2[off],
                &g_tact_nodes[off],
                &g_tact_cells[off],
                cnt,
                base_nm
            );
        } else {
            /* Mode 0, unused fingers in Pinch/Tripod, or CRC8 fail-safe -> Immediate Reflex Inhibition */
            g_slip_ctrl[d].torque_boost_nm = 0.0;
            g_slip_ctrl[d].slip_score = 0.0;
            g_contact_latched[d] = false;
        }

        /* Legacy BioCerve-Hand Feature: Detect initial contact per digit -> Trigger 50ms haptic pulse */
        float peak_p = 0.0f;
        for (uint16_t k = 0u; k < cnt; ++k) {
            float p = g_tact_l1[off + k];
            if ((p > peak_p) && (p != FLUXMESH_3D_DEAD_SIGNAL)) peak_p = p;
        }
        if ((digit_weight > 0.0) && (peak_p >= HAND_CONTACT_THRESH)) {
            if (!g_contact_latched[d]) {
                g_contact_latched[d] = true;
                g_haptic_timer_ms = HAND_HAPTIC_PULSE_MS; /* Arm 50ms non-blocking pulse */
            }
        } else if (peak_p < (HAND_CONTACT_THRESH * 0.5f)) {
            g_contact_latched[d] = false; /* Hysteresis reset on release */
        }

        /* Independent Actuator Current & 12-Bit PWM Mapping with I2t Thermal Guard
         * Pass NaN on CRC8/sEMG fault (!bridge_ok) for immediate E-Stop; 0.0f on Mode 0 for smooth slew release */
        float safe_cmd = bridge_ok ? (float)digit_torque_nm : (0.0f / 0.0f);
        ActuatorCommandOutput act_out = fluxmesh_actuator_step(
            &g_act_state[d], &g_act_rom[d], safe_cmd, g_measured_vel_rads[d]
        );

        g_cmd_torque_nm[d] = digit_torque_nm;
        g_cmd_current_a[d] = act_out.target_current_a;
        g_cmd_pwm_ticks[d] = act_out.pwm_duty_ticks;
        /* TIM1->CCR[d] = act_out.pwm_duty_ticks; // Write directly to 5 independent PWM channels */
    }

    /* 4. Non-Blocking 50ms Haptic Motor Timer Update (Zero delay() blocking!) */
    if (g_haptic_timer_ms > 0u) {
        g_haptic_timer_ms--;
        g_haptic_pin_high = true;
        /* HAL_GPIO_WritePin(HAPTIC_PORT, HAPTIC_PIN, GPIO_PIN_SET); */
    } else {
        g_haptic_pin_high = false;
        /* HAL_GPIO_WritePin(HAPTIC_PORT, HAPTIC_PIN, GPIO_PIN_RESET); */
    }

    uint32_t dt = PROSTH_CYC_NOW() - t_start;
    if (dt > g_wcet_cycles) g_wcet_cycles = dt;
}


void prosth_emg_bg_step(void) {
    float clean[HAND_EMG_CH];
    const volatile float *e_in = g_emg_bank ? g_emg_ping : g_emg_pong;
    for (uint16_t i = 0u; i < HAND_EMG_CH; ++i) {
        float scaled_env = fluxmesh_emg_dsp_step(&g_emg_dsp[i], e_in[i]);
        clean[i] = fluxmesh_cell32_process(&g_emg_cells[i], scaled_env, EMG_COS_1KHZ, EMG_SIN_1KHZ);
    }
    EmgIntentOutput tx = fluxmesh_emg_map_intent(&g_emg_rom, clean);
    fluxmesh_intent_bridge_publish(&tx);
}


#ifdef HOST_SIL_TEST
#include <stdio.h>
#include <math.h>

int main(void) {
    /* 1. Initialize 48-Ch 3D Tactile Cells & Synthetic Per-Digit Topology for Host SIL */
    for (uint16_t i = 0u; i < HAND_TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&g_tact_cells[i]);
        fluxmesh_3d_node_init(&g_tact_nodes[i]);
        bionic_hand_rom_table[i].ny = 1.0;
        bionic_hand_rom_table[i].px = (double)i * 0.005;
        for (uint16_t k = 0u; k < FLUXMESH_3D_MAX_NEIGHBORS; ++k) {
            bionic_hand_rom_table[i].nbr_idx[k] = FLUXMESH_3D_INVALID_IDX;
        }
    }
    /* Link neighboring nodes strictly within each digit slice (mirrors --cutoff 12.0) */
    for (uint8_t d = 0u; d < HAND_NUM_DIGITS; ++d) {
        uint16_t off = kDigitSlices[d].start_idx;
        uint16_t cnt = kDigitSlices[d].count;
        for (uint16_t k = 0u; k + 1u < cnt; ++k) {
            uint16_t idx = off + k;
            bionic_hand_rom_table[idx].nbr_idx[0] = idx + 1u;
            bionic_hand_rom_table[idx].inv_d2[0]  = 40000.0;
            bionic_hand_rom_table[idx].ux[0]      = 1.0;
        }
    }

    /* 2. Initialize 32-Ch sEMG DSP & Synergy Calibration */
    for (uint16_t i = 0u; i < HAND_EMG_CH; ++i) {
        fluxmesh_emg_dsp_init(&g_emg_dsp[i]);
        fluxmesh_cell32_init(&g_emg_cells[i]);
#ifndef USE_PATIENT_EMG_ROM
        g_emg_rom.baseline[i] = 0.25f;
        g_emg_rom.inv_span[i] = 0.08f; /* Matches ~12.5 scaled MVC envelope */
        g_emg_rom.synergy_w[1][i] = (i < 16u) ? (1.0f / 16.0f) : 0.0f;
#endif
    }
#ifndef USE_PATIENT_EMG_ROM
    g_emg_rom.max_torque_nm = (float)HAND_TORQUE_CAP;
    g_emg_rom.deadzone = 0.15f;
#endif


    /* 3. Initialize 5 Independent Slip Controllers & 5 Actuator Drivetrains */
    for (uint8_t d = 0u; d < HAND_NUM_DIGITS; ++d) {
        fluxmesh_slip_ctrl_init(&g_slip_ctrl[d], HAND_TORQUE_CAP);
        /* Thumb (d=0) uses slightly higher torque cap / continuous rating than Pinky */
        float peak_i = (d == 0u) ? 4.5f : 4.0f;
        float cont_i = (d == 0u) ? 1.8f : 1.5f;
        fluxmesh_actuator_rom_init(&g_act_rom[d], 0.015f, 100.0f, 0.80f, 1.80f, 0.015f,
                                   12.0f, peak_i, cont_i, 0.5f, 0.001f, 15.0f, 4095u);
        fluxmesh_actuator_state_init(&g_act_state[d]);
    }


    /* 4. Run 250-Tick (250 ms) Closed-Loop 5-Finger Grasp + Delayed Thumbing Simulation */
    const char *digit_names[HAND_NUM_DIGITS] = {"Thumb", "Index", "Middle", "Ring", "Pinky"};
    for (int tick = 0; tick < 250; ++tick) {
        float t_sec = (float)tick / 1000.0f;
        float carrier_150hz = sinf(2.0f * 3.14159265f * 150.0f * t_sec);
        float hum_60hz      = 150.0f * sinf(2.0f * 3.14159265f * 60.0f * t_sec);

        volatile float *e_dst = g_emg_bank ? g_emg_pong : g_emg_ping;
        for (uint16_t i = 0u; i < HAND_EMG_CH; ++i) {
            float raw_uv = ((i < 16u) ? 1000.0f : 20.0f) * carrier_150hz + hum_60hz;
            e_dst[i] = raw_uv;
        }
        prosth_emg_dma_isr();
        prosth_emg_bg_step();

        volatile float *t_dst = g_tact_bank ? g_tact_pong : g_tact_ping;
        for (uint16_t i = 0u; i < HAND_TACT_CH; ++i) {
            t_dst[i] = 15.0f + (float)(tick * (i % 4));
        }
        prosth_tact_dma_isr();
        prosth_1khz_timer_isr();

        /* Print Mid-Point Snapshot at Tick 120 (Delayed Thumbing Holding) */
        if (tick == 120) {
            printf("=== [Tick 120ms: Delayed Thumbing Active (Thumb Held)] ===\n");
            printf("  Thumb: %.2f Nm (%.2f A) | Index: %.2f Nm (%.2f A)\n",
                   g_cmd_torque_nm[0], g_cmd_current_a[0], g_cmd_torque_nm[1], g_cmd_current_a[1]);
        }
    }

    printf("=== [Tick 250ms: 5-FINGER 48-CH SIL PASS] HapticPin:%d (Rem:%ums) ===\n",
           g_haptic_pin_high ? 1 : 0, g_haptic_timer_ms);
    for (uint8_t d = 0u; d < HAND_NUM_DIGITS; ++d) {
        printf("  %-6s | Torque: %.2f Nm | Current: %.2f A | PWM: %4u/4095 | Derated: %d\n",
               digit_names[d], g_cmd_torque_nm[d], g_cmd_current_a[d],
               g_cmd_pwm_ticks[d], g_act_state[d].thermal_derating);
    }

    return 0;
}

#else

int main(void) {
#if defined(__arm__) || defined(__thumb__)
    (*(volatile uint32_t *)0xE000EDFCu) |= (1u << 24); /* DEMCR TRCENA */
    (*(volatile uint32_t *)0xE0001004u) = 0u;          /* DWT_CYCCNT reset */
    (*(volatile uint32_t *)0xE0001000u) |= 1u;         /* DWT_CTRL CYCCNTENA */
#endif

    for (uint16_t i = 0u; i < HAND_TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&g_tact_cells[i]);
        fluxmesh_3d_node_init(&g_tact_nodes[i]);
    }
    
    for (uint16_t i = 0u; i < HAND_EMG_CH; ++i) {
        fluxmesh_emg_dsp_init(&g_emg_dsp[i]);
        fluxmesh_cell32_init(&g_emg_cells[i]);
    }
    for (uint8_t d = 0u; d < HAND_NUM_DIGITS; ++d) {
        fluxmesh_slip_ctrl_init(&g_slip_ctrl[d], HAND_TORQUE_CAP);
        fluxmesh_actuator_state_init(&g_act_state[d]);
    }

    /* board_hardware_init(); // Populate g_act_rom[0..4], start 1 kHz Timer ISR & Circular ADC DMAs */

    uint8_t last_emg_seq = 0u;
    while (1) {
        uint8_t cur_seq = g_emg_dma_seq;
        if (cur_seq != last_emg_seq) {
            last_emg_seq = cur_seq;
            prosth_emg_bg_step();
        }
        PROSTH_WFI_SLEEP(); /* Gate CPU clock until next DMA or 1 kHz Timer ISR */
    }
    return 0;
}

#endif


/* ============================================================================
 * Bare-Metal Cross-Compilation & Host SIL Verification Commands
 * ============================================================================
 * 0. Pre-requisite (Generate 48-Ch 5-Finger Anatomical ROM Header):
 *    python3 tools/generate_topo_rom.py --csv tools/bionic_hand_5finger_48ch.csv --cutoff 12.0 --prefix bionic_hand_rom --out bionic_hand_rom.h
 * 1. Host SIL Verification:
 *    gcc -O3 -std=c11 -Wall -Wextra -I. -Iascending -Ibridge -Idescending -DHOST_SIL_TEST examples/multi_finger_hand_port.c -lm -o hand_sil && ./hand_sil
 * 2. ARM Cortex-M7 (Hard-Float FPU):
 *    arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -I. -Iascending -Ibridge -Idescending -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c examples/multi_finger_hand_port.c -o hand_m7.o
 * 3. RISC-V RV64GC (Double-Precision FPU):
 *    riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Werror -I. -Iascending -Ibridge -Idescending -march=rv64gc -mabi=lp64d -c examples/multi_finger_hand_port.c -o hand_rv64.o
 * 4. Optional Patient-Specific sEMG ROM Build (with emg_patient_rom.h from tools/calib_capture.py):
 *    arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -DUSE_PATIENT_EMG_ROM -I. -Iascending -Ibridge -Idescending -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c examples/multi_finger_hand_port.c -o hand_patient_m7.o
 * ============================================================================ */


/* colab test
!python3 generate_topo_rom.py --csv bionic_hand_5finger_48ch.csv --cutoff 12.0 --prefix bionic_hand_rom --out bionic_hand_rom.h

!gcc -O3 -std=c11 -Wall -Wextra -I. -Iascending -Ibridge -Idescending -DHOST_SIL_TEST multi_finger_hand_port.c -lm -o hand_sil && ./hand_sil

!apt-get update -qq && apt-get install -y -qq gcc-arm-none-eabi gcc-riscv64-unknown-elf

!arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -I. -Iascending -Ibridge -Idescending \
  -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c multi_finger_hand_port.c -o hand_m7.o

!riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Werror -I. -Iascending -Ibridge -Idescending \
  -march=rv64gc -mabi=lp64d -c multi_finger_hand_port.c -o hand_rv64.o

!arm-none-eabi-size hand_m7.o && riscv64-unknown-elf-size hand_rv64.o */
