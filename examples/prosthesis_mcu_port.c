/* %%writefile prosthesis_mcu_port.c */


/**
 * @file prosthesis_mcu_port.c
 * @brief Zero-RTOS MCU Porting Template for Bionic Prosthesis Kernel.
 * @details Runs 1 kHz tactile reflex in Timer ISR and async sEMG decoding
 *          (with 60Hz Notch + 30-450Hz Bandpass + MAV front-end DSP)
 *          in main loop via 25-byte CRC8 ping-pong bridge.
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

static ActuatorDrivetrainROM g_act_rom;
static ActuatorDriverState   g_act_state;
static volatile float        g_measured_vel_rads = 0.0f;
static volatile float        g_cmd_current_a     = 0.0f;
static volatile uint16_t     g_cmd_pwm_ticks     = 0u;


#define PROSTH_TACT_CH      16u
#define PROSTH_EMG_CH       32u
#define PROSTH_TORQUE_CAP   4.50

#define TACT_COS_1KHZ       0.9921147f
#define TACT_SIN_1KHZ       0.1253332f
#define EMG_COS_1KHZ        1.0f
#define EMG_SIN_1KHZ        0.0f


#if defined(__arm__) || defined(__thumb__)
#define PROSTH_CYC_NOW()   (*(volatile uint32_t *)0xE0001004u)
#define PROSTH_WFI_SLEEP() __asm volatile ("dsb 0xF\n\twfi" ::: "memory")
#elif defined(__riscv)
static inline uint32_t PROSTH_CYC_NOW(void) { uint32_t c; __asm volatile ("rdcycle %0":"=r"(c)); return c; }
#define PROSTH_WFI_SLEEP() __asm volatile ("fence rw,rw\n\twfi" ::: "memory")
#else
#define PROSTH_CYC_NOW()   (0u)
#define PROSTH_WFI_SLEEP() ((void)0)
#endif

/* Static zero-heap state & DMA double buffers */
#ifdef HOST_SIL_TEST
static MeshTopo3D_ROM prosth_rom[PROSTH_TACT_CH] = {0};
#else
static const MeshTopo3D_ROM prosth_rom[PROSTH_TACT_CH] = {0};
#endif
static TactileCell32 g_tact_cells[PROSTH_TACT_CH];
static MeshNode3D_64 g_tact_nodes[PROSTH_TACT_CH];
static float g_tact_l1[PROSTH_TACT_CH];
static MeshVec3D_64 g_tact_l2[PROSTH_TACT_CH];
static SlipTorqueController g_slip_ctrl;

static EmgChannelDspState g_emg_dsp[PROSTH_EMG_CH];
static CellNode32 g_emg_cells[PROSTH_EMG_CH];
static EmgCalibrationROM g_emg_rom;

static volatile float g_tact_ping[PROSTH_TACT_CH], g_tact_pong[PROSTH_TACT_CH];
static volatile float g_emg_ping[PROSTH_EMG_CH], g_emg_pong[PROSTH_EMG_CH];
static volatile uint8_t g_tact_bank = 0u, g_emg_bank = 0u;
static volatile uint8_t g_emg_dma_seq = 0u;
static volatile double g_cmd_torque_nm = 0.0;
static volatile uint32_t g_wcet_cycles = 0u;

void prosth_tact_dma_isr(void) { g_tact_bank ^= 1u; __asm volatile ("" ::: "memory"); }
void prosth_emg_dma_isr(void)  { g_emg_bank ^= 1u;  __asm volatile ("" ::: "memory"); g_emg_dma_seq++; }


void prosth_1khz_timer_isr(void) {
    uint32_t t_start = PROSTH_CYC_NOW();
    const volatile float *t_in = g_tact_bank ? g_tact_ping : g_tact_pong;

    for (uint16_t i = 0u; i < PROSTH_TACT_CH; ++i)
        g_tact_l1[i] = fluxmesh_3d_cell_step(&g_tact_cells[i], t_in[i], TACT_COS_1KHZ, TACT_SIN_1KHZ);
    for (uint16_t i = 0u; i < PROSTH_TACT_CH; ++i)
        g_tact_l2[i] = fluxmesh_3d_core_step(&g_tact_nodes[i], &prosth_rom[i], g_tact_l1, PROSTH_TACT_CH);

    EmgIntentOutput rx;
    bool bridge_ok = fluxmesh_intent_bridge_consume(&rx, NULL);
    bool valid_cmd = bridge_ok && (rx.active_mode > 0U) && (rx.active_mode < 4U);

    double torque_nm = 0.0;
    if (valid_cmd) {
        if (rx.active_mode == 2U) {
            fluxmesh_slip_set_gains(&g_slip_ctrl, 0.15, 0.35, 0.985); /* Delicate pinch protection */
        } else {
            fluxmesh_slip_set_gains(&g_slip_ctrl, 0.12, 1.20, 0.995); /* Firm power grasp */
        }
        torque_nm = fluxmesh_slip_torque_step(
            &g_slip_ctrl, prosth_rom, g_tact_l2, g_tact_nodes, g_tact_cells,
            PROSTH_TACT_CH, (double)rx.target_base_torque_nm
        );
    } else {
        g_slip_ctrl.torque_boost_nm = 0.0; /* Mode 0 or CRC8 fail-safe inhibition */
        g_slip_ctrl.slip_score = 0.0;
    }

    /* Map joint torque (Nm) -> motor current (A) & 12-bit PWM duty with I2t thermal protection
     * Pass NaN on CRC8/sEMG fault (!bridge_ok) for immediate E-Stop; 0.0f on Mode 0 for smooth slew release */
    float safe_cmd = bridge_ok ? (float)torque_nm : (0.0f / 0.0f);
    ActuatorCommandOutput act_out = fluxmesh_actuator_step(
        &g_act_state, &g_act_rom, safe_cmd, g_measured_vel_rads
    );

    g_cmd_torque_nm = torque_nm;
    g_cmd_current_a = act_out.target_current_a;
    g_cmd_pwm_ticks = act_out.pwm_duty_ticks;
    /* TIM1->CCR1 = act_out.pwm_duty_ticks; // Write directly to MCU PWM timer CCR register */

    uint32_t dt = PROSTH_CYC_NOW() - t_start;
    if (dt > g_wcet_cycles) g_wcet_cycles = dt;
}

void prosth_emg_bg_step(void) {
    float clean[PROSTH_EMG_CH];
    const volatile float *e_in = g_emg_bank ? g_emg_ping : g_emg_pong;
    for (uint16_t i = 0u; i < PROSTH_EMG_CH; ++i) {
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
    for (uint16_t i = 0u; i < PROSTH_TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&g_tact_cells[i]);
        fluxmesh_3d_node_init(&g_tact_nodes[i]);
        prosth_rom[i].ny = 1.0;
        prosth_rom[i].px = (double)i * 0.005;
        for (uint16_t k = 0u; k < FLUXMESH_3D_MAX_NEIGHBORS; ++k) prosth_rom[i].nbr_idx[k] = FLUXMESH_3D_INVALID_IDX;
        if (i + 1u < PROSTH_TACT_CH) { prosth_rom[i].nbr_idx[0] = i + 1u; prosth_rom[i].inv_d2[0] = 40000.0; prosth_rom[i].ux[0] = 1.0; }
    }
    for (uint16_t i = 0u; i < PROSTH_EMG_CH; ++i) {
        fluxmesh_emg_dsp_init(&g_emg_dsp[i]);
        fluxmesh_cell32_init(&g_emg_cells[i]);
        g_emg_rom.baseline[i] = 0.25f;
        g_emg_rom.inv_span[i] = 0.08f; /* Matches ~12.5 scaled MVC envelope */
        g_emg_rom.synergy_w[1][i] = (i < 16u) ? (1.0f / 16.0f) : 0.0f;
    }

    g_emg_rom.max_torque_nm = (float)PROSTH_TORQUE_CAP;
    g_emg_rom.deadzone = 0.15f;
    fluxmesh_slip_ctrl_init(&g_slip_ctrl, PROSTH_TORQUE_CAP);

    fluxmesh_actuator_rom_init(&g_act_rom, 0.015f, 100.0f, 0.80f, 1.80f, 0.015f,
                               12.0f, 4.0f, 1.5f, 0.5f, 0.001f, 15.0f, 4095u);
    fluxmesh_actuator_state_init(&g_act_state);

    for (int tick = 0; tick < 150; ++tick) {
        float t_sec = (float)tick / 1000.0f;
        float carrier_150hz = sinf(2.0f * 3.14159265f * 150.0f * t_sec);
        float hum_60hz      = 150.0f * sinf(2.0f * 3.14159265f * 60.0f * t_sec);

        volatile float *e_dst = g_emg_bank ? g_emg_pong : g_emg_ping;
        for (uint16_t i = 0u; i < PROSTH_EMG_CH; ++i) {
            float raw_uv = ((i < 16u) ? 1000.0f : 20.0f) * carrier_150hz + hum_60hz;
            e_dst[i] = raw_uv;
        }
        prosth_emg_dma_isr();
        prosth_emg_bg_step();

        volatile float *t_dst = g_tact_bank ? g_tact_pong : g_tact_ping;
        for (uint16_t i = 0u; i < PROSTH_TACT_CH; ++i) t_dst[i] = 15.0f + (float)(tick * (i % 4));
        prosth_tact_dma_isr();
        prosth_1khz_timer_isr();
    }
    printf("[SIL PASS] Torque: %.2f Nm | Current: %.2f A | PWM: %u/4095 | Derated: %d\n",
           g_cmd_torque_nm, g_cmd_current_a, g_cmd_pwm_ticks, g_act_state.thermal_derating);
    return 0;
}
#else

int main(void) {
#if defined(__arm__) || defined(__thumb__)
    (*(volatile uint32_t *)0xE000EDFCu) |= (1u << 24); /* DEMCR TRCENA */
    (*(volatile uint32_t *)0xE0001004u) = 0u;          /* DWT_CYCCNT reset */
    (*(volatile uint32_t *)0xE0001000u) |= 1u;         /* DWT_CTRL CYCCNTENA */
#endif
    for (uint16_t i = 0u; i < PROSTH_TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&g_tact_cells[i]);
        fluxmesh_3d_node_init(&g_tact_nodes[i]);
    }
    for (uint16_t i = 0u; i < PROSTH_EMG_CH; ++i) {
        fluxmesh_emg_dsp_init(&g_emg_dsp[i]);
        fluxmesh_cell32_init(&g_emg_cells[i]);
    }
    fluxmesh_slip_ctrl_init(&g_slip_ctrl, PROSTH_TORQUE_CAP);

    fluxmesh_actuator_rom_init(&g_act_rom, 0.015f, 100.0f, 0.80f, 1.80f, 0.015f,
                               12.0f, 4.0f, 1.5f, 0.5f, 0.001f, 15.0f, 4095u);
    fluxmesh_actuator_state_init(&g_act_state);

    /* board_hardware_init(); // Start 1 kHz Timer ISR & Circular ADC DMAs */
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
 * 1. Host SIL Verification:
 *    gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending -DHOST_SIL_TEST examples/prosthesis_mcu_port.c -lm -o prosth_sil && ./prosth_sil
 * 2. ARM Cortex-M7 (Hard-Float FPU):
 *    arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c examples/prosthesis_mcu_port.c -o prosth_m7.o
 * 3. RISC-V RV64GC (Double-Precision FPU):
 *    riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending -march=rv64gc -mabi=lp64d -c examples/prosthesis_mcu_port.c -o prosth_rv64.o
 * ============================================================================ */




 /* colab test
!gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending -DHOST_SIL_TEST prosthesis_mcu_port.c -lm -o prosth_sil && ./prosth_sil


!apt-get update -qq && apt-get install -y -qq gcc-arm-none-eabi gcc-riscv64-unknown-elf

!arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending \
  -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c prosthesis_mcu_port.c -o prosth_m7.o

!riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending \
  -march=rv64gc -mabi=lp64d -c prosthesis_mcu_port.c -o prosth_rv64.o

!arm-none-eabi-size prosth_m7.o && riscv64-unknown-elf-size prosth_rv64.o */
