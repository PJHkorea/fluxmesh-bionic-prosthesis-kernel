%%writefile test_riscv_bsp.c
/**
 * @file test_riscv_bsp.c
 * @brief Host SIL & Cross-Compile Verification Harness for riscv_bsp_port.c.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <math.h>

/* ============================================================================
 * 1. Mock RISC-V Memory-Mapped Peripherals (CLINT, PLIC, PWM, GPIO, DMA)
 * ============================================================================ */
static uint8_t mock_clint_mem[0x10000];
static uint8_t mock_plic_mem[0x201000];
static uint8_t mock_pwm0_mem[0x100];
static uint8_t mock_pwm1_mem[0x100];
static uint8_t mock_gpio_mem[0x100];
static uint8_t mock_dma_mem[0x100];

#define RISCV_CLINT_BASE  ((uintptr_t)mock_clint_mem)
#define RISCV_PLIC_BASE   ((uintptr_t)mock_plic_mem)
#define RISCV_PWM0_BASE   ((uintptr_t)mock_pwm0_mem)
#define RISCV_PWM1_BASE   ((uintptr_t)mock_pwm1_mem)
#define RISCV_GPIO_BASE   ((uintptr_t)mock_gpio_mem)
#define RISCV_DMA_BASE    ((uintptr_t)mock_dma_mem)

/* Note: In the Google Colab sequential track, 'bionic_hand_rom.h' is already
 * generated in /content/ by Cell 15, so the dummy fallback table below is
 * commented out to prevent redefinition. Uncomment if compiling standalone. */
/* #include "fluxmesh_3d_core.h"
 * static const MeshTopo3D_ROM bionic_hand_rom_table[48] = { 0 }; */


/* ============================================================================
 * 2. Include Target RISC-V BSP cleanly
 * ============================================================================ */
#define TEST_RISCV_BSP
#include "riscv_bsp_port.c"



/* ============================================================================
 * 3. Automated RISC-V Hardware Register & Trap ISR Verification
 * ============================================================================ */
int main(void) {
    printf("=== RISC-V RV64GC Bare-Metal BSP Verification Suite ===\n\n");

    /* Set initial machine timer counter before board init */
    CLINT_MTIME = 50000ULL;
    board_hardware_init();

    /* [TEST 1] CLINT 1 kHz Machine Timer Arming (mtime + 10,000 ticks @ 10 MHz) */
    assert(CLINT_MTIMECMP == 60000ULL);
    printf("[PASS] Test 1: RISC-V CLINT 1 kHz timer armed (mtime=50000 -> mtimecmp=60000)\n");

    /* [TEST 2] 5-Axis 12-Bit Center-Aligned PWM (PWM0 CH0..3 + PWM1 CH0) */
    assert(RISCV_PWM0->PWMCMP0 == 4095U && RISCV_PWM1->PWMCMP0 == 4095U);
    assert((RISCV_PWM0->PWMCFG & (1U << 13)) != 0U);
    printf("[PASS] Test 2: RISC-V PWM0/PWM1 12-bit center-aligned PWM (PWMCMP0=4095) active\n");

    /* [TEST 3] PLIC Interrupt Routing & Dual Double-Buffer DMA Streams */
    assert(PLIC_PRIO_IRQ1 == 1U && PLIC_PRIO_IRQ2 == 1U);
    assert(PLIC_ENABLE_M0 == ((1U << PLIC_IRQ_DMA_EMG) | (1U << PLIC_IRQ_DMA_TACT)));
    assert(RISCV_DMA_CH0->NDTR == 32U && RISCV_DMA_CH1->NDTR == 48U);
    assert((RISCV_DMA_CH0->CR & RV_DMA_CR_DBM) && (RISCV_DMA_CH1->CR & RV_DMA_CR_DBM));
    printf("[PASS] Test 3: PLIC (IRQ1=sEMG, IRQ2=Tactile) & Double-Buffer DMAs active\n");

    /* [TEST 4] Simulate PLIC External DMA ISRs (fence iorw, iorw + Claim/Complete) */
    for (uint16_t i = 0U; i < 32U; ++i) s_emg_dma_buf[0][i]  = (i < 16U) ? 800.0f : 10.0f;
    for (uint16_t i = 0U; i < 48U; ++i) s_tact_dma_buf[0][i] = 25.0f;

    /* CT=1 means DMA finished Bank 0 and is now filling Bank 1 */
    RISCV_DMA_CH0->CR |= RV_DMA_CR_CT;
    RISCV_DMA_CH0->STATUS |= RV_DMA_ST_TCIF;
    PLIC_CLAIM_M0 = PLIC_IRQ_DMA_EMG;
    riscv_plic_external_isr();
    assert(PLIC_CLAIM_M0 == PLIC_IRQ_DMA_EMG); /* Verify PLIC completion writeback */

    RISCV_DMA_CH1->CR |= RV_DMA_CR_CT;
    RISCV_DMA_CH1->STATUS |= RV_DMA_ST_TCIF;
    PLIC_CLAIM_M0 = PLIC_IRQ_DMA_TACT;
    riscv_plic_external_isr();
    assert(PLIC_CLAIM_M0 == PLIC_IRQ_DMA_TACT);

    assert(g_emg_bank == 1U && g_tact_bank == 1U);
    assert(fabsf(g_emg_ping[0] - 800.0f) < 1e-5f);
    assert(fabsf(g_tact_ping[0] - 25.0f) < 1e-5f);
    printf("[PASS] Test 4: PLIC DMA ISRs executed fence iorw & copied 32-Ch EMG + 48-Ch Tactile\n");

    /* [TEST 5] Simulate 1 kHz CLINT Timer ISR Execution & Hardware Register Updates */
    for (uint16_t i = 0U; i < HAND_TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&g_tact_cells[i]);
        fluxmesh_3d_node_init(&g_tact_nodes[i]);
    }
    for (uint8_t d = 0U; d < 5U; ++d) {
        fluxmesh_slip_ctrl_init(&g_slip_ctrl[d], HAND_TORQUE_CAP);
        fluxmesh_actuator_state_init(&g_act_state[d]);
    }
    EmgIntentOutput tx = { .active_mode = 1U, .alive_channels = 32U, .target_base_torque_nm = 2.5f, .confidence = 0.8f };
    fluxmesh_intent_bridge_publish(&tx);

    riscv_clint_timer_isr();

    assert(CLINT_MTIMECMP == 70000ULL); /* Drift-free +10,000 tick increment */
    assert(RISCV_PWM0->PWMCMP2 > 0U);
    assert((RISCV_GPIO0->OUTPUT_VAL & (1U << 0)) != 0U);
    printf("[PASS] Test 5: CLINT 1 kHz ISR stepped mtimecmp=70000, PWMCMP2=%u/4095 & Haptic HIGH\n", RISCV_PWM0->PWMCMP2);

    return 0;
}



/* !gcc -O3 -std=c11 -Wall -Wextra -I. -Iexamples -Iascending -Ibridge -Idescending \
    test_riscv_bsp.c -lm -o test_riscv_bsp && ./test_riscv_bsp  */
