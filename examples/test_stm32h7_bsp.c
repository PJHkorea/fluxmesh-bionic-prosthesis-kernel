/**
 * @file test_stm32h7_bsp.c
 * @brief Host SIL & Cross-Compile Verification Harness for stm32h7_bsp_port.c.
 * @details Mocks STM32H7 CMSIS registers (SCB, TIM1/2/8, DMA1, DMAMUX1, SPI1/2, GPIOB)
 *          to verify register bitfields, interrupt priorities, DMA double-buffer handoff,
 *          and PWM/GPIO hardware register updates without requiring physical silicon.
 *
 * Compile & Run (Host GCC):
 *   gcc -O3 -std=c11 -Wall -Wextra -I. -Iexamples -Iascending -Ibridge -Idescending \
 *       examples/test_stm32h7_bsp.c -lm -o test_stm32h7_bsp && ./test_stm32h7_bsp
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <math.h>

/* ============================================================================
 * 1. Mock STM32H7 CMSIS Hardware Registers & Intrinsics
 * ============================================================================ */
#define STM32H7XX_H /* Prevent inclusion of external vendor header */

typedef struct { volatile uint32_t CPACR; } SCB_Type;
typedef struct {
    volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER;
    volatile uint32_t CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR;
} TIM_TypeDef;
typedef struct {
    volatile uint32_t CR, NDTR, PAR, M0AR, M1AR, FCR;
} DMA_Stream_TypeDef;
typedef struct {
    volatile uint32_t LISR, HISR, LIFCR, HIFCR;
} DMA_TypeDef;
typedef struct { volatile uint32_t CCR; } DMAMUX_Channel_TypeDef;
typedef struct { volatile uint32_t RXDR; } SPI_TypeDef;
typedef struct { volatile uint32_t MODER, BSRR; } GPIO_TypeDef;
typedef struct {
    volatile uint32_t AHB1ENR, AHB4ENR, APB1LENR, APB2ENR;
} RCC_TypeDef;

static SCB_Type               mock_scb;
static TIM_TypeDef            mock_tim1, mock_tim2, mock_tim8;
static DMA_TypeDef            mock_dma1;
static DMA_Stream_TypeDef     mock_dma1_s0, mock_dma1_s1;
static DMAMUX_Channel_TypeDef mock_dmamux_c0, mock_dmamux_c1;
static SPI_TypeDef            mock_spi1, mock_spi2;
static GPIO_TypeDef           mock_gpiob;
static RCC_TypeDef            mock_rcc;
static uint32_t               mock_fpscr = 0U;
static uint32_t               mock_nvic_prio[64];
static bool                   mock_nvic_en[64];
static uint32_t               mock_dcache_inv_calls = 0U;

#define SCB               (&mock_scb)
#define TIM1              (&mock_tim1)
#define TIM2              (&mock_tim2)
#define TIM8              (&mock_tim8)
#define DMA1              (&mock_dma1)
#define DMA1_Stream0      (&mock_dma1_s0)
#define DMA1_Stream1      (&mock_dma1_s1)
#define DMAMUX1_Channel0  (&mock_dmamux_c0)
#define DMAMUX1_Channel1  (&mock_dmamux_c1)
#define SPI1              (&mock_spi1)
#define SPI2              (&mock_spi2)
#define GPIOB             (&mock_gpiob)
#define RCC               (&mock_rcc)

/* Register Bit Definitions */
#define RCC_APB2ENR_TIM1EN    (1UL << 0)
#define RCC_APB2ENR_TIM8EN    (1UL << 1)
#define RCC_APB1LENR_TIM2EN   (1UL << 0)
#define RCC_AHB1ENR_DMA1EN    (1UL << 0)
#define RCC_AHB4ENR_GPIOBEN   (1UL << 1)

#define TIM_CR1_CEN           (1UL << 0)
#define TIM_CR1_CMS_0         (1UL << 5)
#define TIM_CR1_ARPE          (1UL << 7)
#define TIM_DIER_UIE          (1UL << 0)
#define TIM_SR_UIF            (1UL << 0)
#define TIM_EGR_UG            (1UL << 0)
#define TIM_CCMR1_OC1PE       (1UL << 3)
#define TIM_CCMR1_OC1M_Pos    4U
#define TIM_CCMR1_OC2PE       (1UL << 11)
#define TIM_CCMR1_OC2M_Pos    12U
#define TIM_CCMR2_OC3PE       (1UL << 3)
#define TIM_CCMR2_OC3M_Pos    4U
#define TIM_CCMR2_OC4PE       (1UL << 11)
#define TIM_CCMR2_OC4M_Pos    12U
#define TIM_CCER_CC1E         (1UL << 0)
#define TIM_CCER_CC2E         (1UL << 4)
#define TIM_CCER_CC3E         (1UL << 8)
#define TIM_CCER_CC4E         (1UL << 12)
#define TIM_BDTR_MOE          (1UL << 15)

#define DMA_SxCR_EN           (1UL << 0)
#define DMA_SxCR_TCIE         (1UL << 4)
#define DMA_SxCR_CIRC         (1UL << 8)
#define DMA_SxCR_MINC         (1UL << 10)
#define DMA_SxCR_PSIZE_Pos    11U
#define DMA_SxCR_MSIZE_Pos    13U
#define DMA_SxCR_DBM          (1UL << 18)
#define DMA_SxCR_CT           (1UL << 19)
#define DMA_LISR_TCIF0        (1UL << 5)
#define DMA_LISR_TCIF1        (1UL << 11)
#define DMA_LIFCR_CTCIF0      (1UL << 5)
#define DMA_LIFCR_CTCIF1      (1UL << 11)

typedef enum { TIM2_IRQn = 28, DMA1_Stream0_IRQn = 11, DMA1_Stream1_IRQn = 12 } IRQn_Type;

static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline uint32_t __get_FPSCR(void) { return mock_fpscr; }
static inline void __set_FPSCR(uint32_t v) { mock_fpscr = v; }
static inline void NVIC_SetPriority(IRQn_Type irq, uint32_t p) { mock_nvic_prio[irq] = p; }
static inline void NVIC_EnableIRQ(IRQn_Type irq) { mock_nvic_en[irq] = true; }
static inline void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t dsize) {
    (void)addr; (void)dsize; mock_dcache_inv_calls++;
}

/* Provide dummy 48-Ch ROM table for host compilation */
#include "descending/fluxmesh_3d_core.h"
static const MeshTopo3D_ROM bionic_hand_rom_table[48] = { 0 };

/* ============================================================================
 * 2. Include Target BSP (renaming its main() to bsp_main)
 * ============================================================================ */
#define main bsp_main
#include "examples/stm32h7_bsp_port.c"
#undef main

/* ============================================================================
 * 3. Automated Hardware Register & ISR Pipeline Verification
 * ============================================================================ */
int main(void) {
    printf("=== STM32H7 Bare-Metal BSP Verification Suite ===\n\n");

    /* Run board initialization */
    board_hardware_init();

    /* [TEST 1] FPU CPACR & FPSCR Flush-to-Zero (FZ) / Default-NaN (DN) */
    assert((SCB->CPACR & (0xFUL << 20)) == (0xFUL << 20));
    assert((mock_fpscr & (1UL << 24)) != 0U); /* FZ bit */
    assert((mock_fpscr & (1UL << 25)) != 0U); /* DN bit */
    printf("[PASS] Test 1: Cortex-M7 FPU enabled with FZ=1 (Subnormal stall guard) & DN=1\n");

    /* [TEST 2] 5-Axis 12-Bit PWM (TIM1 CH1..4 + TIM8 CH1) & 1 kHz TIM2 Priority */
    assert(TIM1->ARR == 4095U && TIM8->ARR == 4095U);
    assert((TIM1->CR1 & TIM_CR1_CEN) && (TIM8->CR1 & TIM_CR1_CEN));
    assert(TIM2->PSC == 239U && TIM2->ARR == 999U);
    assert(mock_nvic_en[TIM2_IRQn] && mock_nvic_prio[TIM2_IRQn] == 0U);
    printf("[PASS] Test 2: TIM1/TIM8 12-bit PWM (ARR=4095) & TIM2 1 kHz ISR (Priority 0) armed\n");

    /* [TEST 3] Dual Circular Double-Buffer DMAs (SPI1 32-Ch & SPI2 48-Ch) */
    assert(DMAMUX1_Channel0->CCR == 37U && DMA1_Stream0->NDTR == 32U);
    assert(DMAMUX1_Channel1->CCR == 39U && DMA1_Stream1->NDTR == 48U);
    assert((DMA1_Stream0->CR & DMA_SxCR_DBM) && (DMA1_Stream1->CR & DMA_SxCR_DBM));
    assert(mock_nvic_prio[DMA1_Stream0_IRQn] == 1U && mock_nvic_prio[DMA1_Stream1_IRQn] == 1U);
    printf("[PASS] Test 3: Dual DMAMUX (SPI1=37, SPI2=39) & Double-Buffer DMA Streams active\n");

    /* [TEST 4] Simulate DMA1 Stream0 (sEMG) & Stream1 (Tactile) Transfer Complete ISRs */
    for (uint16_t i = 0U; i < 32U; ++i) s_emg_dma_buf[0][i]  = (i < 16U) ? 800.0f : 10.0f;
    for (uint16_t i = 0U; i < 48U; ++i) s_tact_dma_buf[0][i] = 25.0f;

    /* CT=1 means DMA just finished Bank 0 and is now filling Bank 1 */
    DMA1_Stream0->CR |= DMA_SxCR_CT;
    DMA1->LISR |= DMA_LISR_TCIF0;
    DMA1_Stream0_IRQHandler();

    DMA1_Stream1->CR |= DMA_SxCR_CT;
    DMA1->LISR |= DMA_LISR_TCIF1;
    DMA1_Stream1_IRQHandler();

    assert(mock_dcache_inv_calls == 2U);
    assert(g_emg_bank == 1U && g_tact_bank == 1U);
    assert(fabsf(g_emg_ping[0] - 800.0f) < 1e-5f);
    assert(fabsf(g_tact_ping[0] - 25.0f) < 1e-5f);
    printf("[PASS] Test 4: DMA ISRs invalidated DCache & copied 32-Ch EMG + 48-Ch Tactile buffers\n");

    /* [TEST 5] Simulate 1 kHz TIM2 ISR Execution & Hardware Register Updates */
    for (uint8_t d = 0U; d < 5U; ++d) {
        fluxmesh_slip_ctrl_init(&g_slip_ctrl[d], HAND_TORQUE_CAP);
        fluxmesh_actuator_state_init(&g_act_state[d]);
    }
    /* Publish valid Mode 1 grasp intent (2.5 Nm) across CRC8 bridge */
    EmgIntentOutput tx = { .active_mode = 1U, .alive_channels = 32U, .target_base_torque_nm = 2.5f, .confidence = 0.8f };
    fluxmesh_intent_bridge_publish(&tx);

    TIM2->SR |= TIM_SR_UIF;
    TIM2_IRQHandler();

    /* Index finger (CCR2) should begin ramping PWM > 0; Contact >= 8.0f triggers Haptic BSRR */
    assert(TIM1->CCR2 > 0U);
    assert((GPIOB->BSRR & (1UL << 0)) != 0U);
    printf("[PASS] Test 5: TIM2 1 kHz ISR drove TIM1->CCR2=%u/4095 & Haptic Pin HIGH\n", TIM1->CCR2);

    return 0;
}
