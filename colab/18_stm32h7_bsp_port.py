%%writefile stm32h7_bsp_port.c

/**
 * @file stm32h7_bsp_port.c
 * @brief Reference Bare-Metal Board Support Package (BSP) for STM32H743/H750 (Cortex-M7).
 * @details Connects multi_finger_hand_port.c to STM32H7 hardware peripherals:
 *          - FPU Hardware Flush-to-Zero (FZ) & Default-NaN (DN)
 *          - 29.3 kHz Center-Aligned 12-bit PWM (TIM1 CH1..4 + TIM8 CH1)
 *          - 1 kHz Hard Real-Time Timer ISR (TIM2, NVIC Priority 0)
 *          - Double-Buffered Circular SPI DMA (SPI1 32-Ch sEMG + SPI2 48-Ch Tactile)
 *            with L1 DCache invalidation and D2/AXI SRAM placement.
 * @note Requires CMSIS device header ("stm32h7xx.h") from STM32CubeH7.
 */

#ifndef STM32H7XX_H
#include "stm32h7xx.h"
#endif
#include <stdint.h>
#include <stdbool.h>
#include <string.h>


/* Unity-build inclusion: renames kernel main() so multi_finger_hand_port.c
 * requires zero modifications while giving direct zero-overhead access to static state.
 * Note: Build ONLY stm32h7_bsp_port.c (exclude multi_finger_hand_port.c from standalone build). */
#define main kernel_main_loop
#include "multi_finger_hand_port.c"
#undef main

/* Place DMA buffers in DMA-accessible SRAM (D2 SRAM1 @ 0x30000000 or AXI SRAM @ 0x24000000),
 * NOT in DTCM (0x20000000), which is unreachable by DMA1/DMA2 on STM32H7.
 * Aligned to 32-byte L1 DCache line size. */
#if defined(__GNUC__)
#define DMA_BUFFER_ATTR __attribute__((section(".RAM_D2"), aligned(32)))
#else
#define DMA_BUFFER_ATTR __attribute__((aligned(32)))
#endif

DMA_BUFFER_ATTR static volatile float s_emg_dma_buf[2][32];
DMA_BUFFER_ATTR static volatile float s_tact_dma_buf[2][48];


/* 1. Enable Hardware DP-FPU & Flush-to-Zero (FZ) / Default-NaN (DN) */
static inline void stm32h7_fpu_init(void) {
    SCB->CPACR |= (0xFUL << 20); /* CP10, CP11 Full Access */
    __DSB();
    __ISB();

    uint32_t fpscr = __get_FPSCR();
    fpscr |= (1UL << 24) | (1UL << 25); /* FZ=1 (prevent subnormal stalls), DN=1 */
    __set_FPSCR(fpscr);
}

/* 2. 5-Axis 12-Bit Center-Aligned PWM (TIM1 CH1..4: Thumb..Ring, TIM8 CH1: Pinky) */
static void stm32h7_pwm_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN;

    /* 240 MHz Timer Clock / (4095 * 2) ~= 29.3 kHz Ultrasonic Silent PWM */
    TIM1->PSC   = 0U;
    TIM1->ARR   = 4095U;
    TIM1->CR1   = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                  (6U << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->BDTR  = TIM_BDTR_MOE;

    /* 5th Digit (Pinky) on TIM8 CH1 */
    TIM8->PSC   = 0U;
    TIM8->ARR   = 4095U;
    TIM8->CR1   = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
    TIM8->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM8->CCER  = TIM_CCER_CC1E;
    TIM8->BDTR  = TIM_BDTR_MOE;

    TIM1->EGR = TIM_EGR_UG;
    TIM8->EGR = TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
    TIM8->CR1 |= TIM_CR1_CEN;
}

/* 3. 1 kHz Hard Real-Time Timer ISR (TIM2, NVIC Priority 0) */
static void stm32h7_tim2_1khz_init(void) {
    RCC->APB1LENR |= RCC_APB1LENR_TIM2EN;

    /* 240 MHz Timer Clock -> 1 MHz (PSC=239) -> 1 kHz (ARR=999) */
    TIM2->PSC  = 239U;
    TIM2->ARR  = 999U;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0U;

    NVIC_SetPriority(TIM2_IRQn, 0U); /* Highest preemption priority */
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 |= TIM_CR1_CEN;
}

/* 4. Dual Circular Double-Buffer DMAs: SPI1 (32-Ch sEMG) & SPI2 (48-Ch Tactile) */
static void stm32h7_dma_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;

    /* Stream 0: SPI1_RX (32-Ch sEMG AFE) */
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream0->CR & DMA_SxCR_EN) {}
    DMAMUX1_Channel0->CCR = 37U; /* STM32H7 SPI1_RX request ID */
    DMA1_Stream0->PAR  = (uint32_t)&(SPI1->RXDR);
    DMA1_Stream0->M0AR = (uint32_t)s_emg_dma_buf[0];
    DMA1_Stream0->M1AR = (uint32_t)s_emg_dma_buf[1];
    DMA1_Stream0->NDTR = 32U;
    DMA1_Stream0->CR   = (2U << DMA_SxCR_MSIZE_Pos) | (2U << DMA_SxCR_PSIZE_Pos) |
                         DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_DBM | DMA_SxCR_TCIE;
    NVIC_SetPriority(DMA1_Stream0_IRQn, 1U);
    NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    DMA1_Stream0->CR |= DMA_SxCR_EN;

    /* Stream 1: SPI2_RX (48-Ch 3D Tactile Array) */
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream1->CR & DMA_SxCR_EN) {}
    DMAMUX1_Channel1->CCR = 39U; /* STM32H7 SPI2_RX request ID */
    DMA1_Stream1->PAR  = (uint32_t)&(SPI2->RXDR);
    DMA1_Stream1->M0AR = (uint32_t)s_tact_dma_buf[0];
    DMA1_Stream1->M1AR = (uint32_t)s_tact_dma_buf[1];
    DMA1_Stream1->NDTR = 48U;
    DMA1_Stream1->CR   = (2U << DMA_SxCR_MSIZE_Pos) | (2U << DMA_SxCR_PSIZE_Pos) |
                         DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_DBM | DMA_SxCR_TCIE;
    NVIC_SetPriority(DMA1_Stream1_IRQn, 1U);
    NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    DMA1_Stream1->CR |= DMA_SxCR_EN;
}

/* 5. Board Initialization Entry Point (called from multi_finger_hand_port.c main) */
void board_hardware_init(void) {
    stm32h7_fpu_init();

    /* Initialize 5-axis drivetrain ROM (Maxon DCX 14L + 100:1 planetary gearhead) */
    for (uint8_t d = 0U; d < 5U; ++d) {
        float peak_i = (d == 0U) ? 4.5f : 4.0f;
        float cont_i = (d == 0U) ? 1.8f : 1.5f;
        fluxmesh_actuator_rom_init(
            &g_act_rom[d], 0.015f, 100.0f, 0.80f, 1.80f, 0.015f,
            12.0f, peak_i, cont_i, 0.5f, 0.001f, 15.0f, 4095U
        );
    }

    /* Configure Haptic GPIO (PB0 Output) & Motor H-Bridge Phase/Direction Pins */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    GPIOB->MODER = (GPIOB->MODER & ~(3UL << 0)) | (1UL << 0);
    /* Note: Configure GPIO AF muxing for TIM1/TIM8 PWM outputs, SPI1/SPI2 pins, and DRV8876 DIR pins */

    stm32h7_pwm_init();
    stm32h7_dma_init();
    stm32h7_tim2_1khz_init();
}

/* ============================================================================
 * Hardware Interrupt Service Routines (Vector Table Handlers)
 * ============================================================================ */

void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR = ~TIM_SR_UIF;

        prosth_1khz_timer_isr();

        /* Update 5-axis PWM compare registers immediately */
        TIM1->CCR1 = g_cmd_pwm_ticks[0]; /* Thumb  */
        TIM1->CCR2 = g_cmd_pwm_ticks[1]; /* Index  */
        TIM1->CCR3 = g_cmd_pwm_ticks[2]; /* Middle */
        TIM1->CCR4 = g_cmd_pwm_ticks[3]; /* Ring   */
        TIM8->CCR1 = g_cmd_pwm_ticks[4]; /* Pinky  */

        /* Atomic non-blocking 50 ms haptic motor pin control */
        GPIOB->BSRR = g_haptic_pin_high ? (1UL << 0) : (1UL << 16);
    }
}

void DMA1_Stream0_IRQHandler(void) {
    if (DMA1->LISR & DMA_LISR_TCIF0) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF0;

        uint32_t finished_bank = (DMA1_Stream0->CR & DMA_SxCR_CT) ? 0U : 1U;
        SCB_InvalidateDCache_by_Addr((uint32_t*)s_emg_dma_buf[finished_bank], 32U * sizeof(float));

        volatile float *dst = g_emg_bank ? g_emg_pong : g_emg_ping;
        memcpy((void*)dst, (const void*)s_emg_dma_buf[finished_bank], 32U * sizeof(float));

        prosth_emg_dma_isr();
    }
}


void DMA1_Stream1_IRQHandler(void) {
    if (DMA1->LISR & DMA_LISR_TCIF1) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1;

        uint32_t finished_bank = (DMA1_Stream1->CR & DMA_SxCR_CT) ? 0U : 1U;
        SCB_InvalidateDCache_by_Addr((uint32_t*)s_tact_dma_buf[finished_bank], 48U * sizeof(float));

        volatile float *dst = g_tact_bank ? g_tact_pong : g_tact_ping;
        memcpy((void*)dst, (const void*)s_tact_dma_buf[finished_bank], 48U * sizeof(float));

        prosth_tact_dma_isr();
    }
}

#ifndef TEST_STM32H7_BSP
int main(void) {
    board_hardware_init();
    return kernel_main_loop();
}
#endif
