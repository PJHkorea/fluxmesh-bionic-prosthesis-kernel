%%writefile riscv_bsp_port.c
/**
 * @file riscv_bsp_port.c
 * @brief Reference Bare-Metal Board Support Package (BSP) for RISC-V RV64GC (SiFive / QEMU virt).
 * @details Connects multi_finger_hand_port.c to standard RISC-V hardware peripherals:
 *          - Hardware FPU Activation (mstatus.FS) & FCSR Initialization
 *          - 12-Bit Center-Aligned 5-Axis PWM (PWM0 CH0..3 + PWM1 CH0)
 *          - 1 kHz Drift-Free CLINT Machine Timer ISR (mtime / mtimecmp, mcause = 7)
 *          - PLIC External Interrupt Routing (DMA1 sEMG IRQ 1 & DMA2 Tactile IRQ 2, mcause = 11)
 *            with hardware `fence iorw, iorw` memory ordering.
 */

#include <stdint.h>
#include <stdbool.h>


static inline void riscv_copy_f32(volatile float *dst, const volatile float *src, uint32_t count) {
    for (uint32_t i = 0U; i < count; ++i) {
        dst[i] = src[i];
    }
}


/* Unity-build inclusion: renames kernel main() so multi_finger_hand_port.c
 * requires zero modifications while giving direct zero-overhead access to static state. */
#define main kernel_main_loop
#include "multi_finger_hand_port.c"
#undef main

/* ============================================================================
 * Standard RISC-V Memory-Mapped Peripheral Base Addresses (SiFive / QEMU virt)
 * ============================================================================ */
#ifndef RISCV_CLINT_BASE
#define RISCV_CLINT_BASE      0x02000000UL
#define RISCV_PLIC_BASE       0x0C000000UL
#define RISCV_PWM0_BASE       0x10020000UL
#define RISCV_PWM1_BASE       0x10021000UL
#define RISCV_GPIO_BASE       0x10012000UL
#define RISCV_DMA_BASE        0x10030000UL
#endif

#define RISCV_CLINT_TICK_1KHZ 10000ULL /* 10 MHz mtime clock / 1000 Hz = 10,000 ticks */

/* CLINT Registers */
#define CLINT_MTIMECMP        (*(volatile uint64_t *)(RISCV_CLINT_BASE + 0x4000UL))
#define CLINT_MTIME           (*(volatile uint64_t *)(RISCV_CLINT_BASE + 0xBFF8UL))

/* PWM Registers (SiFive Freedom-compatible 12-bit PWM) */
typedef struct {
    volatile uint32_t PWMCFG;
    volatile uint32_t RESERVED0;
    volatile uint32_t PWMCOUNT;
    volatile uint32_t RESERVED1;
    volatile uint32_t PWMS;
    volatile uint32_t RESERVED2[3];
    volatile uint32_t PWMCMP0; /* Period / Top (4095) */
    volatile uint32_t PWMCMP1; /* Channel 0 Duty */
    volatile uint32_t PWMCMP2; /* Channel 1 Duty */
    volatile uint32_t PWMCMP3; /* Channel 2 Duty */
    volatile uint32_t PWMCMP4; /* Channel 3 Duty */
} RISCV_PWM_TypeDef;

#define RISCV_PWM0            ((RISCV_PWM_TypeDef *)RISCV_PWM0_BASE)
#define RISCV_PWM1            ((RISCV_PWM_TypeDef *)RISCV_PWM1_BASE)

/* 32-Byte cache-line aligned Double-Buffer DMA arrays */
__attribute__((aligned(32))) static volatile float s_emg_dma_buf[2][32];
__attribute__((aligned(32))) static volatile float s_tact_dma_buf[2][48];

/* 1. Enable Hardware FPU (mstatus.FS = Initial) & Clear FCSR Flags */
static inline void riscv_fpu_init(void) {
#if defined(__riscv) && !defined(TEST_RISCV_BSP)
    uint64_t fs_mask = (1ULL << 13); /* mstatus.FS = 01 (Initial) */
    __asm__ volatile("csrs mstatus, %0" :: "r"(fs_mask));
    __asm__ volatile("fscsr zero");
#endif
}

/* 2. 5-Axis 12-Bit Center-Aligned PWM (PWM0 CH1..4: Thumb..Ring, PWM1 CH1: Pinky) */
static void riscv_pwm_init(void) {
    /* Bit 12: pwmzerocmp (reset on PWMCMP0=4095), Bit 13: pwmcenter, Bit 9: pwmenalways */
    const uint32_t pwm_cfg = (1U << 13) | (1U << 12) | (1U << 9);

    RISCV_PWM0->PWMCMP0 = 4095U;
    RISCV_PWM0->PWMCMP1 = 0U;
    RISCV_PWM0->PWMCMP2 = 0U;
    RISCV_PWM0->PWMCMP3 = 0U;
    RISCV_PWM0->PWMCMP4 = 0U;
    RISCV_PWM0->PWMCFG  = pwm_cfg;

    RISCV_PWM1->PWMCMP0 = 4095U;
    RISCV_PWM1->PWMCMP1 = 0U;
    RISCV_PWM1->PWMCFG  = pwm_cfg;
}

/* 3. 1 kHz Drift-Free CLINT Machine Timer Setup (mcause = 7) */
static void riscv_clint_1khz_init(void) {
    CLINT_MTIMECMP = CLINT_MTIME + RISCV_CLINT_TICK_1KHZ;
#if defined(__riscv) && !defined(TEST_RISCV_BSP)
    uint64_t mie_mtie = (1ULL << 7);  /* Machine Timer Interrupt Enable */
    uint64_t mstatus_mie = (1ULL << 3); /* Global Machine Interrupt Enable */
    __asm__ volatile("csrs mie, %0" :: "r"(mie_mtie));
    __asm__ volatile("csrs mstatus, %0" :: "r"(mstatus_mie));
#endif
}

/* ============================================================================
 * RISC-V PLIC, GPIO & Dual Double-Buffer DMA Register Definitions
 * ============================================================================ */
#define PLIC_PRIO_IRQ1        (*(volatile uint32_t *)(RISCV_PLIC_BASE + 0x000004UL))
#define PLIC_PRIO_IRQ2        (*(volatile uint32_t *)(RISCV_PLIC_BASE + 0x000008UL))
#define PLIC_ENABLE_M0        (*(volatile uint32_t *)(RISCV_PLIC_BASE + 0x002000UL))
#define PLIC_THRESH_M0        (*(volatile uint32_t *)(RISCV_PLIC_BASE + 0x200000UL))
#define PLIC_CLAIM_M0         (*(volatile uint32_t *)(RISCV_PLIC_BASE + 0x200004UL))

#define PLIC_IRQ_DMA_EMG      1U
#define PLIC_IRQ_DMA_TACT     2U

typedef struct {
    volatile uint32_t INPUT_VAL;
    volatile uint32_t INPUT_EN;
    volatile uint32_t OUTPUT_EN;
    volatile uint32_t OUTPUT_VAL;
} RISCV_GPIO_TypeDef;

typedef struct {
    volatile uint32_t  CR;       /* Bit 0: EN, Bit 1: CIRC, Bit 2: DBM, Bit 3: TCIE, Bit 4: CT */
    volatile uint32_t  NDTR;
    volatile uint32_t  STATUS;   /* Bit 0: TCIF */
    volatile uint32_t  RESERVED;
    volatile uintptr_t PAR;
    volatile uintptr_t M0AR;
    volatile uintptr_t M1AR;
} RISCV_DMA_Ch_TypeDef;

#define RISCV_GPIO0           ((RISCV_GPIO_TypeDef *)RISCV_GPIO_BASE)
#define RISCV_DMA_CH0         ((RISCV_DMA_Ch_TypeDef *)(RISCV_DMA_BASE + 0x00UL))
#define RISCV_DMA_CH1         ((RISCV_DMA_Ch_TypeDef *)(RISCV_DMA_BASE + 0x40UL))

#define RV_DMA_CR_EN          (1U << 0)
#define RV_DMA_CR_CIRC        (1U << 1)
#define RV_DMA_CR_DBM         (1U << 2)
#define RV_DMA_CR_TCIE        (1U << 3)
#define RV_DMA_CR_CT          (1U << 4)
#define RV_DMA_ST_TCIF        (1U << 0)

static inline void riscv_fence_iorw(void) {
#if defined(__riscv) && !defined(TEST_RISCV_BSP)
    __asm__ volatile("fence iorw, iorw" ::: "memory");
#else
    __asm__ volatile("" ::: "memory");
#endif
}

/* 4. Dual Circular Double-Buffer DMAs & PLIC Interrupt Routing */
static void riscv_dma_plic_init(void) {
    /* Channel 0: SPI1_RX (32-Ch sEMG AFE -> PLIC IRQ 1) */
    RISCV_DMA_CH0->CR   = 0U;
    RISCV_DMA_CH0->PAR  = (uintptr_t)0x10014048UL; /* SPI1 RXDATA MMIO */
    RISCV_DMA_CH0->M0AR = (uintptr_t)s_emg_dma_buf[0];
    RISCV_DMA_CH0->M1AR = (uintptr_t)s_emg_dma_buf[1];
    RISCV_DMA_CH0->NDTR = 32U;
    RISCV_DMA_CH0->CR   = RV_DMA_CR_EN | RV_DMA_CR_CIRC | RV_DMA_CR_DBM | RV_DMA_CR_TCIE;

    /* Channel 1: SPI2_RX (48-Ch 3D Tactile Array -> PLIC IRQ 2) */
    RISCV_DMA_CH1->CR   = 0U;
    RISCV_DMA_CH1->PAR  = (uintptr_t)0x10024048UL; /* SPI2 RXDATA MMIO */
    RISCV_DMA_CH1->M0AR = (uintptr_t)s_tact_dma_buf[0];
    RISCV_DMA_CH1->M1AR = (uintptr_t)s_tact_dma_buf[1];
    RISCV_DMA_CH1->NDTR = 48U;
    RISCV_DMA_CH1->CR   = RV_DMA_CR_EN | RV_DMA_CR_CIRC | RV_DMA_CR_DBM | RV_DMA_CR_TCIE;

    /* Configure PLIC Priorities & Hart 0 Machine Enable */
    PLIC_PRIO_IRQ1 = 1U;
    PLIC_PRIO_IRQ2 = 1U;
    PLIC_THRESH_M0 = 0U;
    PLIC_ENABLE_M0 = (1U << PLIC_IRQ_DMA_EMG) | (1U << PLIC_IRQ_DMA_TACT);

#if defined(__riscv) && !defined(TEST_RISCV_BSP)
    uint64_t mie_meie = (1ULL << 11); /* Machine External Interrupt Enable */
    __asm__ volatile("csrs mie, %0" :: "r"(mie_meie));
#endif
}

/* 5. Board Initialization Entry Point */
void board_hardware_init(void) {
    riscv_fpu_init();

    /* Initialize 5-axis drivetrain ROM (Maxon DCX 14L + 100:1 planetary gearhead) */
    for (uint8_t d = 0U; d < 5U; ++d) {
        float peak_i = (d == 0U) ? 4.5f : 4.0f;
        float cont_i = (d == 0U) ? 1.8f : 1.5f;
        fluxmesh_actuator_rom_init(
            &g_act_rom[d], 0.015f, 100.0f, 0.80f, 1.80f, 0.015f,
            12.0f, peak_i, cont_i, 0.5f, 0.001f, 15.0f, 4095U
        );
    }

    /* Configure Haptic GPIO Pin 0 as Output */
    RISCV_GPIO0->OUTPUT_EN |= (1U << 0);
    RISCV_GPIO0->OUTPUT_VAL &= ~(1U << 0);

    riscv_pwm_init();
    riscv_dma_plic_init();
    riscv_clint_1khz_init();
}

/* ============================================================================
 * RISC-V Machine-Mode Trap & Interrupt Handlers
 * ============================================================================ */

void riscv_clint_timer_isr(void) {
    /* Drift-free monotonic increment */
    CLINT_MTIMECMP += RISCV_CLINT_TICK_1KHZ;

    prosth_1khz_timer_isr();

    /* Update 5-axis 12-bit PWM compare registers immediately */
    RISCV_PWM0->PWMCMP1 = g_cmd_pwm_ticks[0]; /* Thumb  */
    RISCV_PWM0->PWMCMP2 = g_cmd_pwm_ticks[1]; /* Index  */
    RISCV_PWM0->PWMCMP3 = g_cmd_pwm_ticks[2]; /* Middle */
    RISCV_PWM0->PWMCMP4 = g_cmd_pwm_ticks[3]; /* Ring   */
    RISCV_PWM1->PWMCMP1 = g_cmd_pwm_ticks[4]; /* Pinky  */

    /* Non-blocking 50 ms haptic motor pin control */
    if (g_haptic_pin_high) {
        RISCV_GPIO0->OUTPUT_VAL |= (1U << 0);
    } else {
        RISCV_GPIO0->OUTPUT_VAL &= ~(1U << 0);
    }
}

void riscv_plic_external_isr(void) {
    uint32_t irq = PLIC_CLAIM_M0;
    if (irq == PLIC_IRQ_DMA_EMG) {
        RISCV_DMA_CH0->STATUS &= ~RV_DMA_ST_TCIF;
        riscv_fence_iorw();

        uint32_t finished_bank = (RISCV_DMA_CH0->CR & RV_DMA_CR_CT) ? 0U : 1U;
        volatile float *dst = g_emg_bank ? g_emg_pong : g_emg_ping;
        riscv_copy_f32(dst, s_emg_dma_buf[finished_bank], 32U);


        prosth_emg_dma_isr();
    } else if (irq == PLIC_IRQ_DMA_TACT) {
        RISCV_DMA_CH1->STATUS &= ~RV_DMA_ST_TCIF;
        riscv_fence_iorw();

        uint32_t finished_bank = (RISCV_DMA_CH1->CR & RV_DMA_CR_CT) ? 0U : 1U;
        volatile float *dst = g_tact_bank ? g_tact_pong : g_tact_ping;
        riscv_copy_f32(dst, s_tact_dma_buf[finished_bank], 48U);


        prosth_tact_dma_isr();
    }
    if (irq != 0U) {
        PLIC_CLAIM_M0 = irq; /* Complete PLIC interrupt */
    }
}

#if defined(__riscv) && !defined(TEST_RISCV_BSP)
__attribute__((interrupt("machine")))
void riscv_machine_trap_handler(void) {
    uint64_t mcause;
    __asm__ volatile("csrr %0, mcause" : "=r"(mcause));
    uint64_t code = mcause & 0x7FFFFFFFFFFFFFFFULL;
    if ((mcause >> 63) && (code == 7ULL)) {
        riscv_clint_timer_isr();
    } else if ((mcause >> 63) && (code == 11ULL)) {
        riscv_plic_external_isr();
    }
}
#endif

#ifndef TEST_RISCV_BSP
int main(void) {
    board_hardware_init();
    return kernel_main_loop();
}
#endif


/* !riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Wextra -I. -march=rv64gc -mabi=lp64d -c riscv_bsp_port.c -o riscv_bsp.o && riscv64-unknown-elf-size riscv_bsp.o */
