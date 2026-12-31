/* %%writefile sensory_feedback_port.c */
/**
 * @file sensory_feedback_port.c
 * @brief Charge-Balanced Biphasic TENS Sensory Feedback Safety Interlock Module.
 * @details Maps 48-Ch 3D tactile contact pressure and incipient slip vectors into
 *          non-blocking, charge-balanced biphasic transcutaneous electrical nerve
 *          stimulation (TENS) commands with strict IEC 60601-2-10 inspired safety guards:
 *          1. Symmetric Biphasic Waveform (+I 1ms -> 0mA 1ms -> -I 1ms) -> Zero Net DC Charge.
 *          2. Cumulative Net-Charge Drift Fuse (Latches permanent E-Stop if |Q_net| > 2.0 uC).
 *          3. Hard Current (15.0 mA) & Frequency (50 Hz) Clamping.
 *          4. sEMG Artifact Blanking Flag during & immediately after pulse delivery.
 *          5. Self-contained Host SIL & Safety Fault-Injection Verification Suite.
 *
 * Compile & Run (Host SIL Verification):
 *   gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending \
 *       examples/sensory_feedback_port.c -lm -o tens_sil && ./tens_sil
 *
 * @warning Compile with -O2 or -O3. Never use -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ========================================================================== */
/* Medical Safety Constants & Hardware Clamping Limits (1 kHz Control Tick)   */
/* ========================================================================== */
#define TENS_MAX_CURRENT_MA       15.0f   /* Hard physiological ceiling (15 mA) */
#define TENS_MIN_FREQ_HZ          5.0f    /* Base contact pulse rate (5 Hz) */
#define TENS_MAX_FREQ_HZ          50.0f   /* Max slip-alert pulse rate (50 Hz) */
#define TENS_CONTACT_THRESH       8.0f    /* Minimum tactile pressure to initiate feedback */
#define TENS_PRESSURE_FULL_SCALE  60.0f   /* Tactile pressure mapping to 15.0 mA */
#define TENS_NET_CHARGE_FUSE_UC   2.0f    /* Max allowed DC charge imbalance (2.0 uC) */
#define TENS_BLANKING_HOLD_MS     4U      /* Post-pulse sEMG artifact blanking window (4 ms) */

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
} TensInterlockState;

typedef struct {
    float dac_current_ma;         /* Signed biphasic DAC command [-15.0f, +15.0f] mA */
    bool  emg_blanking_active;    /* True during pulse + 4 ms recovery to block sEMG artifacts */
    bool  fault_latched;          /* True if safety interlock tripped */
} TensStimOutput;

static inline float tens_clamp_f32(float x, float lo, float hi) {
    x = (x < lo) ? lo : x;
    return (x > hi) ? hi : x;
}

static inline float tens_abs_f32(float x) {
    return (x < 0.0f) ? -x : x;
}

/**
 * @brief Initializes TENS safety interlock state to zero-current idle.
 */
static inline void fluxmesh_tens_init(TensInterlockState *const st) {
    st->phase             = TENS_PHASE_IDLE;
    st->locked_amp_ma     = 0.0f;
    st->net_charge_uc     = 0.0f;
    st->refractory_rem_ms = 0U;
    st->blanking_rem_ms   = 0U;
    st->fault_latched     = false;
}

/**
 * @brief Executes 1 ms (1 kHz) step of the charge-balanced biphasic TENS state machine.
 * @param st            Pointer to persistent TENS interlock state.
 * @param peak_pressure Peak tactile normal pressure across fingertips (0..100).
 * @param max_slip      Maximum incipient slip score across digits (>= 0.0f).
 * @param enable        Master enable flag (false forces immediate safe abort).
 * @return              Signed DAC current command (mA) and sEMG blanking flag.
 */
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
        /* If aborted mid-anodic phase while disabled (not faulted), still complete cathodic balance */
        if (!st->fault_latched && (st->phase == TENS_PHASE_ANODIC || st->phase == TENS_PHASE_INTERPHASE)) {
            st->phase = TENS_PHASE_CATHODIC;
        } else {
            st->phase         = TENS_PHASE_IDLE;
            st->locked_amp_ma = 0.0f;
            out.dac_current_ma = 0.0f;
            out.fault_latched  = st->fault_latched;
            return out;
        }
    }

    /* 3. Non-Blocking Biphasic State Machine (1 ms per state) */
    switch (st->phase) {
        case TENS_PHASE_IDLE: {
            if (peak_pressure >= TENS_CONTACT_THRESH) {
                /* Map pressure [8..60] -> amplitude [1.5..15.0 mA] */
                float norm_p = (peak_pressure - TENS_CONTACT_THRESH) /
                               (TENS_PRESSURE_FULL_SCALE - TENS_CONTACT_THRESH);
                norm_p = tens_clamp_f32(norm_p, 0.0f, 1.0f);
                st->locked_amp_ma = tens_clamp_f32(1.5f + (norm_p * 13.5f), 0.0f, TENS_MAX_CURRENT_MA);

                /* Map slip score [0..2.0] -> pulse frequency [5..50 Hz] */
                float norm_s = tens_clamp_f32(max_slip * 0.5f, 0.0f, 1.0f);
                float freq_hz = TENS_MIN_FREQ_HZ + (norm_s * (TENS_MAX_FREQ_HZ - TENS_MIN_FREQ_HZ));
                uint16_t period_ms = (uint16_t)(1000.0f / freq_hz);
                /* Subtract 3 ms active biphasic duration (min refractory = 17 ms at 50 Hz) */
                st->refractory_rem_ms = (period_ms > 3U) ? (uint16_t)(period_ms - 3U) : 17U;

                /* Deliver Anodic Phase (+I for 1 ms) */
                out.dac_current_ma  = st->locked_amp_ma;
                st->net_charge_uc  += out.dac_current_ma * 1.0f; /* 1 mA * 1 ms = 1 uC */
                st->blanking_rem_ms = TENS_BLANKING_HOLD_MS;
                st->phase           = TENS_PHASE_INTERPHASE;
            }
            break;
        }

        case TENS_PHASE_INTERPHASE: {
            /* 1 ms zero-current gap between anodic and cathodic phases */
            out.dac_current_ma  = 0.0f;
            st->blanking_rem_ms = TENS_BLANKING_HOLD_MS;
            st->phase           = TENS_PHASE_CATHODIC;
            break;
        }

        case TENS_PHASE_CATHODIC: {
            /* Exact symmetric negative pulse (-I for 1 ms) -> Restores net_charge_uc to 0.0f */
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
    TensStimOutput p1 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true); /* Anodic (+8.25 mA) */
    TensStimOutput p2 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true); /* Interphase (0.0 mA) */
    TensStimOutput p3 = fluxmesh_tens_step(&tens, 34.0f, 0.0f, true); /* Cathodic (-8.25 mA) */
    assert(p1.dac_current_ma > 8.0f && p1.dac_current_ma <= 15.0f);
    assert(p2.dac_current_ma == 0.0f);
    assert(tens_abs_f32(p1.dac_current_ma + p3.dac_current_ma) < 1e-6f);
    assert(tens_abs_f32(tens.net_charge_uc) < 1e-6f);
    assert(p3.emg_blanking_active);
    printf("[PASS] Test 2: Biphasic pulse (+%.2f / 0 / %.2f mA) -> Net DC Charge: %.6f uC\n",
           p1.dac_current_ma, p3.dac_current_ma, tens.net_charge_uc);

    /* [TEST 3] Hard Amplitude Clamp (15.0 mA) & Slip Frequency Modulation (50 Hz -> 20 ms period) */
    fluxmesh_tens_init(&tens);
    TensStimOutput hi = fluxmesh_tens_step(&tens, 500.0f, 5.0f, true);
    assert(hi.dac_current_ma == TENS_MAX_CURRENT_MA);
    assert(tens.refractory_rem_ms == 17U); /* 3 ms active + 17 ms refractory = 20 ms (50 Hz) */
    printf("[PASS] Test 3: Over-pressure clamped to %.1f mA & High-slip modulated to 50 Hz (20 ms)\n",
           hi.dac_current_ma);

    /* [TEST 4] Net DC Charge Drift Fuse & NaN Fault Lockout */
    fluxmesh_tens_init(&tens);
    tens.net_charge_uc = 2.5f; /* Simulate hardware fault exceeding 2.0 uC DC imbalance */
    TensStimOutput f1 = fluxmesh_tens_step(&tens, 30.0f, 0.0f, true);
    assert(f1.fault_latched && f1.dac_current_ma == 0.0f);

    fluxmesh_tens_init(&tens);
    TensStimOutput f2 = fluxmesh_tens_step(&tens, 0.0f / 0.0f, 0.0f, true);
    assert(f2.fault_latched && f2.dac_current_ma == 0.0f);
    printf("[PASS] Test 4: DC Charge Drift Fuse (>2.0 uC) & NaN fault latched permanent 0.00 mA E-Stop\n");

    return 0;
}
#endif /* SENSORY_FEEDBACK_NO_MAIN */


/* !gcc -O3 -std=c11 -Wall -Wextra sensory_feedback_port.c -lm -o tens_sil && ./tens_sil */
