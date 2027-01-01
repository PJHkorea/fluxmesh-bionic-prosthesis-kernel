%%writefile test_tens_blanking_loop.c
/**
 * @file test_tens_blanking_loop.c
 * @brief Closed-loop 50 Hz TENS stimulation artifact leakage & sEMG blanking window verification.
 *        Directly exercises fluxmesh_emg_dsp_step_gated() against capacitive discharge tails.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include "fluxmesh_emg_dsp_frontend.h"
#include "fluxmesh_emg_intent_mapper.h"

/* Simulate tissue-electrode RC capacitive tail leakage from a 15 mA biphasic TENS pulse */
static float simulate_tens_artifact_uv(int ticks_since_pulse_start, float tissue_coupling_uv) {
    if (ticks_since_pulse_start < 0) return 0.0f;

    /* Tick 0: Active biphasic pulse spike (clipped below 5000 uV rail after AFE protection diodes) */
    if (ticks_since_pulse_start == 0) {
        return tissue_coupling_uv; /* 4200 uV (just under 5000 uV ADC rail guard) */
    }

    /* Tick >= 1: Capacitive double-layer exponential discharge tail (tau = 2.5 ms) */
    float decay = expf(-(float)ticks_since_pulse_start / 2.5f);
    float polarity = (ticks_since_pulse_start % 2 == 0) ? 1.0f : -0.65f;
    return tissue_coupling_uv * 0.75f * decay * polarity;
}

static void run_blanking_sweep(int blanking_holdoff_ms) {
    EmgChannelDspState dsp[EMG_DSP_NUM_CHANNELS];
    EmgCalibAccumulator acc;
    EmgCalibrationROM rom;

    for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
        fluxmesh_emg_dsp_init(&dsp[i]);
    }
    fluxmesh_emg_calib_reset(&acc);

    /* 1. Calibrate resting noise floor (15 uV) and realistic amputee MVC (~400 uV -> 8.0f scaled) */
    float rest_vec[EMG_DSP_NUM_CHANNELS];
    float mvc_vec[EMG_DSP_NUM_CHANNELS];

    for (int t = 0; t < 200; t++) {
        for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
            float noise = 15.0f * sinf(0.3f * t + (float)i);
            rest_vec[i] = fluxmesh_emg_dsp_step(&dsp[i], noise);
        }
        if (t > 50) fluxmesh_emg_calib_feed_rest(&acc, rest_vec);
    }

    for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
        mvc_vec[i] = 8.0f; /* Realistic ~400 uV amputee MVC envelope */
    }
    fluxmesh_emg_calib_feed_mvc(&acc, mvc_vec);
    fluxmesh_emg_calib_commit(&acc, &rom, 4.50f, 0.20f);      /* Deadzone = 0.20 */
    fluxmesh_emg_calib_set_mode_synergy(&rom, 1U, mvc_vec); /* Mode 1: Power Grasp */

    /* Reset DSP before closed-loop resting test */
    for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
        fluxmesh_emg_dsp_init(&dsp[i]);
    }

    /* 2. Run 500 ms resting state under continuous 50 Hz (every 20 ms) TENS feedback pulses */
    int false_trigger_ticks = 0;
    float peak_spurious_torque = 0.0f;
    int last_tens_tick = -100;

    for (int tick = 0; tick < 500; tick++) {
        /* Continuous 50 Hz TENS stimulation train starting at tick 50 */
        if (tick >= 50 && ((tick - 50) % 20 == 0)) {
            last_tens_tick = tick;
        }

        int dt_tens = tick - last_tens_tick;
        bool blanking_active = (dt_tens >= 0 && dt_tens <= blanking_holdoff_ms);

        float artifact_uv = simulate_tens_artifact_uv(dt_tens, 4200.0f);

        float emg_out[EMG_DSP_NUM_CHANNELS];
        for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
            float resting_emg_uv = 15.0f * sinf(0.3f * tick + (float)i);
            float raw_adc_uv = resting_emg_uv + artifact_uv;

            /* Directly invoke production gated DSP function */
            emg_out[i] = fluxmesh_emg_dsp_step_gated(&dsp[i], raw_adc_uv, blanking_active);
        }

        EmgIntentOutput intent = fluxmesh_emg_map_intent(&rom, emg_out);
        if (intent.active_mode != 0U) {
            false_trigger_ticks++;
            if (intent.target_base_torque_nm > peak_spurious_torque) {
                peak_spurious_torque = intent.target_base_torque_nm;
            }
        }
    }

    const char *verdict = (false_trigger_ticks == 0) ? "PASS (IMMUNE)" : "FAIL (SELF-OSCILLATION)";
    printf("Blanking Hold-Off = %2d ms | False Grasp Ticks = %3d/500 | Peak Spurious Torque = %.2f Nm -> [%s]\n",
           blanking_holdoff_ms, false_trigger_ticks, peak_spurious_torque, verdict);
}

int main(void) {
    printf("=== Closed-Loop 50 Hz TENS Artifact -> Production Gated DSP Sweep ===\n");
    int holdoff_windows[] = { 0, 2, 4, EMG_DSP_TENS_BLANKING_MS, 6, 8 };
    for (int i = 0; i < 6; i++) {
        run_blanking_sweep(holdoff_windows[i]);
    }
    return 0;
}


/* !gcc -O3 -std=c11 -Wall -Wextra -Iascending test_tens_blanking_loop.c -lm -o test_tens_loop && ./test_tens_loop */
