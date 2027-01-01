/* %%writefile test_emg_dsp.c */

/**
 * @file test_emg_dsp.c
 * @brief Unit and closed-loop verification for fluxmesh_emg_dsp_frontend.h
 *        (Notch, Bandpass, MAV, NaN/Rail Fault Guard, and 50 Hz TENS Blanking Interlock).
 * @note Compile: gcc -O3 -std=c11 -Wall -Wextra -Iascending examples/test_emg_dsp.c -lm -o test_emg_dsp && ./test_emg_dsp
 */

#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <stdbool.h>
#include "fluxmesh_emg_dsp_frontend.h"
#include "fluxmesh_emg_intent_mapper.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Helper: Simulates tissue-electrode RC capacitive tail leakage from a 15 mA biphasic TENS pulse */
static float simulate_tens_artifact_uv(int ticks_since_pulse_start, float tissue_coupling_uv) {
    if (ticks_since_pulse_start < 0) return 0.0f;
    if (ticks_since_pulse_start == 0) {
        return tissue_coupling_uv; /* Clipped below 5000 uV ADC rail after AFE protection diodes */
    }
    float decay    = expf(-(float)ticks_since_pulse_start / 2.5f);
    float polarity = (ticks_since_pulse_start % 2 == 0) ? 1.0f : -0.65f;
    return tissue_coupling_uv * 0.75f * decay * polarity;
}

/* Helper: Runs 500 ms resting closed-loop under 50 Hz TENS stimulation with given blanking hold-off */
static int count_tens_false_triggers(int blanking_holdoff_ms, float *out_peak_torque) {
    EmgChannelDspState dsp[EMG_DSP_NUM_CHANNELS];
    EmgCalibAccumulator acc;
    EmgCalibrationROM rom;

    for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
        fluxmesh_emg_dsp_init(&dsp[i]);
    }
    fluxmesh_emg_calib_reset(&acc);

    /* Calibrate resting noise floor (15 uV) and realistic amputee MVC (~400 uV -> 8.0f scaled) */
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
        mvc_vec[i] = 8.0f;
    }
    fluxmesh_emg_calib_feed_mvc(&acc, mvc_vec);
    fluxmesh_emg_calib_commit(&acc, &rom, 4.50f, 0.20f);
    fluxmesh_emg_calib_set_mode_synergy(&rom, 1U, mvc_vec);

    for (size_t i = 0; i < EMG_DSP_NUM_CHANNELS; i++) {
        fluxmesh_emg_dsp_init(&dsp[i]);
    }

    int false_trigger_ticks = 0;
    float peak_torque = 0.0f;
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
            emg_out[i] = fluxmesh_emg_dsp_step_gated(&dsp[i], resting_emg_uv + artifact_uv, blanking_active);
        }

        EmgIntentOutput intent = fluxmesh_emg_map_intent(&rom, emg_out);
        if (intent.active_mode != 0U) {
            false_trigger_ticks++;
            if (intent.target_base_torque_nm > peak_torque) {
                peak_torque = intent.target_base_torque_nm;
            }
        }
    }

    if (out_peak_torque) *out_peak_torque = peak_torque;
    return false_trigger_ticks;
}

int main(void) {
    const float fs = 1000.0f;
    EmgChannelDspState ch;
    fluxmesh_emg_dsp_init(&ch);

    printf("=== FluxMesh sEMG Analog Front-End DSP Verification ===\n\n");

    /* [TEST 1] 60 Hz Powerline Hum Rejection (500 uV sine wave for 500 ms) */
    float out_60hz = 0.0f;
    for (int n = 0; n < 500; ++n) {
        float t = (float)n / fs;
        float raw_uv = 500.0f * sinf(2.0f * (float)M_PI * 60.0f * t);
        out_60hz = fluxmesh_emg_dsp_step(&ch, raw_uv);
    }
    assert(isfinite(out_60hz) && out_60hz < 0.25f);
    printf("[PASS] Test 1: 60 Hz Powerline Hum (500 uV) suppressed -> Output: %.4f (Target < 0.25)\n", out_60hz);

    /* [TEST 2] Low-Frequency Motion Artifact (5 Hz, 600 uV) + DC Offset (800 uV) Rejection */
    fluxmesh_emg_dsp_init(&ch);
    float out_motion = 0.0f;
    for (int n = 0; n < 500; ++n) {
        float t = (float)n / fs;
        float raw_uv = 800.0f + 600.0f * sinf(2.0f * (float)M_PI * 5.0f * t);
        out_motion = fluxmesh_emg_dsp_step(&ch, raw_uv);
    }
    assert(isfinite(out_motion) && out_motion < 0.50f);
    printf("[PASS] Test 2: DC Offset + 5 Hz Motion Artifact suppressed -> Output: %.4f (Target < 0.50)\n", out_motion);

    /* [TEST 3] Valid Muscle Contraction Burst (150 Hz, 1000 uV MVC) Passband & Scaling */
    fluxmesh_emg_dsp_init(&ch);
    float out_mvc = 0.0f;
    for (int n = 0; n < 300; ++n) {
        float t = (float)n / fs;
        float emg_burst = 1000.0f * sinf(2.0f * (float)M_PI * 150.0f * t);
        float noise     = 400.0f + 300.0f * sinf(2.0f * (float)M_PI * 60.0f * t);
        out_mvc = fluxmesh_emg_dsp_step(&ch, emg_burst + noise);
    }
    assert(isfinite(out_mvc) && out_mvc > 10.0f && out_mvc < 16.0f);
    printf("[PASS] Test 3: 1000 uV MVC Burst (with 60Hz+DC noise) -> Scaled Envelope: %.2f (Optimal 10..16)\n", out_mvc);

    /* [TEST 4] NaN & ADC Rail Saturation (+/- 5000 uV) Isolation + Clean State Recovery */
    float fault_nan  = fluxmesh_emg_dsp_step(&ch, NAN);
    float fault_rail = fluxmesh_emg_dsp_step(&ch, 6500.0f);
    assert(fault_nan == EMG_DSP_FAULT_SENTINEL && fault_rail == EMG_DSP_FAULT_SENTINEL);

    float recovered = 0.0f;
    for (int n = 0; n < 20; ++n) {
        recovered = fluxmesh_emg_dsp_step(&ch, 10.0f * sinf(2.0f * (float)M_PI * 120.0f * ((float)n / fs)));
    }
    assert(isfinite(recovered) && recovered >= 0.0f && recovered < 1.0f);
    printf("[PASS] Test 4: NaN/Rail fault isolated (-99.0f) & IIR state recovered cleanly -> %.4f\n", recovered);

    /* [TEST 5] Closed-Loop 50 Hz TENS Artifact Interlock (0 ms vs EMG_DSP_TENS_BLANKING_MS) */
    float peak_unblanked = 0.0f;
    float peak_gated     = 0.0f;
    int ticks_unblanked  = count_tens_false_triggers(0, &peak_unblanked);
    int ticks_gated      = count_tens_false_triggers((int)EMG_DSP_TENS_BLANKING_MS, &peak_gated);

    assert(ticks_unblanked > 0 && ticks_gated == 0 && peak_gated == 0.0f);
    printf("[PASS] Test 5: 50 Hz TENS Artifact Blanking Interlock -> Unblanked: %d/500 (%.2f Nm) vs Gated (%u ms): %d/500 (%.2f Nm)\n",
           ticks_unblanked, peak_unblanked, EMG_DSP_TENS_BLANKING_MS, ticks_gated, peak_gated);

    return 0;
}


/* !gcc -O3 -std=c11 -Wall -Wextra -I. test_emg_dsp.c -lm -o test_emg_dsp && ./test_emg_dsp */
