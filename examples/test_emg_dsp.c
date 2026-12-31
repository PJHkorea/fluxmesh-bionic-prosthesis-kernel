/* %%writefile test_emg_dsp.c */
/**
 * @file test_emg_dsp.c
 * @brief Unit verification for fluxmesh_emg_dsp_frontend.h (Notch, Bandpass, MAV, Fault Guard).
 * @note Compile: gcc -O3 -std=c11 -Wall -Wextra -I. test_emg_dsp.c -lm -o test_emg_dsp && ./test_emg_dsp
 */

#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "fluxmesh_emg_dsp_frontend.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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
    /* Unattenuated 500 uV * (2/pi) * 0.02 scale would be ~6.36; notch must suppress < 0.25 */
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
        /* Simulated MVC contraction contaminated by 60 Hz hum & DC drift */
        float emg_burst = 1000.0f * sinf(2.0f * (float)M_PI * 150.0f * t);
        float noise     = 400.0f + 300.0f * sinf(2.0f * (float)M_PI * 60.0f * t);
        out_mvc = fluxmesh_emg_dsp_step(&ch, emg_burst + noise);
    }
    /* Expected rectified mean: 1000 * (2/pi) * 0.02 ~= 12.73 (optimal Pade range 10..16) */
    assert(isfinite(out_mvc) && out_mvc > 10.0f && out_mvc < 16.0f);
    printf("[PASS] Test 3: 1000 uV MVC Burst (with 60Hz+DC noise) -> Scaled Envelope: %.2f (Optimal 10..16)\n", out_mvc);

    /* [TEST 4] NaN & ADC Rail Saturation (+/- 5000 uV) Isolation + Clean State Recovery */
    float fault_nan  = fluxmesh_emg_dsp_step(&ch, NAN);
    float fault_rail = fluxmesh_emg_dsp_step(&ch, 6500.0f);
    assert(fault_nan == EMG_DSP_FAULT_SENTINEL && fault_rail == EMG_DSP_FAULT_SENTINEL);

    /* Feed valid zero-baseline samples after fault to ensure zero NaN poisoning in z1/z2 */
    float recovered = 0.0f;
    for (int n = 0; n < 20; ++n) {
        recovered = fluxmesh_emg_dsp_step(&ch, 10.0f * sinf(2.0f * (float)M_PI * 120.0f * ((float)n / fs)));
    }
    assert(isfinite(recovered) && recovered >= 0.0f && recovered < 1.0f);
    printf("[PASS] Test 4: NaN/Rail fault isolated (-99.0f) & IIR state recovered cleanly -> %.4f\n", recovered);

    return 0;
}

/* !gcc -O3 -std=c11 -Wall -Wextra -I. test_emg_dsp.c -lm -o test_emg_dsp && ./test_emg_dsp */
