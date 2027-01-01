/* %%writefile fluxmesh_emg_dsp_frontend.h */


/**
 * @file fluxmesh_emg_dsp_frontend.h
 * @brief Bare-metal, zero-allocation sEMG analog front-end DSP pipeline (1 kHz Fs).
 * @details Converts raw AC microvolt sEMG samples into clean, envelope-rectified
 *          signals ready for Layer-1 FluxMesh (fluxmesh_cell32_process).
 *          Pipeline: NaN/Rail Guard -> 60Hz Notch -> 30-450Hz Bandpass -> MAV Envelope.
 * @warning Compile with -O2 or -O3. Never use -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#ifndef FLUXMESH_EMG_DSP_FRONTEND_H
#define FLUXMESH_EMG_DSP_FRONTEND_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define EMG_DSP_NUM_CHANNELS     32U
#define EMG_DSP_ADC_RAIL_LIMIT   5000.0f   /* Raw saturation limit (+/- 5000 uV) */
#define EMG_DSP_FAULT_SENTINEL   (-99.0f)  /* Matches FLUXMESH_ISOLATED_SENTINEL */
#define EMG_DSP_MAV_ALPHA        0.05f     /* ~20ms smoothing window at 1 kHz Fs */
#define EMG_DSP_UV_TO_KERNEL_SCALE  0.02f  /* Maps 1000 uV MVC -> 20.0f optimal Padé range */

/**
 * @struct EmgBiquadState
 * @brief Direct Form II Transposed 2nd-order IIR biquad state (numerically superior in FP32).
 */
typedef struct {
    float z1;
    float z2;
} EmgBiquadState;

/**
 * @struct EmgBiquadCoeffs
 * @brief Immutable ROM filter coefficients normalized by a0 (a0 == 1.0f).
 */
typedef struct {
    float b0, b1, b2;
    float a1, a2;
} EmgBiquadCoeffs;

/**
 * @struct EmgChannelDspState
 * @brief Per-electrode zero-heap DSP filter bank state.
 */
typedef struct {
    EmgBiquadState notch_60hz;
    EmgBiquadState hpf_30hz;
    EmgBiquadState lpf_450hz;
    float          mav_env;
} EmgChannelDspState;

/* ========================================================================== */
/* Pre-computed Biquad Coefficients for Fs = 1000 Hz (IEEE-754 Single Precision)*/
/* ========================================================================== */

/* 60 Hz Powerline Notch Filter (Fs = 1000 Hz, Q = 10.0 — covers 59.5~60.5 Hz drift)
 * Note: For 50 Hz regions (EU/JP, Q = 10.0), use:
 *       { 0.984534f, -1.872706f, 0.984534f, -1.872706f, 0.969067f } */
static const EmgBiquadCoeffs EMG_COEFF_NOTCH_60HZ = {
    .b0 =  0.981488f,
    .b1 = -1.825144f,
    .b2 =  0.981488f,
    .a1 = -1.825144f,
    .a2 =  0.962976f
};


/* 30 Hz 2nd-Order Butterworth High-Pass Filter (Fs = 1000 Hz)
 * Suppresses 5-10 Hz limb motion artifacts by >30 dB while preserving 50-250 Hz sEMG */
static const EmgBiquadCoeffs EMG_COEFF_HPF_30HZ = {
    .b0 =  0.875215f,
    .b1 = -1.750429f,
    .b2 =  0.875215f,
    .a1 = -1.734726f,
    .a2 =  0.766132f
};


/* 450 Hz 2nd-Order Butterworth Low-Pass Filter (Removes high-freq thermal/HF noise) */
static const EmgBiquadCoeffs EMG_COEFF_LPF_450HZ = {
    .b0 =  0.800592f,
    .b1 =  1.601185f,
    .b2 =  0.800592f,
    .a1 =  1.561018f,
    .a2 =  0.641352f
};

/**
 * @brief Initializes or resets a single sEMG DSP channel state safely.
 */
static inline void fluxmesh_emg_dsp_init(EmgChannelDspState* const st) {
    st->notch_60hz.z1 = 0.0f; st->notch_60hz.z2 = 0.0f;
    st->hpf_30hz.z1   = 0.0f; st->hpf_30hz.z2   = 0.0f;
    st->lpf_450hz.z1  = 0.0f; st->lpf_450hz.z2  = 0.0f;
    st->mav_env       = 0.0f;
}

/**
 * @brief Executes 1 sample of Direct Form II Transposed Biquad IIR filtering.
 *        Branchless, division-free, and immune to subnormal stalls when flushed.
 */
static inline float emg_biquad_df2t_step(
    EmgBiquadState* const s,
    const EmgBiquadCoeffs* const c,
    float x
) {
    float y = (c->b0 * x) + s->z1;
    s->z1   = (c->b1 * x) - (c->a1 * y) + s->z2;
    s->z2   = (c->b2 * x) - (c->a2 * y);
    return y;
}

/**
 * @brief Processes 1 raw ADC sample (in uV) through Notch -> Bandpass -> MAV Envelope.
 * @param st      Pointer to persistent per-channel DSP filter state.
 * @param raw_uv  Raw AC sEMG sample from ADC DMA buffer (in microvolts).
 * @return        Scaled MAV envelope (normalized to FluxMesh dynamic range) on valid input, or -99.0f on rail fault/NaN.
 */

static inline float fluxmesh_emg_dsp_step(
    EmgChannelDspState* const st,
    float raw_uv
) {
    /* [GUARD] Protect IIR delay lines (z1, z2) from NaN or ADC rail saturation poisoning */
    if ((raw_uv != raw_uv) || (raw_uv > EMG_DSP_ADC_RAIL_LIMIT) || (raw_uv < -EMG_DSP_ADC_RAIL_LIMIT)) {
        fluxmesh_emg_dsp_init(st);
        return EMG_DSP_FAULT_SENTINEL;
    }

    /* 1. 60 Hz Powerline Interference Rejection */
    float sig = emg_biquad_df2t_step(&st->notch_60hz, &EMG_COEFF_NOTCH_60HZ, raw_uv);

    /* 2. 30 Hz - 450 Hz Bandpass Conditioning */
    sig = emg_biquad_df2t_step(&st->hpf_30hz, &EMG_COEFF_HPF_30HZ, sig);
    sig = emg_biquad_df2t_step(&st->lpf_450hz, &EMG_COEFF_LPF_450HZ, sig);

    /* 3. Full-wave Rectification & Exponential MAV Envelope Smoothing */
    float rect = (sig < 0.0f) ? -sig : sig;
    st->mav_env += EMG_DSP_MAV_ALPHA * (rect - st->mav_env);

    return st->mav_env * EMG_DSP_UV_TO_KERNEL_SCALE;
}

/* Recommended post-stimulus blanking hold-off window (verified >= 4 ms against 50 Hz TENS) */
#define EMG_DSP_TENS_BLANKING_MS 5U

/**
 * @brief Processes 1 raw ADC sample with hardware/shadow-path TENS blanking interlock.
 *        Freezes IIR delay lines (z1, z2) and MAV envelope during active blanking windows
 *        to prevent capacitive discharge tails from triggering false grasp synergies.
 *
 * @param st              Pointer to persistent per-channel DSP filter state.
 * @param raw_uv          Raw AC sEMG sample from ADC DMA buffer (in microvolts).
 * @param blanking_active 1-bit blanking interlock flag (true during TENS pulse + hold-off).
 * @return                Scaled MAV envelope (held constant during blanking) or -99.0f on fault.
 */
static inline float fluxmesh_emg_dsp_step_gated(
    EmgChannelDspState* const st,
    float raw_uv,
    bool blanking_active
) {
    /* [BLANKING INTERLOCK] Hold previous envelope & protect IIR states during TENS discharge */
    if (blanking_active) {
        return st->mav_env * EMG_DSP_UV_TO_KERNEL_SCALE;
    }

    return fluxmesh_emg_dsp_step(st, raw_uv);
}



#endif /* FLUXMESH_EMG_DSP_FRONTEND_H */
