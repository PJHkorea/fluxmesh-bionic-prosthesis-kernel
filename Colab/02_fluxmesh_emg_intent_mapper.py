%%writefile fluxmesh_emg_intent_mapper.h
/**
 * @file fluxmesh_emg_intent_mapper.h
 * @brief Bare-metal, lock-free, branchless sEMG calibration and muscle-synergy intent mapper.
 * @details Connects Layer-1 32-Ch FluxMesh sEMG grid outputs to Physical AI slip-torque controllers.
 *          Features pure-C L1 synergy normalization, division-free runtime execution, deadzone
 *          threshold gating, and isolated channel (-99.0f / NaN) branchless masking.
 * @warning Compile with -O2 or -O3. Never use -ffast-math or -Ofast (preserves NaN guards).
 * @license GNU GPLv3
 */

#ifndef FLUXMESH_EMG_INTENT_MAPPER_H
#define FLUXMESH_EMG_INTENT_MAPPER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define EMG_MAPPER_NUM_CHANNELS   32U
#define EMG_MAPPER_NUM_MODES      4U     /* 0: Rest/Open, 1: Power Grasp, 2: Precision Pinch, 3: Tripod */
#define EMG_MIN_ALIVE_CHANNELS    8U     /* Fail-safe cutoff if < 25% electrodes survive */
#define EMG_ISOLATED_SENTINEL    (-99.0f)
#define EMG_ISOLATED_THRESHOLD   (-90.0f)

/**
 * @struct EmgCalibrationROM
 * @brief Precomputed per-channel normalization constants & L1-normalized synergy weights.
 *        Designed for 1-clock pointer swapping inside TRAT 3-chassis rolling banks.
 */
typedef struct {
    float baseline[EMG_MAPPER_NUM_CHANNELS];   /**< Resting noise floor per electrode */
    float inv_span[EMG_MAPPER_NUM_CHANNELS];   /**< Precomputed 1.0f / (MVC - baseline) */
    float synergy_w[EMG_MAPPER_NUM_MODES][EMG_MAPPER_NUM_CHANNELS]; /**< L1-normalized weights (sum == 1.0f) */
    float max_torque_nm;                       /**< Hardware actuator safety torque ceiling (e.g., 4.50f) */
    float deadzone;                            /**< Activation noise gate threshold [0.0f, 0.5f] */
} EmgCalibrationROM;

/**
 * @struct EmgCalibAccumulator
 * @brief Zero-allocation runtime calibration state for startup or TRAT Cold->Next pre-heat.
 */
typedef struct {
    float rest_acc[EMG_MAPPER_NUM_CHANNELS];
    float mvc_peak[EMG_MAPPER_NUM_CHANNELS];
    uint32_t rest_samples;
} EmgCalibAccumulator;

/**
 * @struct EmgIntentOutput
 * @brief Deterministic intent packet fed directly into fluxmesh_slip_torque_step().
 */
typedef struct {
    uint8_t active_mode;          /**< Selected grasp synergy index (0..EMG_MAPPER_NUM_MODES-1) */
    uint8_t alive_channels;       /**< Number of non-isolated electrodes contributing to intent */
    float target_base_torque_nm;  /**< Clamped base torque command (Nm) */
    float confidence;             /**< Normalized synergy activation [0.0f, 1.0f] */
} EmgIntentOutput;

/**
 * @brief Branchless FP32 clamp helper.
 */
static inline float emg_clamp_f32(float x, float lo, float hi) {
    x = (x < lo) ? lo : x;
    return (x > hi) ? hi : x;
}

/**
 * @brief Initializes calibration accumulator before startup or TRAT Cold->Next pre-warm.
 */
static inline void fluxmesh_emg_calib_reset(EmgCalibAccumulator* const acc) {
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        acc->rest_acc[i] = 0.0f;
        acc->mvc_peak[i] = 1e-4f;
    }
    acc->rest_samples = 0U;
}

/**
 * @brief Feeds 1 tick of resting sEMG vector (skips isolated/NaN channels without branching).
 */
static inline void fluxmesh_emg_calib_feed_rest(
    EmgCalibAccumulator* const acc,
    const float* const emg_grid_out
) {
    bool any_valid = false;
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        float v = emg_grid_out[i];
        bool ok = (v == v) && (v > EMG_ISOLATED_THRESHOLD);
        float abs_v = (v < 0.0f) ? -v : v;
        acc->rest_acc[i] += ok ? abs_v : 0.0f;
        any_valid |= ok;
    }
    acc->rest_samples += any_valid ? 1U : 0U;
}

/**
 * @brief Feeds 1 tick of Maximum Voluntary Contraction (MVC) vector across all grasp postures.
 */
static inline void fluxmesh_emg_calib_feed_mvc(
    EmgCalibAccumulator* const acc,
    const float* const emg_grid_out
) {
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        float v = emg_grid_out[i];
        bool ok = (v == v) && (v > EMG_ISOLATED_THRESHOLD);
        float abs_v = (v < 0.0f) ? -v : v;
        float cand = ok ? abs_v : 0.0f;
        acc->mvc_peak[i] = (cand > acc->mvc_peak[i]) ? cand : acc->mvc_peak[i];
    }
}

/**
 * @brief Commits baseline/inv_span constants and zero-initializes synergy weights safely.
 */
static inline void fluxmesh_emg_calib_commit(
    const EmgCalibAccumulator* const acc,
    EmgCalibrationROM* const rom,
    float max_torque_nm,
    float deadzone
) {
    float inv_n = (acc->rest_samples > 0U) ? (1.0f / (float)acc->rest_samples) : 0.0f;
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        float base = acc->rest_acc[i] * inv_n;
        float span = acc->mvc_peak[i] - base;
        span = (span < 1e-3f) ? 1e-3f : span; /* Prevent division by zero */
        rom->baseline[i] = base;
        rom->inv_span[i] = 1.0f / span;
    }

    for (size_t m = 0; m < EMG_MAPPER_NUM_MODES; ++m) {
        for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
            rom->synergy_w[m][i] = 0.0f;
        }
    }

    rom->max_torque_nm = (max_torque_nm > 0.0f) ? max_torque_nm : 4.50f;
    rom->deadzone = emg_clamp_f32(deadzone, 0.0f, 0.5f);
}

/**
 * @brief Computes L1-normalized synergy weights (sum == 1.0f) for an active grasp mode (1..3)
 *        directly in pure C without external NMF/ML dependencies.
 */
static inline void fluxmesh_emg_calib_set_mode_synergy(
    EmgCalibrationROM* const rom,
    uint8_t mode_idx,
    const float* const mode_mvc_profile
) {
    if (mode_idx == 0U || mode_idx >= EMG_MAPPER_NUM_MODES) {
        return;
    }

    float sum = 0.0f;
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        float v = mode_mvc_profile[i];
        bool ok = (v == v) && (v > EMG_ISOLATED_THRESHOLD);
        float abs_v = (v < 0.0f) ? -v : v;
        float norm_v = ok ? ((abs_v - rom->baseline[i]) * rom->inv_span[i]) : 0.0f;
        norm_v = emg_clamp_f32(norm_v, 0.0f, 1.0f);
        rom->synergy_w[mode_idx][i] = norm_v;
        sum += norm_v;
    }

    float inv_sum = (sum > 1e-5f) ? (1.0f / sum) : 0.0f;
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        rom->synergy_w[mode_idx][i] *= inv_sum;
    }
}

/**
 * @brief Executes O(1) branchless muscle-synergy projection from 32-Ch FluxMesh output.
 * @param rom Pointer to active calibration & synergy ROM profile.
 * @param emg_grid_out 32-Ch filtered/rerouted sEMG array from Layer-1 FluxMesh.
 * @return EmgIntentOutput containing grasp mode and clamped base torque (Nm).
 */
static inline EmgIntentOutput fluxmesh_emg_map_intent(
    const EmgCalibrationROM* const rom,
    const float* const emg_grid_out
) {
    float norm_emg[EMG_MAPPER_NUM_CHANNELS];
    uint8_t alive = 0U;

    /* 1. Branchless normalization & apoptosis (-99.0f / NaN) masking */
    for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
        float raw = emg_grid_out[i];
        bool is_valid = (raw == raw) && (raw > EMG_ISOLATED_THRESHOLD);
        alive += is_valid ? 1U : 0U;

        float abs_raw = (raw < 0.0f) ? -raw : raw;
        float act = (abs_raw - rom->baseline[i]) * rom->inv_span[i];
        act = emg_clamp_f32(act, 0.0f, 1.5f); /* Allow mild overshoot up to 150% MVC */
        norm_emg[i] = is_valid ? act : 0.0f;
    }

    /* Compensate amplitude loss proportionally when electrodes are isolated (capped at 2.0x) */
    float alive_comp = (alive > 0U)
        ? ((float)EMG_MAPPER_NUM_CHANNELS / (float)alive)
        : 0.0f;
    alive_comp = emg_clamp_f32(alive_comp, 0.0f, 2.0f);

    /* 2. Deadzone-gated synergy dot product (Mode 0 acts as implicit noise floor gate) */
    float best_score = rom->deadzone;
    uint8_t best_mode = 0U;

    for (size_t m = 1U; m < EMG_MAPPER_NUM_MODES; ++m) {
        float dot = 0.0f;
        for (size_t i = 0; i < EMG_MAPPER_NUM_CHANNELS; ++i) {
            dot += rom->synergy_w[m][i] * norm_emg[i];
        }
        dot *= alive_comp;
        bool is_better = (dot > best_score);
        best_score = is_better ? dot : best_score;
        best_mode = is_better ? (uint8_t)m : best_mode;
    }

    /* 3. Scale post-deadzone activation into clamped actuator base torque */
    float net_act = (best_score - rom->deadzone) / (1.0f - rom->deadzone + 1e-6f);
    net_act = emg_clamp_f32(net_act, 0.0f, 1.0f);

    bool safe_enable = (best_mode > 0U) && (alive >= EMG_MIN_ALIVE_CHANNELS);

    EmgIntentOutput out;
    out.active_mode = safe_enable ? best_mode : 0U;
    out.alive_channels = alive;
    out.confidence = safe_enable ? net_act : 0.0f;
    out.target_base_torque_nm = safe_enable ? (net_act * rom->max_torque_nm) : 0.0f;
    return out;
}

#endif /* FLUXMESH_EMG_INTENT_MAPPER_H */
