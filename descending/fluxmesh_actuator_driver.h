/* %%writefile fluxmesh_actuator_driver.h */

/**
 * @file fluxmesh_actuator_driver.h
 * @brief Bare-metal, division-free actuator torque-to-current/PWM mapper with I2t thermal protection.
 * @details Converts clamped joint torque commands (Nm) from fluxmesh_slip_torque_step() into
 *          safe motor phase current targets (A) and hardware timer PWM duty ticks.
 *          Features precomputed inverse drivetrain constants, slew-rate limiting, NaN guards,
 *          and a 1st-order RC thermal I2t coil burnout protector.
 * @warning Compile with -O2 or -O3. Never use -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#ifndef FLUXMESH_ACTUATOR_DRIVER_H
#define FLUXMESH_ACTUATOR_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @struct ActuatorDrivetrainROM
 * @brief Immutable hardware drivetrain & electrical parameters (precomputed reciprocals).
 */
typedef struct {
    float inv_kt_gear;       /**< Precomputed 1.0f / (Kt_nm_per_a * gear_ratio * efficiency) */
    float winding_ohm;       /**< Motor phase-to-phase terminal resistance R (Ohms) */
    float ke_v_per_rad_s;    /**< Back-EMF constant Ke (V / (rad/s)) */
    float inv_v_bus;         /**< Precomputed 1.0f / supply_bus_voltage (1/V) */
    float peak_current_a;    /**< Short-term hardware driver peak current limit (A) */
    float cont_current_a;    /**< Continuous thermal safe current rating (A) */
    float max_di_per_tick;   /**< Slew-rate limit: max current step per 1 kHz tick (A/ms) */
    float dt_sec;            /**< Control loop period in seconds (e.g., 0.001f for 1 kHz) */
    float thermal_cool_rate; /**< Passive heat dissipation factor per tick (e.g., 0.0005f) */
    float thermal_warn_j;    /**< Thermal derating start threshold (Joules) */
    float thermal_trip_j;    /**< Thermal hard-clamp trip threshold (Joules) */
    uint16_t pwm_max_ticks;  /**< Hardware timer ARR period (e.g., 4095 for 12-bit PWM) */
} ActuatorDrivetrainROM;

/**
 * @struct ActuatorDriverState
 * @brief Zero-allocation runtime state for thermal accumulator and current slew limiter.
 */
typedef struct {
    float prev_current_a;    /**< Previous tick commanded motor current (A) */
    float thermal_energy_j;  /**< Accumulated coil I2t thermal energy proxy (Joules) */
    bool  thermal_derating;  /**< True when coil heat exceeds thermal_warn_j */
    bool  fault_latched;     /**< True if invalid drivetrain config or NaN fault occurred */
} ActuatorDriverState;

/**
 * @struct ActuatorCommandOutput
 * @brief Deterministic output fed directly to FOC current loop or H-Bridge PWM CCR register.
 */
typedef struct {
    float    target_current_a; /**< Safe, thermally derated motor current target (A) */
    float    target_voltage_v; /**< Feed-forward terminal voltage command (V) */
    uint16_t pwm_duty_ticks;   /**< Clamped hardware timer compare value [0..pwm_max_ticks] */
    bool     is_derated;       /**< Telemetry flag indicating active I2t thermal protection */
} ActuatorCommandOutput;

static inline float act_clamp_f32(float x, float lo, float hi) {
    x = (x < lo) ? lo : x;
    return (x > hi) ? hi : x;
}

/**
 * @brief Populates ActuatorDrivetrainROM safely with precomputed reciprocals (no runtime division).
 * @return true if parameters are physically valid; false otherwise.
 */
static inline bool fluxmesh_actuator_rom_init(
    ActuatorDrivetrainROM* const rom,
    float kt_nm_per_a,
    float gear_ratio,
    float efficiency,
    float winding_ohm,
    float ke_v_per_rad_s,
    float v_bus,
    float peak_current_a,
    float cont_current_a,
    float max_di_per_tick,
    float dt_sec,
    float thermal_cap_j,
    uint16_t pwm_max_ticks
) {
    float denom = kt_nm_per_a * gear_ratio * efficiency;
    if ((denom <= 1e-6f) || (v_bus <= 1.0f) || (peak_current_a <= 0.0f) ||
        (cont_current_a <= 0.0f) || (cont_current_a > peak_current_a) ||
        (thermal_cap_j <= 1e-3f) || (dt_sec <= 0.0f) || (pwm_max_ticks == 0U)) {
        return false;
    }

    rom->inv_kt_gear       = 1.0f / denom;
    rom->winding_ohm       = (winding_ohm > 0.0f) ? winding_ohm : 0.0f;
    rom->ke_v_per_rad_s    = (ke_v_per_rad_s > 0.0f) ? ke_v_per_rad_s : 0.0f;
    rom->inv_v_bus         = 1.0f / v_bus;
    rom->peak_current_a    = peak_current_a;
    rom->cont_current_a    = cont_current_a;
    rom->max_di_per_tick   = (max_di_per_tick > 0.0f) ? max_di_per_tick : peak_current_a;
    rom->dt_sec            = dt_sec;
    rom->thermal_cool_rate = 0.0005f; /* ~2.0 s thermal time constant at 1 kHz */
    rom->thermal_warn_j    = 0.70f * thermal_cap_j;
    rom->thermal_trip_j    = thermal_cap_j;
    rom->pwm_max_ticks     = pwm_max_ticks;
    return true;
}

/**
 * @brief Initializes runtime actuator state cleanly.
 */
static inline void fluxmesh_actuator_state_init(ActuatorDriverState* const st) {
    st->prev_current_a   = 0.0f;
    st->thermal_energy_j = 0.0f;
    st->thermal_derating = false;
    st->fault_latched    = false;
}

/**
 * @brief Executes 1 kHz branchless torque-to-current/PWM mapping with I2t thermal protection.
 * @param st             Pointer to persistent actuator driver state.
 * @param rom            Pointer to precomputed drivetrain ROM parameters.
 * @param cmd_torque_nm  Desired joint torque from fluxmesh_slip_torque_step() (Nm).
 * @param motor_vel_rads Measured motor shaft angular velocity (rad/s) for Back-EMF compensation (0 if stall).
 * @return               Clamped current, feed-forward voltage, and PWM duty ticks.
 */
static inline ActuatorCommandOutput fluxmesh_actuator_step(
    ActuatorDriverState* const st,
    const ActuatorDrivetrainROM* const rom,
    float cmd_torque_nm,
    float motor_vel_rads
) {
    ActuatorCommandOutput out = { 0.0f, 0.0f, 0U, false };

    /* [GUARD 1] Immediate emergency zero-cutoff on IEEE-754 NaN or latched fault (bypasses slew limiter) */
    if ((cmd_torque_nm != cmd_torque_nm) || (motor_vel_rads != motor_vel_rads) || st->fault_latched) {
        st->prev_current_a = 0.0f;
        return out; /* Zero current, zero voltage, 0 PWM ticks */
    }

    float safe_torque = (cmd_torque_nm > 0.0f) ? cmd_torque_nm : 0.0f;


    /* 1. Division-free Joint Torque -> Motor Phase Current conversion */
    float req_current = safe_torque * rom->inv_kt_gear;
    req_current = act_clamp_f32(req_current, 0.0f, rom->peak_current_a);

    /* 2. Branchless Slew-Rate Limiter (protects gearbox teeth & prevents battery brown-out) */
    float di = req_current - st->prev_current_a;
    di = act_clamp_f32(di, -rom->max_di_per_tick, rom->max_di_per_tick);
    float slewed_current = st->prev_current_a + di;

    /* 3. I2t Winding Thermal Energy Update: dE = (I^2 * R * dt) - cooling */
    float joule_heat = (slewed_current * slewed_current) * rom->winding_ohm * rom->dt_sec;
    float cooling    = st->thermal_energy_j * rom->thermal_cool_rate;
    st->thermal_energy_j = act_clamp_f32(st->thermal_energy_j + joule_heat - cooling, 0.0f, rom->thermal_trip_j * 1.2f);

    /* 4. Branchless Thermal Derating Curve (linearly throttles peak -> continuous rating above 70% heat) */
    float heat_excess = st->thermal_energy_j - rom->thermal_warn_j;
    float warn_span   = (rom->thermal_trip_j - rom->thermal_warn_j) + 1e-6f;
    float derate_ratio = act_clamp_f32(heat_excess / warn_span, 0.0f, 1.0f);

    float allowed_max_i = rom->peak_current_a - derate_ratio * (rom->peak_current_a - rom->cont_current_a);
    float final_current = act_clamp_f32(slewed_current, 0.0f, allowed_max_i);

    st->prev_current_a   = final_current;
    st->thermal_derating = (derate_ratio > 0.0f);

    /* 5. Feed-forward Terminal Voltage (V = I*R + Ke*w) -> Hardware PWM Duty Ticks */
    float back_emf_v = (motor_vel_rads > 0.0f) ? (rom->ke_v_per_rad_s * motor_vel_rads) : 0.0f;
    float target_v   = (final_current * rom->winding_ohm) + back_emf_v;
    float duty_norm  = act_clamp_f32(target_v * rom->inv_v_bus, 0.0f, 1.0f);

    out.target_current_a = final_current;
    out.target_voltage_v = target_v;
    out.pwm_duty_ticks   = (uint16_t)((duty_norm * (float)rom->pwm_max_ticks) + 0.5f);
    out.is_derated       = st->thermal_derating;
    return out;
}

#endif /* FLUXMESH_ACTUATOR_DRIVER_H */
