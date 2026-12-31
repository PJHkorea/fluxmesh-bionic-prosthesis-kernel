/* %%writefile test_actuator_driver.c */

/**
 * @file test_actuator_driver.c
 * @brief Unit verification for descending/fluxmesh_actuator_driver.h.
 * @note Compile: gcc -O3 -std=c11 -Wall -Wextra -Idescending test_actuator_driver.c -lm -o test_act && ./test_act
 */

#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "fluxmesh_actuator_driver.h"

int main(void) {
    ActuatorDrivetrainROM rom;
    ActuatorDriverState st;

    /* Maxon-class small BLDC + 100:1 planetary gearbox (1 Nm -> 0.8333 A) */
    bool ok = fluxmesh_actuator_rom_init(
        &rom,
        0.015f,   /* Kt = 15 mNm/A */
        100.0f,   /* Gear ratio = 100:1 */
        0.80f,    /* Efficiency = 80% */
        1.80f,    /* Winding resistance R = 1.8 Ohm */
        0.015f,   /* Ke = 0.015 V/(rad/s) */
        12.0f,    /* V_bus = 12.0 V */
        4.0f,     /* Peak current = 4.0 A */
        1.5f,     /* Continuous thermal current = 1.5 A */
        0.5f,     /* Max slew rate = 0.5 A / tick */
        0.001f,   /* 1 kHz (1 ms) */
        15.0f,    /* Thermal capacity = 15.0 J */
        4095U     /* 12-bit PWM ARR */
    );
    assert(ok);
    fluxmesh_actuator_state_init(&st);

    printf("=== FluxMesh Actuator Driver & I2t Thermal Protection Verification ===\n\n");

    /* [TEST 1] Slew-Rate Limiter on Sudden Full-Torque Step (4.50 Nm -> 3.75 A requested) */
    ActuatorCommandOutput out1 = fluxmesh_actuator_step(&st, &rom, 4.50f, 0.0f);
    assert(fabsf(out1.target_current_a - 0.50f) < 1e-5f);
    printf("[PASS] Test 1: Slew-rate limiter clamped step jump -> Tick 1 Current: %.2f A (Req: 3.75 A)\n",
           out1.target_current_a);

    /* [TEST 2] I2t Coil Burnout Protection under Prolonged Stall (1,500 ms at 4.50 Nm) */
    ActuatorCommandOutput out_stall = out1;
    for (int tick = 1; tick < 1500; ++tick) {
        out_stall = fluxmesh_actuator_step(&st, &rom, 4.50f, 0.0f);
    }
    assert(out_stall.is_derated && out_stall.target_current_a <= 1.65f && out_stall.target_current_a >= 1.49f);
    printf("[PASS] Test 2: I2t Thermal Derating active at 1.5s stall -> Throttled Current: %.2f A (Energy: %.2f J)\n",
           out_stall.target_current_a, st.thermal_energy_j);

    /* [TEST 3] Back-EMF Voltage Feed-Forward & PWM Duty Clamping at High Speed (400 rad/s) */
    fluxmesh_actuator_state_init(&st);
    for (int tick = 0; tick < 10; ++tick) {
        /* 2.40 Nm -> 2.00 A; V = 2.0A*1.8Ohm + 0.015*400rad/s = 3.6V + 6.0V = 9.6V (80% of 12V -> ~3276 ticks) */
        out1 = fluxmesh_actuator_step(&st, &rom, 2.40f, 400.0f);
    }
    assert(fabsf(out1.target_voltage_v - 9.60f) < 1e-3f && out1.pwm_duty_ticks == 3276U);

    /* Saturate Back-EMF beyond V_bus (1000 rad/s -> >12V) -> PWM must clamp at 4095 */
    ActuatorCommandOutput out_sat = fluxmesh_actuator_step(&st, &rom, 2.40f, 1000.0f);
    assert(out_sat.pwm_duty_ticks == 4095U);
    printf("[PASS] Test 3: Back-EMF Feed-Forward (%.2f V -> %u/4095 PWM) & Upper Saturation Clamped (%u)\n",
           out1.target_voltage_v, out1.pwm_duty_ticks, out_sat.pwm_duty_ticks);

    /* [TEST 4] Immediate Emergency Cutoff on NaN & Slew-Controlled Ramp-Down on Negative Torque */
    ActuatorCommandOutput out_nan = fluxmesh_actuator_step(&st, &rom, NAN, 0.0f);
    assert(out_nan.target_current_a == 0.0f && out_nan.pwm_duty_ticks == 0U);

    /* Restore 2.0 A, then command negative torque (-3.0 Nm) -> must safely slew down to 0.00 A in 4 ticks */
    for (int t = 0; t < 4; ++t) fluxmesh_actuator_step(&st, &rom, 2.40f, 0.0f);
    ActuatorCommandOutput out_neg = out_nan;
    for (int t = 0; t < 4; ++t) out_neg = fluxmesh_actuator_step(&st, &rom, -3.0f, 0.0f);
    assert(out_neg.target_current_a == 0.0f && out_neg.pwm_duty_ticks == 0U);
    printf("[PASS] Test 4: NaN immediate E-Stop (0.00 A) & Negative torque ramp-down verified\n");


    return 0;
}

/* !gcc -O3 -std=c11 -Wall -Wextra -Idescending test_actuator_driver.c -lm -o test_act && ./test_act */
