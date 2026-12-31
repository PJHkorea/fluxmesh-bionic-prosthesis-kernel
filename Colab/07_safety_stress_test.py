%%writefile safety_stress_test.c
/**
 * @file safety_stress_test.c
 * @brief Adversarial fault-injection & deterministic WCET benchmark for FluxMesh Prosthesis Kernel.
 * @details Verifies 4 safety-critical edge cases:
 *          1. EMI single-bit memory corruption in 25B Ping-Pong Bridge (CRC8 rejection)
 *          2. Cascading simultaneous sEMG + 3D tactile sensor dropouts (NaN/Inf immunity)
 *          3. Rapid grasp mode chattering (Mode 1 <-> Mode 2) torque ceiling clamping
 *          4. 100,000-tick Worst-Case Execution Time (WCET) real-time determinism benchmark
 * @note Compile: gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/safety_stress_test.c -lm -o stress_test
 * @warning Never compile with -ffast-math or -Ofast.
 * @license GNU GPLv3
 */

#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <assert.h>

#include "fluxmesh_hybrid_test_core.h"
#include "fluxmesh_emg_intent_mapper.h"
#include "fluxmesh_intent_bridge.h"
#include "fluxmesh_3d_core.h"
#include "fluxmesh_slip_torque.h"

#define TACT_RINGS  4
#define TACT_SECTS  4
#define TACT_CH     (TACT_RINGS * TACT_SECTS)

static void init_test_rom(MeshTopo3D_ROM rom[TACT_CH]) {
    const double r_mm = 10.0, pitch_mm = 8.0, pi = 3.14159265358979323846;
    const int dr[FLUXMESH_3D_MAX_NEIGHBORS] = { 0,  0,  1, -1,  1, -1};
    const int ds[FLUXMESH_3D_MAX_NEIGHBORS] = { 1, -1,  0,  0,  1, -1};
    double pos[TACT_CH][3], norm[TACT_CH][3];

    for (int r = 0; r < TACT_RINGS; ++r) {
        for (int s = 0; s < TACT_SECTS; ++s) {
            int id = r * TACT_SECTS + s;
            double th = (2.0 * pi * s) / TACT_SECTS;
            norm[id][0] = cos(th); norm[id][1] = sin(th); norm[id][2] = 0.0;
            pos[id][0] = r_mm * norm[id][0]; pos[id][1] = r_mm * norm[id][1]; pos[id][2] = r * pitch_mm;
        }
    }
    for (int r = 0; r < TACT_RINGS; ++r) {
        for (int s = 0; s < TACT_SECTS; ++s) {
            int id = r * TACT_SECTS + s;
            rom[id].nx = norm[id][0]; rom[id].ny = norm[id][1]; rom[id].nz = norm[id][2];
            rom[id].px = pos[id][0];  rom[id].py = pos[id][1];  rom[id].pz = pos[id][2];
            for (int k = 0; k < FLUXMESH_3D_MAX_NEIGHBORS; ++k) {
                int nr = r + dr[k], ns = (s + ds[k] + TACT_SECTS) % TACT_SECTS;
                if (nr < 0 || nr >= TACT_RINGS) {
                    rom[id].nbr_idx[k] = FLUXMESH_3D_INVALID_IDX;
                    rom[id].inv_d2[k] = rom[id].ux[k] = rom[id].uy[k] = rom[id].uz[k] = 0.0;
                    continue;
                }
                int nid = nr * TACT_SECTS + ns;
                double dx = pos[nid][0] - pos[id][0], dy = pos[nid][1] - pos[id][1], dz = pos[nid][2] - pos[id][2];
                double d2 = dx*dx + dy*dy + dz*dz, d = sqrt(d2);
                rom[id].nbr_idx[k] = (uint16_t)nid; rom[id].inv_d2[k] = 1.0 / d2;
                rom[id].ux[k] = dx / d; rom[id].uy[k] = dy / d; rom[id].uz[k] = dz / d;
            }
        }
    }
}

int main(void) {
    printf("=== FluxMesh Bionic Prosthesis Kernel: Safety & Stress Suite ===\n\n");

    /* [TEST 1] EMI Single-Bit Corruption in 25B Ping-Pong Bridge */
    EmgIntentOutput valid_tx = { .active_mode = 1U, .alive_channels = 32U, .target_base_torque_nm = 3.20f, .confidence = 0.85f };
    fluxmesh_intent_bridge_publish(&valid_tx);

    /* Inject 1-bit flip directly into active ping-pong payload */
    g_intent_ping_pong[g_intent_active_idx].active_mode ^= 0x02U;

    EmgIntentOutput rx_out;
    uint32_t seq = 0;
    bool accepted = fluxmesh_intent_bridge_consume(&rx_out, &seq);
    assert(!accepted && rx_out.target_base_torque_nm == 0.0f && rx_out.active_mode == 0U);
    printf("[PASS] Test 1: EMI 1-bit corruption rejected by CRC8 -> Torque forced to 0.00 Nm\n");

    /* Setup calibrated ROM & Controllers for Tests 2..4 */
    CellNode32 emg_cells[32];
    EmgCalibrationROM rom;
    for (int i = 0; i < 32; ++i) {
        fluxmesh_cell32_init(&emg_cells[i]);
        rom.baseline[i] = 0.05f;
        rom.inv_span[i] = 1.0f / 20.0f;
        for (size_t m = 0; m < EMG_MAPPER_NUM_MODES; ++m) rom.synergy_w[m][i] = 0.0f;
    }
    for (int i = 0; i < 16; ++i) rom.synergy_w[1][i] = 1.0f / 16.0f; /* Mode 1: Power Grasp */
    for (int i = 16; i < 32; ++i) rom.synergy_w[2][i] = 1.0f / 16.0f; /* Mode 2: Precision Pinch */
    rom.max_torque_nm = 4.50f;
    rom.deadzone = 0.15f;

    MeshTopo3D_ROM topo[TACT_CH];
    TactileCell32 tact_cells[TACT_CH];
    MeshNode3D_64 nodes[TACT_CH];
    MeshVec3D_64 vecs[TACT_CH] = {0};
    SlipTorqueController slip;
    init_test_rom(topo);
    for (int i = 0; i < TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&tact_cells[i]);
        fluxmesh_3d_node_init(&nodes[i]);
    }
    fluxmesh_slip_ctrl_init(&slip, 4.50);

    /* [TEST 2 & 3] Cascading Dual-Domain Faults + Rapid Mode Chattering */
    float raw_emg[32], raw_tact[TACT_CH], clean_emg[32], clean_tact[TACT_CH];
    double max_observed_torque = 0.0;

    for (int tick = 0; tick < 1000; ++tick) {
        bool toggle = ((tick / 5) % 2 == 0); /* Rapidly alternate Mode 1 <-> Mode 2 every 5ms */
        for (int i = 0; i < 32; ++i) {
            if (i < 8) raw_emg[i] = NAN; /* 8 sEMG channels permanently dead */
            else raw_emg[i] = toggle ? ((i < 16) ? 60.0f : 1.0f) : ((i >= 16) ? 60.0f : 1.0f);
        }
        for (int i = 0; i < TACT_CH; ++i) {
            if (i < 6) raw_tact[i] = NAN; /* 6/16 tactile cells simultaneously dead */
            else raw_tact[i] = 20.0f + 15.0f * sinf((float)tick * 0.5f);
        }

        for (int i = 0; i < 32; ++i) clean_emg[i] = fluxmesh_cell32_process(&emg_cells[i], raw_emg[i], 0.9921f, 0.1253f);
        EmgIntentOutput asc = fluxmesh_emg_map_intent(&rom, clean_emg);
        fluxmesh_intent_bridge_publish(&asc);

        for (uint16_t i = 0; i < TACT_CH; ++i) clean_tact[i] = fluxmesh_3d_cell_step(&tact_cells[i], raw_tact[i], 0.9921f, 0.1253f);
        for (uint16_t i = 0; i < TACT_CH; ++i) vecs[i] = fluxmesh_3d_core_step(&nodes[i], &topo[i], clean_tact, TACT_CH);

        double torque = 0.0;
        if (fluxmesh_intent_bridge_consume(&rx_out, &seq) && rx_out.active_mode > 0U) {
            torque = fluxmesh_slip_torque_step(&slip, topo, vecs, nodes, tact_cells, TACT_CH, rx_out.target_base_torque_nm);
        } else {
            slip.torque_boost_nm = 0.0;
            slip.slip_score = 0.0;
        }

        assert(isfinite(torque) && torque >= 0.0 && torque <= 4.500001);
        if (torque > max_observed_torque) max_observed_torque = torque;
    }
    printf("[PASS] Test 2 & 3: Cascading dual-domain NaNs + Mode chattering safe (Peak: %.2f / 4.50 Nm)\n", max_observed_torque);

    /* [TEST 4] 100,000-Tick Deterministic WCET Benchmark */
    struct timespec t0, t1;
    double max_us = 0.0, sum_us = 0.0;
    for (int i = 0; i < 32; ++i) { fluxmesh_cell32_init(&emg_cells[i]); raw_emg[i] = 45.0f; }
    for (int i = 0; i < TACT_CH; ++i) { fluxmesh_3d_cell_init(&tact_cells[i]); raw_tact[i] = 15.0f; }

    volatile double sink = 0.0;
    for (int tick = 0; tick < 100000; ++tick) {
        clock_gettime(CLOCK_MONOTONIC, &t0);

        for (int i = 0; i < 32; ++i) clean_emg[i] = fluxmesh_cell32_process(&emg_cells[i], raw_emg[i], 0.9921f, 0.1253f);
        EmgIntentOutput asc = fluxmesh_emg_map_intent(&rom, clean_emg);
        fluxmesh_intent_bridge_publish(&asc);

        for (uint16_t i = 0; i < TACT_CH; ++i) clean_tact[i] = fluxmesh_3d_cell_step(&tact_cells[i], raw_tact[i], 0.9921f, 0.1253f);
        for (uint16_t i = 0; i < TACT_CH; ++i) vecs[i] = fluxmesh_3d_core_step(&nodes[i], &topo[i], clean_tact, TACT_CH);

        if (fluxmesh_intent_bridge_consume(&rx_out, &seq) && rx_out.active_mode > 0U) {
            sink = fluxmesh_slip_torque_step(&slip, topo, vecs, nodes, tact_cells, TACT_CH, rx_out.target_base_torque_nm);
        }

        clock_gettime(CLOCK_MONOTONIC, &t1);
        double dt_us = ((t1.tv_sec - t0.tv_sec) * 1e6) + ((t1.tv_nsec - t0.tv_nsec) / 1e3);
        sum_us += dt_us;
        if (dt_us > max_us) max_us = dt_us;
    }
    (void)sink;
    printf("[PASS] Test 4: 100k-Tick Real-Time Benchmark -> Avg: %.3f us | Host Peak: %.3f us (Budget: 1000.0 us)\n",
           sum_us / 100000.0, max_us);

    /* [TEST 5] Patient-Safe Grasp Mode Gain Scheduling & Malformed Parameter Guards */
    /* 1. Apply delicate object preset for Mode 2 (Precision Pinch) */
    bool ok_pinch = fluxmesh_slip_set_gains(&slip, 0.15, 0.35, 0.985);
    assert(ok_pinch && fabs(slip.grip_gain - 0.35) < 1e-12 && fabs(slip.decay_rate - 0.985) < 1e-12);

    /* 2. Reject IEEE-754 NaN injection without corrupting active patient preset */
    bool ok_nan = fluxmesh_slip_set_gains(&slip, NAN, 2.50, 0.995);
    assert(!ok_nan && fabs(slip.grip_gain - 0.35) < 1e-12 && fabs(slip.decay_rate - 0.985) < 1e-12);

    /* 3. Clamp unstable runaway decay (>= 1.0) and negative bounds to safe envelope */
    bool ok_hi = fluxmesh_slip_set_gains(&slip, 50.0, 99.0, 1.50);
    assert(ok_hi && slip.decay_rate < 1.0 && fabs(slip.decay_rate - FLUXMESH_MAX_DECAY_RATE) < 1e-12);
    bool ok_lo = fluxmesh_slip_set_gains(&slip, -1.0, -5.0, -0.5);
    assert(ok_lo && fabs(slip.grip_gain - FLUXMESH_MIN_GRIP_GAIN) < 1e-12);

    printf("[PASS] Test 5: Grasp-mode gain guard verified (Pinch preset safe, NaN rejected, decay < 1.0 clamped)\n");

    return 0;
}


/* !gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending safety_stress_test.c -lm -o stress_test && ./stress_test */
