/* %%writefile bionic_prosthesis_e2e_demo.c*/
/**
 * @file bionic_prosthesis_e2e_demo.c
 * @brief End-to-end bare-metal simulation harness for FluxMesh Bionic Prosthesis Kernel.
 * @details Demonstrates the complete 3-tier pipeline:
 *          1. Ascending: 32-Ch sEMG fault isolation & L1 synergy intent mapping
 *          2. Bridge: Lock-free 25-byte ping-pong transfer with CRC8 integrity check
 *          3. Descending: 1 kHz 3D tactile curl rerouting & incipient slip torque compensation
 *             with voluntary Mode 0 (Rest/Open) ratchet reflex inhibition.
 * @note Compile: gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/bionic_prosthesis_e2e_demo.c -lm -o e2e_demo
 * @warning Never compile with -ffast-math or -Ofast (preserves IEEE-754 NaN fault guards).
 * @license GNU GPLv3
 */

#include <stdio.h>
#include <math.h>
#include "fluxmesh_hybrid_test_core.h"
#include "fluxmesh_emg_intent_mapper.h"
#include "fluxmesh_intent_bridge.h"
#include "fluxmesh_3d_core.h"
#include "fluxmesh_slip_torque.h"

#define TACT_RINGS  4
#define TACT_SECTS  4
#define TACT_CH     (TACT_RINGS * TACT_SECTS)

static double run_prosthesis_step(
    CellNode32 emg_cells[32], const float raw_emg[32], const EmgCalibrationROM *rom,
    SlipTorqueController *slip, const MeshTopo3D_ROM *topo, MeshVec3D_64 *vecs,
    MeshNode3D_64 *nodes, TactileCell32 *tact_cells, const float *raw_tact, uint16_t n_sens,
    EmgIntentOutput *out_intent, uint32_t *out_seq
) {
    float clean_emg[32];
    for (int i = 0; i < 32; ++i) {
        clean_emg[i] = fluxmesh_cell32_process(&emg_cells[i], raw_emg[i], 0.9921f, 0.1253f);
    }

    EmgIntentOutput asc_out = fluxmesh_emg_map_intent(rom, clean_emg);
    fluxmesh_intent_bridge_publish(&asc_out);

    float clean_tact[TACT_CH];
    for (uint16_t i = 0; i < n_sens; ++i) {
        clean_tact[i] = fluxmesh_3d_cell_step(&tact_cells[i], raw_tact[i], 0.9921f, 0.1253f);
    }
    for (uint16_t i = 0; i < n_sens; ++i) {
        vecs[i] = fluxmesh_3d_core_step(&nodes[i], &topo[i], clean_tact, n_sens);
    }


    /* Inhibit residual ratchet torque immediately upon Mode 0 (Rest/Open) or CRC8 failure */
    if (!fluxmesh_intent_bridge_consume(out_intent, out_seq) || out_intent->active_mode == 0U) {
        slip->torque_boost_nm = 0.0;
        slip->slip_score = 0.0;
        return 0.0;
    }

    return fluxmesh_slip_torque_step(
        slip, topo, vecs, nodes, tact_cells, n_sens, (double)out_intent->target_base_torque_nm
    );
}

static void init_finger_rom(MeshTopo3D_ROM rom[TACT_CH]) {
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
                double dx = pos[nid][0] - pos[id][0];
                double dy = pos[nid][1] - pos[id][1];
                double dz = pos[nid][2] - pos[id][2];
                double d2 = (dx * dx) + (dy * dy) + (dz * dz);
                double d = sqrt(d2);

                rom[id].nbr_idx[k] = (uint16_t)nid;
                rom[id].inv_d2[k] = 1.0 / d2;
                rom[id].ux[k] = dx / d;
                rom[id].uy[k] = dy / d;
                rom[id].uz[k] = dz / d;
            }
        }
    }
}

int main(void) {
    CellNode32 emg_cells[32];
    for (int i = 0; i < 32; ++i) {
        fluxmesh_cell32_init(&emg_cells[i]);
    }

    MeshTopo3D_ROM topo[TACT_CH];
    TactileCell32 tact_cells[TACT_CH];
    MeshNode3D_64 nodes[TACT_CH];
    MeshVec3D_64 vecs[TACT_CH] = {0};
    SlipTorqueController slip;

    init_finger_rom(topo);
    for (int i = 0; i < TACT_CH; ++i) {
        fluxmesh_3d_cell_init(&tact_cells[i]);
        fluxmesh_3d_node_init(&nodes[i]);
    }
    fluxmesh_slip_ctrl_init(&slip, 4.50);

    /* 1. Calibration: Rest noise floor, MVC ceiling, and Mode 1 (Power Grasp) synergy */
    EmgCalibAccumulator acc;
    EmgCalibrationROM rom;
    float rest_vec[32], mvc_vec[32], grasp_prof[32] = {0};
    for (int i = 0; i < 32; ++i) {
        rest_vec[i] = 1.0f;
        mvc_vec[i] = 40.0f;
    }
    for (int i = 0; i < 16; ++i) {
        grasp_prof[i] = 35.0f; /* Assign channels 0..15 as primary flexors for Power Grasp */
    }

    fluxmesh_emg_calib_reset(&acc);
    for (int t = 0; t < 50; ++t) {
        float filt_rest[32];
        for (int i = 0; i < 32; ++i) {
            filt_rest[i] = fluxmesh_cell32_process(&emg_cells[i], rest_vec[i], 0.9921f, 0.1253f);
        }
        fluxmesh_emg_calib_feed_rest(&acc, filt_rest);
    }

    for (int i = 0; i < 32; ++i) {
        fluxmesh_cell32_init(&emg_cells[i]);
    }
    for (int t = 0; t < 50; ++t) {
        float filt_mvc[32];
        for (int i = 0; i < 32; ++i) {
            filt_mvc[i] = fluxmesh_cell32_process(&emg_cells[i], mvc_vec[i], 0.9921f, 0.1253f);
        }
        fluxmesh_emg_calib_feed_mvc(&acc, filt_mvc);
    }

    fluxmesh_emg_calib_commit(&acc, &rom, 4.50f, 0.15f);
    fluxmesh_emg_calib_set_mode_synergy(&rom, 1U, grasp_prof);

    for (int i = 0; i < 32; ++i) {
        fluxmesh_cell32_init(&emg_cells[i]);
    }

    float raw_emg[32], raw_tact[TACT_CH];
    EmgIntentOutput intent;
    uint32_t seq = 0;

    /* 2. 5-Phase End-to-End Simulation Loop (500 Ticks) */
    for (int tick = 0; tick < 500; ++tick) {
        /* Phase 1 (Tick 0..99): Nominal Power Grasp (Mode 1) */
        for (int i = 0; i < 32; ++i) raw_emg[i] = (i < 16) ? 30.0f : 1.0f;
        for (int i = 0; i < TACT_CH; ++i) raw_tact[i] = 15.0f;

        if (tick >= 100 && tick < 200) {
            /* Phase 2: Tangential shear perturbation inducing incipient slip */
            raw_tact[tick % TACT_CH] += 25.0f * sinf((float)tick * 0.4f);
        } else if (tick >= 200 && tick < 300) {
            /* Phase 3: 6-Ch sEMG permanent fault (NaN / over-voltage) -> alive_comp compensation */
            for (int i = 0; i < 6; ++i) {
                raw_emg[i] = (i % 2 == 0) ? NAN : 2e6f;
            }
        } else if (tick >= 300 && tick < 400) {
            /* Phase 4: Voluntary hand opening (Mode 0) -> immediate ratchet boost inhibition */
            for (int i = 6; i < 32; ++i) {
                raw_emg[i] = 3.0f * sinf((float)tick * 0.5f);
            }
        } else if (tick >= 400) {
            /* Phase 5: Catastrophic electrode loss (26/32 isolated -> < 8 alive fail-safe cutoff) */
            for (int i = 0; i < 26; ++i) {
                raw_emg[i] = NAN;
            }
        }

        double torque = run_prosthesis_step(
            emg_cells, raw_emg, &rom, &slip, topo, vecs, nodes, tact_cells, raw_tact, TACT_CH, &intent, &seq
        );

        if (tick == 50 || tick == 150 || tick == 250 || tick == 390 || tick == 450) {
            float comp = (intent.alive_channels >= EMG_MIN_ALIVE_CHANNELS)
                ? fminf(32.0f / (float)intent.alive_channels, 2.0f) : 0.0f;
            const char *state = (intent.alive_channels >= EMG_MIN_ALIVE_CHANNELS) ? "NOMINAL " : "FAILSAFE";

            printf("[Tick %3d] Seq:%3u | State:%s | Mode:%u | Alive:%2u/32 (Comp:%.2fx) | Slip:%.3f | Boost:%.2f | Out:%.2f Nm\n",
                   tick, seq, state, intent.active_mode, intent.alive_channels, comp,
                   slip.slip_score, slip.torque_boost_nm, torque);
        }
    }

    return 0;
}


/* !gcc -O3 -std=c11 -Iascending -Ibridge -Idescending bionic_prosthesis_e2e_demo.c -lm -o e2e_demo */
/* !./e2e_demo */
