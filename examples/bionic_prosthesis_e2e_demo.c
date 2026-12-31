/* Compile: gcc -O3 -std=c11 -Iascending -Ibridge -Idescending examples/bionic_prosthesis_e2e_demo.c -lm -o e2e_demo */
#include <stdio.h>
#include <math.h>
#include "fluxmesh_hybrid_test_core.h"
#include "fluxmesh_emg_intent_mapper.h"
#include "fluxmesh_intent_bridge.h"
#include "fluxmesh_3d_core.h"
#include "fluxmesh_slip_torque.h"

static double run_prosthesis_step(
    CellNode32 emg_cells[32], const float raw_emg[32], const EmgCalibrationROM *rom,
    SlipTorqueController *slip, const MeshTopo3D_ROM *topo, MeshVec3D_64 *vecs,
    MeshNode3D_64 *nodes, TactileCell32 *tact_cells, const float *raw_tact, uint16_t n_sens,
    EmgIntentOutput *out_intent, uint32_t *out_seq
) {
    float clean_emg[32];
    for (int i = 0; i < 32; ++i)
        clean_emg[i] = fluxmesh_cell32_process(&emg_cells[i], raw_emg[i], 0.9921f, 0.1253f);

    EmgIntentOutput asc_out = fluxmesh_emg_map_intent(rom, clean_emg);
    fluxmesh_intent_bridge_publish(&asc_out);

    float clean_tact[16];
    for (uint16_t i = 0; i < n_sens; ++i) {
        clean_tact[i] = fluxmesh_3d_cell_step(&tact_cells[i], raw_tact[i], 0.9921f, 0.1253f);
        vecs[i] = fluxmesh_3d_core_step(&nodes[i], &topo[i], clean_tact, n_sens);
    }

    if (!fluxmesh_intent_bridge_consume(out_intent, out_seq) || out_intent->active_mode == 0U) {
        slip->torque_boost_nm = 0.0; /* Mode 0 손 펴기 또는 CRC 실패 시 래칫 억제 */
        slip->slip_score = 0.0;
        return 0.0;
    }
    return fluxmesh_slip_torque_step(slip, topo, vecs, nodes, tact_cells, n_sens, out_intent->target_base_torque_nm);
}

#define TACT_RINGS  4
#define TACT_SECTS  4
#define TACT_CH     (TACT_RINGS * TACT_SECTS)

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
                double dx = pos[nid][0] - pos[id][0], dy = pos[nid][1] - pos[id][1], dz = pos[nid][2] - pos[id][2];
                double d2 = dx*dx + dy*dy + dz*dz, d = sqrt(d2);
                rom[id].nbr_idx[k] = (uint16_t)nid; rom[id].inv_d2[k] = 1.0 / d2;
                rom[id].ux[k] = dx / d; rom[id].uy[k] = dy / d; rom[id].uz[k] = dz / d;
            }
        }
    }
}

int main(void) {
    CellNode32 emg_cells[32];
    for (int i = 0; i < 32; ++i) fluxmesh_cell32_init(&emg_cells[i]);

    MeshTopo3D_ROM topo[TACT_CH];
    TactileCell32 tact_cells[TACT_CH];
    MeshNode3D_64 nodes[TACT_CH];
    MeshVec3D_64 vecs[TACT_CH] = {0};
    SlipTorqueController slip;

    init_finger_rom(topo);
    for (int i = 0; i < TACT_CH; ++i) { fluxmesh_3d_cell_init(&tact_cells[i]); fluxmesh_3d_node_init(&nodes[i]); }
    fluxmesh_slip_ctrl_init(&slip, 4.50);

    /* 1. 캘리브레이션: Rest, MVC 및 Mode 1(Power Grasp) 시너지 등록 */
    EmgCalibAccumulator acc;
    EmgCalibrationROM rom;
    float rest_vec[32], mvc_vec[32], grasp_prof[32] = {0};
    for (int i = 0; i < 32; ++i) { rest_vec[i] = 0.05f; mvc_vec[i] = 1.00f; }
    for (int i = 0; i < 16; ++i) grasp_prof[i] = 0.90f; /* 0~15번 채널을 파워 그립 주동근으로 설정 */

    fluxmesh_emg_calib_reset(&acc);
    fluxmesh_emg_calib_feed_rest(&acc, rest_vec);
    fluxmesh_emg_calib_feed_mvc(&acc, mvc_vec);
    fluxmesh_emg_calib_commit(&acc, &rom, 4.50f, 0.08f);
    fluxmesh_emg_calib_set_mode_synergy(&rom, 1U, grasp_prof);

    float raw_emg[32], raw_tact[TACT_CH];
    EmgIntentOutput intent;
    uint32_t seq = 0;

    /* 2. E2E 5단계 시뮬레이션 루프 (500 틱) */
    for (int tick = 0; tick < 500; ++tick) {
        for (int i = 0; i < 32; ++i) raw_emg[i] = (i < 16) ? 0.75f : 0.05f;
        for (int i = 0; i < TACT_CH; ++i) raw_tact[i] = 0.40f;

        if (tick >= 100 && tick < 200) {
            /* Phase 2: 초기 미끄러짐(전단 압력 급변) 유발 */
            raw_tact[tick % TACT_CH] += 1.50f * sinf((float)tick * 0.3f);
        } else if (tick >= 200 && tick < 300) {
            /* Phase 3: sEMG 6채널 과전압/NaN 결함 주입 (정상 26채널 -> alive_comp 보상) */
            for (int i = 0; i < 6; ++i) raw_emg[i] = (i % 2 == 0) ? NAN : 2e6f;
        } else if (tick >= 300 && tick < 400) {
            /* Phase 4: 치명적 다중 탈락 (26채널 결함 -> alive < 8 Fail-Safe 차단) */
            for (int i = 0; i < 26; ++i) raw_emg[i] = NAN;
        } else if (tick >= 400) {
            /* Phase 5: 사용자 손 펴기(Mode 0) 전환 -> 래칫 토크 즉시 해제 */
            for (int i = 0; i < 32; ++i) raw_emg[i] = 0.05f;
        }

        double torque = run_prosthesis_step(
            emg_cells, raw_emg, &rom, &slip, topo, vecs, nodes, tact_cells, raw_tact, TACT_CH, &intent, &seq
        );

        if (tick == 50 || tick == 150 || tick == 250 || tick == 350 || tick == 420) {
            printf("[Tick %3d] Seq:%3u | Mode:%u | Alive:%2u/32 | SlipScore:%.3f | Boost:%.2f | OutTorque:%.2f Nm\n",
                   tick, seq, intent.active_mode, intent.alive_channels, slip.slip_score, slip.torque_boost_nm, torque);
        }
    }
    return 0;
}
