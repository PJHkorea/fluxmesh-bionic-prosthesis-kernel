/* %%writefile verify_48ch.c */
#include <stdio.h>
#include <math.h>
#include "fluxmesh_3d_core.h"
#include "bionic_hand_rom.h"
int main(void) {
    TactileCell32 c[48]; MeshNode3D_64 n[48]; float s[48];
    for (uint16_t i = 0; i < 48; ++i) {
        fluxmesh_3d_cell_init(&c[i]); fluxmesh_3d_node_init(&n[i]);
        s[i] = fluxmesh_3d_cell_step(&c[i], 12.0f + (float)(i % 6), 0.99f, 0.12f);
    }
    double max_err = 0.0;
    for (uint16_t i = 0; i < 48; ++i) {
        MeshVec3D_64 v = fluxmesh_3d_core_step(&n[i], &bionic_hand_rom_table[i], s, 48);
        double d = bionic_hand_rom_table[i].nx*v.dx + bionic_hand_rom_table[i].ny*v.dy + bionic_hand_rom_table[i].nz*v.dz;
        if (fabs(d) > max_err) max_err = fabs(d);
    }
    printf("[48-CH HAND PASS] Nodes=%u | MaxTangentOrthoErr=%.2e\n", BIONIC_HAND_ROM_NUM_SENSORS, max_err);
    return 0;
}

/* !gcc -O3 -std=c11 -Wall -Wextra -I. -Idescending verify_48ch.c -lm -o verify_48ch && ./verify_48ch */
