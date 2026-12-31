# Google Colab Step-by-Step Verification Track

This directory contains **12 sequential notebook cells (`01_` through `12_`)** to reproduce all kernel simulations, safety stress tests, MCU cross-compilations, and 48-channel anatomical ROM checks on a standard Google Colab CPU runtime.

## How to Run

1. **Select CPU Runtime:** Open a new Google Colab notebook (`Runtime > Change runtime type > CPU`). No GPU is required.
2. **Paste Cells in Order (`01_` → `12_`):** Copy each file into its own code cell and run them sequentially.
   * Cells `01_` through `05_` emit the core C11 headers into `/content/` via `%%writefile`.
   * Cells `06_` through `12_` write the test harnesses, topology compiler, and sensor layout, and include commented-out `!gcc` / `!python3` commands at the bottom for instant execution.
3. **Flat Include Path Note:** Because every file is created directly inside `/content/`, remove folder prefixes from `#include` or `-I` flags (e.g., use `-I.` instead of `-Iascending -Ibridge -Idescending`) when uncommenting the build lines at the bottom of cells `06_`, `07_`, `08_`, and `12_`.

## Sequential Cell Guide

### Stage 1: Core C11 Kernel Headers (`01_` – `05_`)
* **`01_fluxmesh_hybrid_test_core.py`** — Writes the Layer-1 32-channel sEMG spatial grid filter and apoptosis fault latch header.
* **`02_fluxmesh_emg_intent_mapper.py`** — Writes the division-free L1 muscle-synergy projector and dropout compensator header.
* **`03_fluxmesh_intent_bridge.py`** — Writes the 25-byte lock-free ping-pong double buffer with J1850 CRC8 verification.
* **`04_fluxmesh_3d_core.py`** — Writes the branchless 3D curved-surface tangent curl (`n × G`) rerouting solver.
* **`05_fluxmesh_slip_torque.py`** — Writes the `sqrt()`-free incipient slip detector and asymmetric ratchet torque controller.

### Stage 2: Closed-Loop Simulation & Adversarial Safety (`06_` – `08_`)
* **`06_bionic_prosthesis_e2e_demo.py`** — Writes and runs the 5-phase closed-loop simulation covering nominal grasp, slip reflex, sEMG fault compensation, voluntary Mode 0 release, and fail-safe cutoff.
* **`07_safety_stress_test.py`** — Writes and runs the 5-part fault-injection suite (EMI 1-bit CRC8 rejection, dual-domain cascading `NaN`s, rapid mode chattering, 100k-tick WCET benchmark, and patient gain guards).
* **`08_prosthesis_mcu_port.py`** — Writes the zero-RTOS MCU firmware template and runs host SIL verification as well as ARM Cortex-M7 / RISC-V footprint checks.

### Stage 3: Offline 3D Topology Compiler & 48-Ch Hand Check (`09_` – `12_`)
* **`09_generate_topo_rom.py`** — Writes the dependency-free Python 3D topology compiler (`CSV`/`URDF` to static `const` C ROM).
* **`10_bionic_hand_5finger_48ch.py`** — Writes the 48-channel anatomical 5-finger sensor coordinate and surface normal table (`CSV`).
* **`11_compile_48ch_rom.py`** — Compiles the 48-channel CSV with `--cutoff 12.0` inter-digit isolation into a static C ROM header.
* **`12_verify_48ch.py`** — Compiles and runs the 48-channel C kernel orthogonality verification (`MaxTangentOrthoErr`).

## Reference Terminal Outputs


### `06_bionic_prosthesis_e2e_demo.py` Output
```text
[Tick  50] Seq: 50 | State:NOMINAL  | Mode:1 | Alive:32/32 (Comp:1.00x) | Slip:0.000 | Boost:0.00 | Out:2.33 Nm
[Tick 150] Seq:150 | State:NOMINAL  | Mode:1 | Alive:32/32 (Comp:1.00x) | Slip:1.443 | Boost:2.85 | Out:4.35 Nm
[Tick 250] Seq:250 | State:NOMINAL  | Mode:1 | Alive:26/32 (Comp:1.23x) | Slip:0.567 | Boost:1.20 | Out:1.92 Nm
[Tick 390] Seq:390 | State:NOMINAL  | Mode:0 | Alive:26/32 (Comp:1.23x) | Slip:0.000 | Boost:0.00 | Out:0.00 Nm
[Tick 450] Seq:399 | State:FAILSAFE | Mode:0 | Alive: 6/32 (Comp:0.00x) | Slip:0.000 | Boost:0.00 | Out:0.00 Nm
```

### `07_safety_stress_test.py` Output
```text
=== FluxMesh Bionic Prosthesis Kernel: Safety & Stress Suite ===

[PASS] Test 1: EMI 1-bit corruption rejected by CRC8 -> Torque forced to 0.00 Nm
[PASS] Test 2 & 3: Cascading dual-domain NaNs + Mode chattering safe (Peak: 4.50 / 4.50 Nm)
[PASS] Test 4: 100k-Tick Real-Time Benchmark -> Avg: 1.134 us | Host Peak: 111.098 us (Budget: 1000.0 us)
[PASS] Test 5: Grasp-mode gain guard verified (Pinch preset safe, NaN rejected, decay < 1.0 clamped)
```

### `08_prosthesis_mcu_port.py` Output (SIL & Cross-Compile Size)

```text
[SIL PASS] Final OutTorque: 0.76 Nm | SlipScore: 0.0000
```

```text
   text	   data	    bss	    dec	    hex	filename
   8596	      0	   2536	  11132	   2b7c	prosth_m7.o
   text	   data	    bss	    dec	    hex	filename
   8968	      0	   2537	  11505	   2cf1	prosth_rv64.o
```

### `11_` & `12_` Output (48-Ch ROM Compilation & Orthogonality Check)
```text
[SELF-TEST] Running End-to-End 3D ROM Generation & C Kernel Integration Test...
[SUCCESS] Generated '/tmp/tmpsx58d7h1/generated_test_rom.h' with 12 3D tactile nodes (const ROM).
[C-VERIFY] Nodes=12 | MaxTangentOrthoErr=2.78e-17
[SELF-TEST] PASSED: Generated C ROM header compiles and preserves 3D tangent orthogonality.

```
```text
[SUCCESS] Generated 'bionic_hand_rom.h' with 48 3D tactile nodes (const ROM).
```

```text
[48-CH HAND PASS] Nodes=48 | MaxTangentOrthoErr=2.78e-17
```
