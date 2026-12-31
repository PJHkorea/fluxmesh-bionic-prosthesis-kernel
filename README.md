## FluxMesh Bionic Prosthesis Kernel

A bare-metal, lock-free, branchless C spinal reflex and motor-intent kernel for bionic prostheses.
fluxmesh-bionic-prosthesis-kernel bridges high-level neuromuscular intent decoding (32-channel surface EMG) with high-frequency tactile spinal reflexes (1 kHz 3D incipient slip compensation) through an isolated, zero-allocation, CRC8-verified ping-pong bridge.

---


### System Architecture & Data Flow

The kernel decouples supraspinal motor intent (Ascending) from local tactile spinal reflexes (Descending) across an asynchronous, lock-free boundary (Bridge). This guarantees deterministic O(1) execution and prevents slow or noisy biosignal processing from blocking the 1 kHz actuator reflex loop.

```text
====================================================================================================
                                 FLUXMESH BIONIC PROSTHESIS KERNEL
====================================================================================================

  [ ASCENDING: Motor Intent ]             [ BRIDGE ]               [ DESCENDING: Spinal Reflex ]
  (100 Hz - 500 Hz Async)           (Lock-Free Isolation)               (1 kHz Hard Real-Time)

  +-------------------------+                                      +-----------------------------+

  |  32-Ch sEMG Sensor Grid |                                      |   N-Ch 3D Tactile Array     |
  +------------+------------+                                      +--------------+--------------+

               |                                                                  |
               v                                                                  v
  +-------------------------+                                      +-----------------------------+

  |  Fault Isolation &      |                                      |  3D Tangent Curl Rerouter   |
  |  2D Spatial Rerouting   |                                      |  (Surface Normal Projection)|
  +------------+------------+                                      +--------------+--------------+

               |                                                                  |
               v                                                                  v
  +-------------------------+       +--------------------+         +-----------------------------+

  |  L1 Synergy Mapper      |       |  25-Byte Ping-Pong |         |  Incipient Slip Detector &  |
  |  - Deadzone Gating      +------>|  Double Buffer     +-------->|  Asymmetric Ratchet Torque  |
  |  - Mode 0..3 Projection |       |  + CRC8 Integrity  |         |  (Mode 0 Reflex Inhibition) |
  +-------------------------+       +--------------------+         +--------------+--------------+
                                                                                  |
                                                                                  v
                                                                   +-----------------------------+

                                                                   | Clamped Actuator Torque(Nm) |
                                                                   +-----------------------------+
====================================================================================================
```

---

```text
fluxmesh-bionic-prosthesis-kernel/
├── ascending/                         # [Ascending] sEMG Fault Rerouting & Motor Intent Mapping
│   ├── fluxmesh_hybrid_test_core.h    # 32-Ch sEMG apoptosis masking & 2D spatial rerouting
│   └── fluxmesh_emg_intent_mapper.h   # Pure-C L1 synergy normalization & deadzone gating
│
├── bridge/                            # [Bridge] Asynchronous Lock-Free Domain Isolation
│   └── fluxmesh_intent_bridge.h       # 25-Byte Ping-Pong double buffer with CRC8 verification
│
├── descending/                        # [Descending] 1 kHz 3D Tactile Spinal Reflex Loop
│   ├── fluxmesh_3d_core.h             # 3D curved surface tangent curl vector rerouter
│   └── fluxmesh_slip_torque.h         # Sqrt-free incipient slip detector & ratchet compensator
│
└── examples/                          # Integration, Verification & MCU Porting
│   ├── bionic_prosthesis_e2e_demo.c   # 5-phase bare-metal end-to-end simulation harness
│   ├── safety_stress_test.c           # Adversarial fault-injection & 100k-tick benchmark suite
│   └── prosthesis_mcu_port.c          # Zero-RTOS ARM Cortex-M / RISC-V firmware template
│
├── tools/                             # Offline ROM Compilers & Utilities
│   ├── README.md                      # 48-Ch anatomical hand layout & cutoff guide
│   ├── generate_topo_rom.py           # CSV/URDF 3D sensor mesh -> const C ROM header compiler
│   ├── bionic_hand_5finger_48ch.csv   # 5-finger (48-Ch) anatomical prosthesis 3D sensor layout
│   └── verify_48ch.c                  # 48-Ch C kernel tangent orthogonality verification
│
└── colab/                             # Step-by-Step Google Colab Reproduction Track
    └── README.md                      # 12 sequential notebook cells (01_ through 12_)




```

---


### Three-Tier Pipeline Details


1. Ascending Domain (ascending/)

• Spatial Fault Healing (fluxmesh_hybrid_test_core.h): Detects detached, saturated, or noisy electrodes (-99.0f sentinel or IEEE-754 NaN) and dynamically reroutes neighboring 2D grid signals without stalling the pipeline.
• Branchless Synergy Projection (fluxmesh_emg_intent_mapper.h):
	• Normalizes 32-channel sEMG amplitudes in O(1) time without runtime division (inv_span precomputed in ROM).
	• Projects normalized muscle activations onto L1-normalized grasp synergies (0: Rest/Open, 1: Power Grasp, 2: Precision Pinch, 3: Tripod).
	• Applies proportional amplitude compensation (alive_comp, capped at 2.0×) when electrodes drop out, and enforces a hard fail-safe cutoff (target_base_torque_nm = 0.0f) if surviving channels fall below EMG_MIN_ALIVE_CHANNELS (8 channels).

2. Lock-Free Isolation Bridge (bridge/)

• Asynchronous Rate Decoupling (fluxmesh_intent_bridge.h): Safely bridges slower sEMG intent updates (100–500 Hz) with the hard real-time 1 kHz tactile reflex loop without mutexes, spinlocks, or dynamic memory allocation.
• 25-Byte Ping-Pong + CRC8: Guarantees atomic-like packet handoff and validates payload integrity via CRC8 checksums before feeding EmgIntentOutput into the descending controller.

3. Descending Domain (descending/)

• 3D Tangent Curl Rerouting (fluxmesh_3d_core.h): Projects tactile shear/pressure gradients onto precomputed 3D curved surface normals (MeshTopo3D_ROM), routing around damaged tactile cells (isolated).
• Incipient Slip & Asymmetric Ratchet (fluxmesh_slip_torque.h):
	• Computes 3D rotational moments ( $\mathbf{r} \times \mathbf{V}$ ) and angular spin ( $\sin^2\theta$ ) without sqrt() or acos().
	• Applies a fast-grip, slow-release asymmetric ratchet (grip_gain vs. decay_rate < 1.0) to arrest object slip immediately while preventing violent torque spikes.
• Mode 0 Reflex Inhibition (Control Loop Policy): When the user commands active_mode == 0 (Rest/Open), the integration loop immediately zeroes torque_boost_nm and slip_score so residual ratchet torque never fights voluntary hand opening.

---

###  Real-Time & Safety Guarantees

| Property | Kernel Guarantee |
| :--- | :--- |
| **Execution Complexity** | Strictly deterministic `O(1)` per tick across fixed 32-Ch / N-Ch loops |
| **Memory Model** | Zero heap allocation (`malloc`-free), static ROM/RAM structs, 1-clock bank swap ready |
| **Control Flow** | Branchless arithmetic masking in hot paths to prevent pipeline stalls |
| **Sensor Fault Tolerance** | Graceful degradation under multi-channel sEMG (`-99.0f`/`NaN`) and tactile cell dropouts |
| **Actuator Protection** | Dual-stage torque ceiling clamping (`max_torque_nm`) + integral anti-windup |

---
### examples/bionic_prosthesis_e2e_demo.c
```text
[Tick  50] Seq: 50 | State:NOMINAL  | Mode:1 | Alive:32/32 (Comp:1.00x) | Slip:0.000 | Boost:0.00 | Out:2.33 Nm
[Tick 150] Seq:150 | State:NOMINAL  | Mode:1 | Alive:32/32 (Comp:1.00x) | Slip:1.443 | Boost:2.85 | Out:4.35 Nm
[Tick 250] Seq:250 | State:NOMINAL  | Mode:1 | Alive:26/32 (Comp:1.23x) | Slip:0.567 | Boost:1.20 | Out:1.92 Nm
[Tick 390] Seq:390 | State:NOMINAL  | Mode:0 | Alive:26/32 (Comp:1.23x) | Slip:0.000 | Boost:0.00 | Out:0.00 Nm
[Tick 450] Seq:399 | State:FAILSAFE | Mode:0 | Alive: 6/32 (Comp:0.00x) | Slip:0.000 | Boost:0.00 | Out:0.00 Nm
```

### examples/safety_stress_test.c

*Measured on x86_64 Linux VM (Google Colab, `gcc -O3 -std=c11`):*

```text
=== FluxMesh Bionic Prosthesis Kernel: Safety & Stress Suite ===

[PASS] Test 1: EMI 1-bit corruption rejected by CRC8 -> Torque forced to 0.00 Nm
[PASS] Test 2 & 3: Cascading dual-domain NaNs + Mode chattering safe (Peak: 4.50 / 4.50 Nm)
[PASS] Test 4: 100k-Tick Real-Time Benchmark -> Avg: 1.152 us | Host Peak: 91.421 us (Budget: 1000.0 us)
[PASS] Test 5: Grasp-mode gain guard verified (Pinch preset safe, NaN rejected, decay < 1.0 clamped)
```

### examples/prosthesis_mcu_port.c
*Host Software-in-the-Loop (SIL) verification (`-DHOST_SIL_TEST`):*
```text
[SIL PASS] Final OutTorque: 0.76 Nm | SlipScore: 0.0000
```

---

```text
!apt-get update -qq && apt-get install -y -qq gcc-arm-none-eabi gcc-riscv64-unknown-elf

!arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending \
  -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c prosthesis_mcu_port.c -o prosth_m7.o

!riscv64-unknown-elf-gcc -O3 -std=c11 -Wall -Werror -Iascending -Ibridge -Idescending \
  -march=rv64gc -mabi=lp64d -c prosthesis_mcu_port.c -o prosth_rv64.o

!arm-none-eabi-size prosth_m7.o && riscv64-unknown-elf-size prosth_rv64.o

   text	   data	    bss	    dec	    hex	filename
   8596	      0	   2536	  11132	   2b7c	prosth_m7.o
   text	   data	    bss	    dec	    hex	filename
   8968	      0	   2537	  11505	   2cf1	prosth_rv64.o
   
```
*Bare-metal static memory footprint (`arm-none-eabi-gcc` / `riscv64-unknown-elf-gcc -O3`):*


| Target Architecture | Flash (`.text` + `.rodata`) | Initialized (`.data`) | Static SRAM (`.bss`) | Total Footprint |
| :--- | :---: | :---: | :---: | :---: |
| **ARM Cortex-M7** (`-mfpu=fpv5-d16 -mfloat-abi=hard`) | `8,596 B` | `0 B` | `2,536 B` | **`11,132 B`** (~10.9 KB) |
| **RISC-V RV64GC** (`-march=rv64gc -mabi=lp64d`) | `8,968 B` | `0 B` | `2,537 B` | **`11,505 B`** (~11.2 KB) |



### tools/verify_48ch.c

```text
[48-CH HAND PASS] Nodes=48 | MaxTangentOrthoErr=2.78e-17
```
---

### tools/generate_topo_rom.py

Offline compiler converting custom CSV or URDF 3D sensor coordinates into a zero-overhead `const` C ROM header (`MeshTopo3D_ROM`):

```bash
# 1) End-to-end self-test (synthetic 3D spherical cap -> normal estimation -> GCC C kernel check)
python3 tools/generate_topo_rom.py --self-test

# 2) Single finger or palm pad ROM from CSV/URDF
python3 tools/generate_topo_rom.py --csv finger_sensors.csv --out finger_rom.h

# 3) Multi-finger prosthesis ROM (use --cutoff to prevent cross-finger neighbor linking)
python3 tools/generate_topo_rom.py --urdf prosthesis_hand.urdf --link-filter tactile --cutoff 12.0 --out hand_rom.h

# 4) Compile included 5-finger (48-Ch) anatomical prosthesis sample (--cutoff 12.0 isolates fingers)
python3 tools/generate_topo_rom.py --csv tools/bionic_hand_5finger_48ch.csv --cutoff 12.0 --prefix bionic_hand_rom --out bionic_hand_rom.h

```
See **[tools/README.md](tools/README.md)** and **[tools/verify_48ch.c](tools/verify_48ch.c)** for the 48-channel anatomical sensor map and inter-digit isolation details.


---

### Build

> **Warning:** Compile with `-O2` or `-O3`. **Never use `-ffast-math` or `-Ofast`**, as they violate IEEE-754 `NaN` semantics and strip branchless sensor fault guards (`v == v`).

 1. End-to-End Prosthesis Simulation Demo
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/bionic_prosthesis_e2e_demo.c -lm -o e2e_demo && ./e2e_demo

 2. Adversarial Fault-Injection & WCET Stress Suite
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/safety_stress_test.c -lm -o stress_test && ./stress_test

 3. Bare-Metal MCU Firmware Porting Template (Host SIL Verification)
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending -DHOST_SIL_TEST examples/prosthesis_mcu_port.c -lm -o prosth_sil && ./prosth_sil

---

### Mathematical Foundations

For full algebraic derivations, numerical stability bounds, and 3D vector orthogonality proofs, see **[docs/DERIVATION.md](docs/DERIVATION.md)**.



