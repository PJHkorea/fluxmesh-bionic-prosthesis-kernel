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
└── examples/                          # Integration & Verification
    └── bionic_prosthesis_e2e_demo.c   # End-to-end bare-metal C simulation & HIL test harness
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
[Tick  50] Seq: 50 | Mode:1 | Alive:32/32 | SlipScore:0.076 | Boost:1.10 | OutTorque:3.43 Nm
[Tick 150] Seq:150 | Mode:1 | Alive:32/32 | SlipScore:0.082 | Boost:0.36 | OutTorque:1.86 Nm
[Tick 250] Seq:250 | Mode:1 | Alive:26/32 | SlipScore:0.085 | Boost:0.09 | OutTorque:0.81 Nm
[Tick 390] Seq:390 | Mode:0 | Alive:26/32 | SlipScore:0.000 | Boost:0.00 | OutTorque:0.00 Nm
[Tick 450] Seq:399 | Mode:0 | Alive: 6/32 | SlipScore:0.000 | Boost:0.00 | OutTorque:0.00 Nm
```



### Build & Quick Start

> **Warning:** Compile with `-O2` or `-O3`. **Never use `-ffast-math` or `-Ofast`**, as they violate IEEE-754 `NaN` semantics and strip branchless sensor fault guards (`v == v`).

```bash
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/bionic_prosthesis_e2e_demo.c -lm -o e2e_demo
./e2e_demo
```

