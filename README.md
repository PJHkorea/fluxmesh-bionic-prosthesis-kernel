## FluxMesh Bionic Prosthesis Kernel

A bare-metal, lock-free, branchless C spinal reflex and motor-intent kernel for bionic prostheses.
fluxmesh-bionic-prosthesis-kernel bridges high-level neuromuscular intent decoding (32-channel surface EMG) with high-frequency tactile spinal reflexes (1 kHz 3D incipient slip compensation) through an isolated, zero-allocation, CRC8-verified ping-pong bridge.

---


### System Architecture & Data Flow
> **Hardware-Agnostic & Cost-Accessible by Design:**  
> FluxMesh decouples clinical-grade 1 kHz spinal control from expensive proprietary hardware. By embedding software-level DSP conditioning, 3D tangential slip reconstruction from 1D pressure gradients ($\vec{n} \times \vec{G}$), and $I^2t$ actuator protection directly into zero-dependency C11, the exact same kernel scales seamlessly from **sub-$200 maker prototypes** (1D Velostat + STM32G4/RP2350) to **high-end clinical prostheses** (3-axis tactile arrays + STM32H7/RISC-V)—requiring only ROM table updates without modifying a single line of kernel code. See **[docs/HARDWARE_BOM.md](docs/HARDWARE_BOM.md)** for both Tier 1 and Tier 2 builds.


The kernel decouples supraspinal motor intent (**Ascending**), local tactile spinal reflexes (**Descending Hot Path**), and optional sensory neuro-feedback (**Shadow Path**) across asynchronous, lock-free CRC8 double-buffer boundaries (**Bridges**). This guarantees deterministic O(1) execution and prevents slow biosignal processing or peripheral telemetry/stimulation from blocking the 1 kHz actuator reflex loop.

```text
====================================================================================================
                                 FLUXMESH BIONIC PROSTHESIS KERNEL
====================================================================================================

  [ ASCENDING: Motor Intent ]           [ INTENT BRIDGE ]         [ DESCENDING: Spinal Hot Path ]
  (100 Hz - 500 Hz Async)            (Lock-Free Isolation)             (1 kHz Hard Real-Time)

  +-------------------------+                                      +-----------------------------+

  |  32-Ch sEMG Sensor Grid |                                      |   N-Ch 3D Tactile Array     |
  +------------+------------+                                      +--------------+--------------+

               |                                                                  |
               v                                                                  v
  +-------------------------+                                      +-----------------------------+

  |  DF2T DSP + 5ms Hold    |<- - - - - - - - - - - - - - - - - -+ |  3D Tangent Curl Rerouter   |
  | (Notch, BPF, MAV Guard) |     (1-bit sEMG Blanking Flag)     | | (Surface Normal Projection) |
  +------------+------------+                                    | +--------------+--------------+

               |                                                 |                |
               v                                                 |                v
  +-------------------------+                                    | +-----------------------------+

  |  Fault Isolation &      |                                    | |  Dual-Mode Slip Detector &  |
  |  2D Spatial Rerouting   |                                    | |  Anti-Crush Ratchet Torque  |
  +------------+------------+                                    | | (Mode 0 Reflex Inhibition)  |

               |                                                 | +--------------+--------------+
               v                                                 |                |
  +-------------------------+       +--------------------+       |   +------------+------------+

  |  L1 Synergy Mapper      |       | 25-Byte Ping-Pong  |       |   |                         |
  |  - Deadzone Gating      +------>| Double Buffer      +-------+-->v                         v
  |  - Mode 0..3 Projection |       | + J1850 CRC8       |       | +-----------------+ +-------+--------------+
  +-------------------------+       +--------------------+       | | Clamped PWM     | | 16-Byte Shadow Link  |

                                                                 | | (I2t & Slew)    | | (CRC8 + 30ms WDT)    |
                                                                 | +-----------------+ +-------+--------------+

                                                                 |                             |
                                                                 |   [ SHADOW PATH (Sub-MCU) ] v

                                                                 |   (Galvanically Isolated)   |
                                                                 |                     +-------+--------------+

                                                                 |                     | Biphasic TENS Engine |
                                                                 |                     | (<=2uC Fuse, UVLO)   |
                                                                 |                     +-------+--------------+

                                                                 |                             |
                                                                 +- - - - - - - - - - - - - - -+
====================================================================================================


```

---

```text
fluxmesh-bionic-prosthesis-kernel/
├── ascending/                         # Ascending Motor Intent Pipeline
│   ├── fluxmesh_emg_dsp_frontend.h    # 1 kHz DF2T Biquad DSP (60Hz Notch, 30-450Hz BPF, MAV)
│   ├── fluxmesh_hybrid_test_core.h    # Layer-1 32-Ch spatial grid filter & apoptosis fault latch
│   └── fluxmesh_emg_intent_mapper.h   # Division-free L1 muscle-synergy projector & dropout comp
│
├── bridge/                            # Inter-Core Synchronization Layer
│   └── fluxmesh_intent_bridge.h       # Lock-free 25-byte ping-pong double buffer with CRC8
│
├── descending/                        # Descending 1 kHz Tactile Reflex & Actuator Layer
│   ├── fluxmesh_3d_core.h             # Branchless 3D tangent curl (n x G) fault rerouting
│   ├── fluxmesh_slip_torque.h         # Sqrt-free incipient slip detector & ratchet controller
│   └── fluxmesh_actuator_driver.h     # Division-free torque-to-PWM mapper & I2t thermal guard
│
├── examples/
│   ├── bionic_prosthesis_e2e_demo.c         # End-to-end 32-Ch sEMG + 16-Ch 3D tactile closed-loop SIL demo
│   ├── safety_stress_test.c                 # Adversarial EMI corruption, NaN cascade & 100k-tick benchmark
│   ├── test_emg_dsp.c                       # sEMG analog front-end DSP verification (Notch, BPF, MAV, Faults)
│   ├── test_actuator_driver.c               # Slew-rate limiter, I²t thermal derating & Back-EMF verification
│   ├── test_gravity_slip.c                  # Closed-loop nonlinear plant sweep (backlash, stiction & gravity slip)
│   ├── prosthesis_mcu_port.c                # Bare-metal 1 kHz ISR + __WFI() firmware port template (1-axis)
│   ├── multi_finger_hand_port.c             # 5-finger 48-Ch bare-metal hand port with delayed thumbing & haptics
│   ├── stm32h7_bsp_port.c                   # Reference STM32H743/H750 bare-metal BSP (TIM1/8 PWM, D2 DMA, FPU FZ)
│   ├── test_stm32h7_bsp.c                   # Host SIL & mock CMSIS register verification harness for STM32H7 BSP
│   ├── riscv_bsp_port.c                     # Reference RISC-V RV64GC bare-metal BSP (CLINT 1kHz, PLIC DMA, PWM)
│   ├── test_riscv_bsp.c                     # Host SIL & mock MMIO register verification harness for RISC-V BSP
│   ├── sensory_feedback_port.c              # [Optional Extension] Charge-balanced biphasic TENS neuro-feedback interlock
│   └── shadow_submcu_port.c                 # [Optional Extension] Isolated Shadow-Path Sub-MCU (TENS, BLE & BMS UVLO)
│
│
├── tools/                             # Offline ROM Compilers & Utilities
│   ├── README.md                      # 48-Ch anatomical hand layout & cutoff guide
│   ├── calib_capture.py               # Live UART / CSV 32-Ch patient sEMG -> const ROM compiler
│   ├── generate_topo_rom.py           # CSV/URDF 3D sensor mesh -> const C ROM header compiler
│   ├── bionic_hand_5finger_48ch.csv   # 5-finger (48-Ch) anatomical prosthesis 3D sensor layout
│   └── verify_48ch.c                  # 48-Ch C kernel tangent orthogonality verification
│
├── docs/                              # Mathematical Proofs & Hardware Integration Guides
│   ├── DERIVATION.md                  # Algebraic stability proofs & 3D vector orthogonality
│   └── HARDWARE_BOM.md                # Recommended MCU, coreless DC, AFE & tactile sensor BOM
│
└── colab/                             # Step-by-Step Google Colab Reproduction Track
    └── README.md                      # 27 sequential notebook cells (01_ through 27_)




```

---


### Three-Tier Pipeline Details


1. **Ascending Domain (`ascending/`)**
   * **Analog Front-End DSP (`fluxmesh_emg_dsp_frontend.h`):** Conditions raw microvolt sEMG samples (`1 kHz` Fs) via a `60 Hz` powerline notch filter, `30–450 Hz` Butterworth bandpass, and scaled MAV envelope rectifier with `NaN`/ADC-rail saturation protection (`-99.0f`) and a `5 ms` sample-and-hold TENS blanking interlock (`fluxmesh_emg_dsp_step_gated`).
   * **Spatial Fault Healing (`fluxmesh_hybrid_test_core.h`):** Detects detached, saturated, or noisy electrodes (`-99.0f` sentinel or IEEE-754 `NaN`) and dynamically reroutes neighboring 2D grid signals without stalling the pipeline.
   * **Branchless Synergy Projection (`fluxmesh_emg_intent_mapper.h`):**
     * Normalizes 32-channel sEMG amplitudes in `O(1)` time without runtime division (`inv_span` precomputed in ROM).
     * Projects normalized muscle activations onto L1-normalized grasp synergies (`0`: Rest/Open, `1`: Power Grasp, `2`: Precision Pinch, `3`: Tripod).
     * Applies proportional amplitude compensation (`alive_comp`, capped at `2.0×`) when electrodes drop out, and enforces a hard fail-safe cutoff (`target_base_torque_nm = 0.0f`) if surviving channels fall below `EMG_MIN_ALIVE_CHANNELS` (8 channels).

2. **Lock-Free Isolation Bridge (`bridge/`)**
   * **Asynchronous Rate Decoupling (`fluxmesh_intent_bridge.h`):** Safely bridges slower sEMG intent updates (`100–500 Hz`) with the hard real-time `1 kHz` tactile reflex loop without mutexes, spinlocks, or dynamic memory allocation.
   * **25-Byte Ping-Pong + CRC8:** Guarantees atomic-like packet handoff and validates payload integrity via CRC8 checksums before feeding `EmgIntentOutput` into the descending controller.

3. **Descending Domain (`descending/`)**
   * **3D Tangent Curl Rerouting (`fluxmesh_3d_core.h`):** Projects tactile shear/pressure gradients onto precomputed 3D curved surface normals (`MeshTopo3D_ROM`), routing around damaged tactile cells (`isolated`).
   * **Incipient Slip & Asymmetric Ratchet (`fluxmesh_slip_torque.h`):**
     * Computes 3D rotational moments ($\mathbf{r} \times \mathbf{V}$), angular spin ($\sin^2\theta$), and gravity-aligned translational shear summation ($\sum \mathbf{V}$) with deceleration anti-crush gating without `sqrt()` or `acos()`.
     * Applies a fast-grip, slow-release asymmetric ratchet (`grip_gain` vs. `decay_rate < 1.0`) to arrest object slip immediately while preventing violent torque spikes.
   * **Mode 0 Reflex Inhibition (Control Loop Policy):** When the user commands `active_mode == 0` (Rest/Open), the integration loop immediately zeroes `torque_boost_nm` and `slip_score` so residual ratchet torque never fights voluntary hand opening.
   * **Drivetrain & $I^2t$ Thermal Guard (`fluxmesh_actuator_driver.h`):** Maps clamped joint torque (`Nm`) to motor phase current (`A`) and hardware timer PWM duty ticks without runtime division, enforcing slew-rate limits, Back-EMF voltage feed-forward, and $I^2t$ coil burnout derating.


---

### Real-Time & Safety Guarantees

| Property | Kernel Guarantee |
| :--- | :--- |
| **Execution Complexity** | Strictly deterministic `O(1)` per tick across fixed 32-Ch / N-Ch loops |
| **Memory Model** | Zero heap allocation (`malloc`-free), static ROM/RAM structs, 1-clock bank swap ready |
| **Control Flow** | Branchless arithmetic masking in hot paths to prevent pipeline stalls |
| **Signal Conditioning** | `60 Hz` powerline notch, `30–450 Hz` bandpass, IIR `NaN`/rail reset, and `5 ms` TENS blanking hold |
| **Sensor Fault Tolerance** | Graceful degradation under multi-channel sEMG (`-99.0f`/`NaN`) and tactile cell dropouts |
| **Actuator Protection** | Dual-stage torque ceiling (`max_torque_nm`), `Mode 0` release override, slew-rate limit, and $I^2t$ thermal derating |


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

*Host SIL verification (`-DHOST_SIL_TEST`) and cross-compiled binary footprint (`-O3 -std=c11`, full stack including DSP front-end and I²t actuator driver):*

```text
[SIL PASS] Torque: 2.66 Nm | Current: 2.22 A | PWM: 1361/4095 | Derated: 0

   text    data     bss     dec     hex filename
   9780       0    3504   13284    33e4 prosth_m7.o
  10104       0    3509   13613    352d prosth_rv64.o

```


| Target Architecture | Flash (`.text` + `.rodata`) | Initialized (`.data`) | Static SRAM (`.bss`) | Total Footprint |
| :--- | :---: | :---: | :---: | :---: |
| **ARM Cortex-M7** (`-mfpu=fpv5-d16 -mfloat-abi=hard`) | 9,780 B | 0 B | 3,504 B | **13,284 B** (~13.0 KB) |
| **RISC-V RV64GC** (`-march=rv64gc -mabi=lp64d`) | 10,104 B | 0 B | 3,509 B | **13,613 B** (~13.3 KB) |



### examples/multi_finger_hand_port.c

*5-finger (48-Ch) full-stack anatomical hand port featuring Delayed Thumbing, non-blocking 50 ms contact haptics, and 5-axis independent I²t PWM drivers (`-O3 -std=c11`):*

```text
[SUCCESS] Generated 'bionic_hand_rom.h' with 48 3D tactile nodes (const ROM).
=== [Tick 120ms: Delayed Thumbing Active (Thumb Held)] ===
  Thumb: 0.00 Nm (0.00 A) | Index: 2.38 Nm (1.98 A)
=== [Tick 250ms: 5-FINGER 48-CH SIL PASS] HapticPin:1 (Rem:47ms) ===
  Thumb  | Torque: 3.98 Nm | Current: 3.32 A | PWM: 2039/4095 | Derated: 0
  Index  | Torque: 3.19 Nm | Current: 2.66 A | PWM: 1632/4095 | Derated: 0
  Middle | Torque: 3.19 Nm | Current: 2.66 A | PWM: 1632/4095 | Derated: 0
  Ring   | Torque: 2.55 Nm | Current: 2.12 A | PWM: 1305/4095 | Derated: 0
  Pinky  | Torque: 1.91 Nm | Current: 1.59 A | PWM:  979/4095 | Derated: 0

   text    data     bss     dec     hex filename
  18036       0    6872   24908    614c hand_m7.o
  18534       0    6885   25419    634b hand_rv64.o
```

| Target Architecture | Flash (`.text` + `.rodata`) | Initialized (`.data`) | Static SRAM (`.bss`) | Total Footprint |
| :--- | :---: | :---: | :---: | :---: |
| **ARM Cortex-M7** (`-mfpu=fpv5-d16 -mfloat-abi=hard`) | 18,036 B | 0 B | 6,872 B | **24,908 B** (~24.3 KB) |
| **RISC-V RV64GC** (`-march=rv64gc -mabi=lp64d`) | 18,534 B | 0 B | 6,885 B | **25,419 B** (~24.8 KB) |

### Unit Verification Harnesses (`test_emg_dsp.c` & `test_actuator_driver.c`)

```text
=== FluxMesh sEMG Analog Front-End DSP Verification ===
[PASS] Test 1: 60 Hz Powerline Hum (500 uV) suppressed -> Output: 0.0070 (Target < 0.25)
[PASS] Test 2: DC Offset + 5 Hz Motion Artifact suppressed -> Output: 0.2065 (Target < 0.50)
[PASS] Test 3: 1000 uV MVC Burst (with 60Hz+DC noise) -> Scaled Envelope: 12.97 (Optimal 10..16)
[PASS] Test 4: NaN/Rail fault isolated (-99.0f) & IIR state recovered cleanly -> 0.0812
[PASS] Test 5: 50 Hz TENS Artifact Blanking Interlock -> Unblanked: 448/500 (3.13 Nm) vs Gated (5 ms): 0/500 (0.00 Nm)

=== FluxMesh Actuator Driver & I2t Thermal Protection Verification ===
[PASS] Test 1: Slew-rate limiter clamped step jump -> Tick 1 Current: 0.50 A (Req: 3.75 A)
[PASS] Test 2: I2t Thermal Derating active at 1.5s stall -> Throttled Current: 1.55 A (Energy: 14.91 J)
[PASS] Test 3: Back-EMF Feed-Forward (9.60 V -> 3276/4095 PWM) & Upper Saturation Clamped (4095)
[PASS] Test 4: NaN immediate E-Stop (0.00 A) & Negative torque ramp-down verified
```


### tools/verify_48ch.c

```text
[48-CH HAND PASS] Nodes=48 | MaxTangentOrthoErr=2.78e-17
```

### examples/test_stm32h7_bsp.c
```text
=== STM32H7 Bare-Metal BSP Verification Suite ===

[PASS] Test 1: Cortex-M7 FPU enabled with FZ=1 (Subnormal stall guard) & DN=1
[PASS] Test 2: TIM1/TIM8 12-bit PWM (ARR=4095) & TIM2 1 kHz ISR (Priority 0) armed
[PASS] Test 3: Dual DMAMUX (SPI1=37, SPI2=39) & Double-Buffer DMA Streams active
[PASS] Test 4: DMA ISRs invalidated DCache & copied 32-Ch EMG + 48-Ch Tactile buffers
[PASS] Test 5: TIM2 1 kHz ISR drove TIM1->CCR2=307/4095 & Haptic Pin HIGH
```

### tools/calib_capture.py
```text
[SELF-TEST] Simulating 32-Ch Patient sEMG Calibration & C Kernel Verification...
[SUCCESS] Generated '/tmp/tmpqao5ttaw/test_patient_rom.h' (const EmgCalibrationROM patient_emg_rom_table).
[C-VERIFY] Rest->Mode0 | Fist->Mode1 | Pinch(31/32ch)->Mode2 | Tripod->Mode3
[SELF-TEST] PASSED: Patient sEMG ROM compiled and verified against C intent mapper.
```

### colab/21_verify_patient_rom_e2e.py

*End-to-end verification compiling a simulated patient's 32-Ch sEMG CSV into `emg_patient_rom.h` and driving the 5-finger hand port (`-DUSE_PATIENT_EMG_ROM`):*

```text
[SUCCESS] Generated 'emg_patient_rom.h' (const EmgCalibrationROM patient_emg_rom_table).
=== [Tick 120ms: Delayed Thumbing Active (Thumb Held)] ===
  Thumb: 0.00 Nm (0.00 A) | Index: 2.50 Nm (2.08 A)
=== [Tick 250ms: 5-FINGER 48-CH SIL PASS] HapticPin:1 (Rem:47ms) ===
  Thumb  | Torque: 4.08 Nm | Current: 3.40 A | PWM: 2086/4095 | Derated: 0
  Index  | Torque: 3.26 Nm | Current: 2.72 A | PWM: 1669/4095 | Derated: 0
  Middle | Torque: 3.26 Nm | Current: 2.72 A | PWM: 1669/4095 | Derated: 0
  Ring   | Torque: 2.61 Nm | Current: 2.17 A | PWM: 1335/4095 | Derated: 0
  Pinky  | Torque: 1.96 Nm | Current: 1.63 A | PWM: 1002/4095 | Derated: 0
```

### examples/riscv_bsp_port.c & examples/test_riscv_bsp.c  (RISC-V RV64GC BSP Footprint & Register Verification)
```text
   text	   data	    bss	    dec	    hex	filename
  19700	      0	   7549	  27249	   6a71	riscv_bsp.o

=== RISC-V RV64GC Bare-Metal BSP Verification Suite ===

[PASS] Test 1: RISC-V CLINT 1 kHz timer armed (mtime=50000 -> mtimecmp=60000)
[PASS] Test 2: RISC-V PWM0/PWM1 12-bit center-aligned PWM (PWMCMP0=4095) active
[PASS] Test 3: PLIC (IRQ1=sEMG, IRQ2=Tactile) & Double-Buffer DMAs active
[PASS] Test 4: PLIC DMA ISRs executed fence iorw & copied 32-Ch EMG + 48-Ch Tactile
[PASS] Test 5: CLINT 1 kHz ISR stepped mtimecmp=70000, PWMCMP2=307/4095 & Haptic HIGH
```

### examples/sensory_feedback_port.c
```text
=== FluxMesh Charge-Balanced TENS Sensory Feedback Verification ===
[PASS] Test 1: Sub-threshold contact (3.0 < 8.0) gated -> 0.00 mA
[PASS] Test 2: Biphasic pulse (+8.25 / 0 / -8.25 mA) -> Net DC Charge: 0.000000 uC
[PASS] Test 3: Over-pressure clamped to 15.0 mA & High-slip modulated to 50 Hz (20 ms)
[PASS] Test 4: DC Charge Drift Fuse (>2.0 uC) & NaN fault latched permanent 0.00 mA E-Stop
[PASS] Test 5 & 6: 16B Shadow CRC8 EMI corruption completed cathodic balance (0.000000 uC) -> 0.00 mA
[PASS] Test 7: Bridge freshness watchdog (> 30 ms stale) -> 0.00 mA & 0.000000 uC net charge
[PASS] Test 8: 2-MCU UART/SPI wire serializer verified (16B CRC8 0x9B, Seq 42->43)
```

### examples/test_gravity_slip.c Output (Nonlinear Physical Plant Gravity-Slip Sweep)
```text
=== Production Kernel (fluxmesh_slip_torque.h) + Nonlinear Plant Sweep ===
[PROD-KERNEL] mu=0.20 | k=   800 | PeakTrq=4.50Nm | Slip=  6.3mm | Crush=47.99/ 49.7mm -> [PASS (STABLE)]
[PROD-KERNEL] mu=0.20 | k=  5000 | PeakTrq=4.50Nm | Slip=  3.5mm | Crush=12.55/  8.0mm -> [WARN (CRUSHED)]
[PROD-KERNEL] mu=0.20 | k= 18000 | PeakTrq=4.50Nm | Slip=  3.5mm | Crush= 4.42/  2.2mm -> [WARN (CRUSHED)]
[PROD-KERNEL] mu=0.35 | k=   800 | PeakTrq=2.52Nm | Slip=  1.0mm | Crush=27.57/ 28.4mm -> [PASS (STABLE)]
[PROD-KERNEL] mu=0.35 | k=  5000 | PeakTrq=2.72Nm | Slip=  1.1mm | Crush= 7.57/  4.5mm -> [WARN (CRUSHED)]
[PROD-KERNEL] mu=0.35 | k= 18000 | PeakTrq=2.30Nm | Slip=  2.0mm | Crush= 2.00/  1.3mm -> [WARN (CRUSHED)]
[PROD-KERNEL] mu=0.55 | k=   800 | PeakTrq=0.45Nm | Slip=  0.0mm | Crush=14.06/ 18.1mm -> [PASS (STABLE)]
[PROD-KERNEL] mu=0.55 | k=  5000 | PeakTrq=0.45Nm | Slip=  0.0mm | Crush= 2.25/  3.0mm -> [PASS (STABLE)]
[PROD-KERNEL] mu=0.55 | k= 18000 | PeakTrq=0.45Nm | Slip=  0.0mm | Crush= 0.62/  1.0mm -> [PASS (STABLE)]
```

### 26_test_tens_blanking_loop.py Output (Closed-Loop 50 Hz TENS Blanking Sweep)
```text
=== Closed-Loop 50 Hz TENS Artifact -> Production Gated DSP Sweep ===
Blanking Hold-Off =  0 ms | False Grasp Ticks = 448/500 | Peak Spurious Torque = 3.13 Nm -> [FAIL (SELF-OSCILLATION)]
Blanking Hold-Off =  2 ms | False Grasp Ticks = 426/500 | Peak Spurious Torque = 0.84 Nm -> [FAIL (SELF-OSCILLATION)]
Blanking Hold-Off =  4 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  5 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  6 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  8 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
```

### examples/shadow_submcu_port.c Output (Galvanically Isolated Shadow-Path Sub-MCU)
```text
=== FluxMesh Shadow-Path Sub-MCU SIL Verification ===
[PASS] Scenario 1: UART 16B Framing (20 OK) & 10 Hz BLE Binary Telemetry (CRC8 0x03)
[PASS] Scenario 2: Mid-Pulse UVLO (3201 mV) completed -I balance (0.000000 uC) before HV cutoff
[PASS] Scenario 3: Battery Hysteresis Recovery (3774 mV >= 3450 mV) auto-restored HV & TENS
[PASS] Scenario 4: Isolation Link Watchdog (> 30 ms stale) -> 0.00 mA E-Stop
All Sub-MCU Shadow-Path SIL Verification Tests PASSED!
```

---

### `tools/generate_topo_rom.py`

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

### `tools/calib_capture.py`

Offline and real-time UART calibration tool converting a patient's 32-channel sEMG postures (Rest, Power Grasp, Pinch, Tripod) into a zero-overhead `const EmgCalibrationROM` C header:

```bash
# 1) Synthetic patient calibration & C intent-mapper self-test
python3 tools/calib_capture.py --self-test

# 2) Live 32-Ch UART patient fitting session -> static C ROM header
python3 tools/calib_capture.py --port /dev/ttyUSB0 --baud 921600 --out emg_patient_rom.h
```

See **[tools/README.md](tools/README.md)** and **[tools/verify_48ch.c](tools/verify_48ch.c)** for the 48-channel anatomical sensor map and inter-digit isolation details.

---

### Build & Verification

> **Warning:** Compile with `-O2` or `-O3`. **Never use `-ffast-math` or `-Ofast`**, as they violate IEEE-754 `NaN` semantics and strip branchless sensor fault guards (`v == v`).

```bash
# 1. End-to-End Prosthesis Simulation Demo
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/bionic_prosthesis_e2e_demo.c -lm -o e2e_demo && ./e2e_demo

# 2. Adversarial Fault-Injection & WCET Stress Suite
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending examples/safety_stress_test.c -lm -o stress_test && ./stress_test

# 3. Bare-Metal MCU Firmware Porting Template (Host SIL Verification)
gcc -O3 -std=c11 -Wall -Wextra -Iascending -Ibridge -Idescending -DHOST_SIL_TEST examples/prosthesis_mcu_port.c -lm -o prosth_sil && ./prosth_sil

# 4. sEMG Analog Front-End DSP Unit Test
gcc -O3 -std=c11 -Wall -Wextra -Iascending examples/test_emg_dsp.c -lm -o test_emg_dsp && ./test_emg_dsp

# 5. Actuator Drivetrain & I2t Thermal Protection Unit Test
gcc -O3 -std=c11 -Wall -Wextra -Idescending examples/test_actuator_driver.c -lm -o test_act && ./test_act

# 6. 5-Finger (48-Ch) Anatomical Hand Port (Host SIL Verification)
gcc -O3 -std=c11 -Wall -Wextra -I. -Iascending -Ibridge -Idescending -DHOST_SIL_TEST examples/multi_finger_hand_port.c -lm -o hand_sil && ./hand_sil

# 7. STM32H7 Bare-Metal BSP & Mock CMSIS Register Verification (requires bionic_hand_rom.h from step 4 above)
gcc -O3 -std=c11 -Wall -Wextra -Wno-pointer-to-int-cast -I. -Iexamples -Iascending -Ibridge -Idescending examples/test_stm32h7_bsp.c -lm -o test_stm32h7_bsp && ./test_stm32h7_bsp

# 8. Optional Patient-Specific sEMG ROM Build (requires emg_patient_rom.h from calib_capture.py)
arm-none-eabi-gcc -O3 -std=c11 -Wall -Werror -DUSE_PATIENT_EMG_ROM -I. -Iascending -Ibridge -Idescending -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -c examples/multi_finger_hand_port.c -o hand_patient_m7.o

# 9. RISC-V RV64GC Bare-Metal BSP & Mock CLINT/PLIC Verification (requires bionic_hand_rom.h)
gcc -O3 -std=c11 -Wall -Wextra -I. -Iexamples -Iascending -Ibridge -Idescending examples/test_riscv_bsp.c -lm -o test_riscv_bsp && ./test_riscv_bsp

# 10. [Optional Extension] Charge-Balanced Biphasic TENS Sensory Feedback Interlock
gcc -O3 -std=c11 -Wall -Wextra examples/sensory_feedback_port.c -lm -o tens_sil && ./tens_sil

# 11. Nonlinear Physical Plant & Gravity-Aligned Translational Slip Verification
gcc -O3 -std=c11 -Wall -Wextra -Idescending examples/test_gravity_slip.c -lm -o test_gravity_slip && ./test_gravity_slip

# 12. [Optional Extension] Galvanically Isolated Shadow-Path Sub-MCU Firmware (Host SIL Verification)
gcc -O2 -std=c11 -Wall -Wextra -Iexamples -DHOST_SIL_TEST examples/shadow_submcu_port.c -lm -o shadow_sil && ./shadow_sil

```



### Documentation & Hardware Integration

* **Mathematical Foundations ([`docs/DERIVATION.md`](docs/DERIVATION.md)):** Full algebraic derivations, numerical stability bounds, Padé [1/2] impulse gating, and 3D vector orthogonality proofs.
* **Recommended Hardware BOM ([`docs/HARDWARE_BOM.md`](docs/HARDWARE_BOM.md)):** Reference hardware architecture (STM32H7 / RISC-V MCU, 100:1 backdrivable planetary coreless DC actuators, Intan RHD2132 32-Ch sEMG AFE, 48-Ch 3D tactile sensors) and bare-metal porting checklist.



