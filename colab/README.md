# Google Colab Step-by-Step Verification Track

This directory contains **27 sequential notebook cells (`01_` through `27_`)** to reproduce all kernel simulations, analog front-end DSP tests, safety stress suites, actuator $I^2t$ thermal checks, MCU cross-compilations, 48-channel anatomical ROM verifications, STM32H7 & RISC-V bare-metal BSP register tests, end-to-end patient sEMG calibration ROM integration, the optional charge-balanced biphasic TENS neuro-feedback extension (`24_` & `27_`), nonlinear physical plant gravity-slip sweeps, and closed-loop TENS blanking interlock sweeps on a standard Google Colab CPU runtime.

## How to Run

1. **Select CPU Runtime:** Open a new Google Colab notebook (`Runtime > Change runtime type > CPU`). No GPU is required.
2. **Paste Cells in Order (`01_` → `27_`):** Copy each file into its own code cell and run them sequentially.
   * Cells `01_` through `05_`, `08_`, and `10_` emit the core C11 headers into `/content/` via `%%writefile`.
   * Cells `06_`, `07_`, `09_`, and `11_` through `27_` write the test harnesses, topology compiler, sensor layout, multi-finger hand port, STM32H7 bare-metal BSP (`18_` & `19_`), patient sEMG calibration tool (`20_` & `21_`), RISC-V RV64GC bare-metal BSP (`22_` & `23_`), the charge-balanced biphasic TENS sensory feedback engine & isolated sub-MCU port (`24_` & `27_`), the nonlinear physical plant gravity-slip benchmark (`25_`), and the closed-loop TENS blanking interlock sweep (`26_`), including commented-out `!gcc` / `!python3` commands at the bottom for instant execution.
3. **Flat Include Path Note:** Because every file is created directly inside `/content/`, GCC automatically resolves quoted `#include "..."` headers from the current directory (`/content/`) when uncommenting the build lines at the bottom of the verification cells.




## Sequential Cell Guide

### Stage 1: Core C11 Kernel Headers (`01_` – `05_`)
* **`01_fluxmesh_hybrid_test_core.py`** — Writes the Layer-1 32-channel sEMG spatial grid filter and apoptosis fault latch header.
* **`02_fluxmesh_emg_intent_mapper.py`** — Writes the division-free L1 muscle-synergy projector and dropout compensator header.
* **`03_fluxmesh_intent_bridge.py`** — Writes the 25-byte lock-free ping-pong double buffer with J1850 CRC8 verification.
* **`04_fluxmesh_3d_core.py`** — Writes the branchless 3D curved-surface tangent curl (`n × G`) rerouting solver.
* **`05_fluxmesh_slip_torque.py`** — Writes the `sqrt()`-free incipient slip detector and asymmetric ratchet torque controller.

### Stage 2: Closed-Loop Simulation & Adversarial Safety (`06_` – `07_`)
* **`06_bionic_prosthesis_e2e_demo.py`** — Writes and runs the 5-phase closed-loop simulation covering nominal grasp, slip reflex, sEMG fault compensation, voluntary Mode 0 release, and fail-safe cutoff.
* **`07_safety_stress_test.py`** — Writes and runs the 5-part fault-injection suite (EMI 1-bit CRC8 rejection, dual-domain cascading `NaN`s, rapid mode chattering, 100k-tick WCET benchmark, and patient gain guards).

### Stage 3: Analog Front-End DSP & Actuator Thermal Driver (`08_` – `12_`)
* **`08_fluxmesh_emg_dsp_frontend.py`** — Writes the `1 kHz` DF2T biquad DSP header (`60 Hz` notch, `30–450 Hz` bandpass, scaled MAV envelope, and `NaN`/rail guard).
* **`09_test_emg_dsp.py`** — Compiles and runs the 4-part sEMG front-end DSP verification (`test_emg_dsp.c`).
* **`10_fluxmesh_actuator_driver.py`** — Writes the division-free torque-to-current/PWM mapper with slew-rate limiter and $I^2t$ coil burnout derating.
* **`11_test_actuator_driver.py`** — Compiles and runs the 4-part actuator slew-rate, $I^2t$ stall derating, and Back-EMF PWM test (`test_actuator_driver.c`).
* **`12_prosthesis_mcu_port.py`** — Writes the full-stack zero-RTOS MCU firmware template and runs host SIL verification as well as ARM Cortex-M7 / RISC-V footprint checks (`~13 KB`).

### Stage 4: Offline 3D Topology Compiler & 48-Ch Hand Check (`13_` – `17_`)
* **`13_generate_topo_rom.py`** — Writes the dependency-free Python 3D topology compiler (`CSV`/`URDF` to static `const` C ROM).
* **`14_bionic_hand_5finger_48ch.py`** — Writes the 48-channel anatomical 5-finger sensor coordinate and surface normal table (`CSV`).
* **`15_compile_48ch_rom.py`** — Compiles the 48-channel CSV with `--cutoff 12.0` inter-digit isolation into a static C ROM header.
* **`16_verify_48ch.py`** — Compiles and runs the 48-channel C kernel orthogonality verification (`MaxTangentOrthoErr`).
* **`17_multi_finger_hand_port.py`** — Writes and runs the full-stack 5-finger (48-Ch) anatomical prosthesis port (`multi_finger_hand_port.c`) with Delayed Thumbing, 50 ms non-blocking haptics, and ARM/RISC-V 5-axis size checks (`~24.3 KB`).

### Stage 5: Reference Bare-Metal BSPs & Patient ROM Toolchain (`18_` – `23_`)
* **`18_stm32h7_bsp_port.py`** — Writes the reference STM32H743/H750 bare-metal Board Support Package (`stm32h7_bsp_port.c`) configuring Cortex-M7 FPU Flush-to-Zero (`FZ`/`DN`), 29.3 kHz 5-axis PWM (`TIM1`/`TIM8`), 1 kHz priority-0 timer (`TIM2`), and dual D2-SRAM circular DMAs (`SPI1`/`SPI2`) with L1 `DCache` invalidation.
* **`19_test_stm32h7_bsp.py`** — Writes and runs the 5-part mock CMSIS hardware register, DMA double-buffer handoff, and 1 kHz ISR verification harness (`test_stm32h7_bsp.c`).
* **`20_calib_capture.py`** — Writes and self-tests the 32-channel patient sEMG calibration ROM compiler (`calib_capture.py`), generating a static `const EmgCalibrationROM` header and verifying Mode 0–3 decoding with electrode fault tolerance.
* **`21_verify_patient_rom_e2e.py`** — Runs an end-to-end verification compiling a simulated patient's 32-Ch sEMG CSV into `emg_patient_rom.h` and executing the 5-finger hand port with `-DUSE_PATIENT_EMG_ROM`.
* **`22_riscv_bsp_port.py`** — Writes the reference RISC-V RV64GC bare-metal Board Support Package (`riscv_bsp_port.c`) configuring FPU activation (`mstatus.FS`), 12-bit 5-axis PWM (`PWM0`/`PWM1`), drift-free 1 kHz CLINT timer (`mtimecmp`), and PLIC DMA routing with `fence iorw, iorw` (`~26.6 KB`).
* **`23_test_riscv_bsp.py`** — Writes and runs the 5-part mock MMIO register, PLIC handshake, and 1 kHz CLINT timer verification harness (`test_riscv_bsp.c`).

### Stage 6: Bidirectional Neuroprosthesis & Nonlinear Physics Validation (`24_` – `27_`)
* **`24_sensory_feedback_port.py`** — Writes and runs the standalone charge-balanced biphasic TENS sensory feedback safety interlock (`sensory_feedback_port.c`), verifying symmetric `+I / 0 / -I` waveform balance (`0.000000 uC` net DC charge), 15.0 mA / 50 Hz clamping, sEMG crosstalk blanking flags, `> 2.0 uC` charge-drift / `NaN` lockout, and 30 ms sequence freshness watchdog.
* **`25_test_gravity_slip.py`** — Writes and runs the 9-case closed-loop nonlinear physical plant sweep (`test_gravity_slip.c`) modeling planetary gear backlash, Stribeck/Coulomb stiction, and Kelvin-Voigt viscoelastic object deformation under dynamic walking perturbations.
* **`26_test_tens_blanking_loop.py`** — Writes and runs the closed-loop 50 Hz TENS stimulation artifact leakage sweep (`test_tens_blanking_loop.c`), directly verifying `fluxmesh_emg_dsp_step_gated()` hold-off windows (`0`–`8 ms`) against tissue-electrode capacitive discharge tails (`tau = 2.5 ms`).
* **`27_shadow_submcu_port.py`** — Writes and runs the galvanically isolated Shadow-Path Sub-MCU firmware template (`shadow_submcu_port.c`), verifying 16-byte UART stream framing, 10 Hz BLE binary telemetry (`int16_t` nanocoulomb charge), mid-pulse battery UVLO (`3.30 V` / `3.45 V` hysteresis) cathodic completion, and 30 ms link watchdog cutoff.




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

### `09_test_emg_dsp.py` Output

```text
=== FluxMesh sEMG Analog Front-End DSP Verification ===

[PASS] Test 1: 60 Hz Powerline Hum (500 uV) suppressed -> Output: 0.0070 (Target < 0.25)
[PASS] Test 2: DC Offset + 5 Hz Motion Artifact suppressed -> Output: 0.2065 (Target < 0.50)
[PASS] Test 3: 1000 uV MVC Burst (with 60Hz+DC noise) -> Scaled Envelope: 12.97 (Optimal 10..16)
[PASS] Test 4: NaN/Rail fault isolated (-99.0f) & IIR state recovered cleanly -> 0.0812
[PASS] Test 5: 50 Hz TENS Artifact Blanking Interlock -> Unblanked: 448/500 (3.13 Nm) vs Gated (5 ms): 0/500 (0.00 Nm)
```

### `11_test_actuator_driver.py` Output

```text
=== FluxMesh Actuator Driver & I2t Thermal Protection Verification ===

[PASS] Test 1: Slew-rate limiter clamped step jump -> Tick 1 Current: 0.50 A (Req: 3.75 A)
[PASS] Test 2: I2t Thermal Derating active at 1.5s stall -> Throttled Current: 1.55 A (Energy: 14.91 J)
[PASS] Test 3: Back-EMF Feed-Forward (9.60 V -> 3276/4095 PWM) & Upper Saturation Clamped (4095)
[PASS] Test 4: NaN immediate E-Stop (0.00 A) & Negative torque ramp-down verified
```
### `12_prosthesis_mcu_port.py` Output (SIL & Cross-Compile Size)

```text
[SIL PASS] Torque: 2.66 Nm | Current: 2.22 A | PWM: 1361/4095 | Derated: 0
```

```text
   text	   data	    bss	    dec	    hex	filename
   9780	      0	   3504	  13284	   33e4	prosth_m7.o
   text	   data	    bss	    dec	    hex	filename
  10104	      0	   3509	  13613	   352d	prosth_rv64.o
```

### `15_` & `16_` Output (48-Ch ROM Compilation & Orthogonality Check)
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
### `17_multi_finger_hand_port.py` Output (5-Finger 48-Ch SIL & Size)

```text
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

### `19_test_stm32h7_bsp.py` Output (STM32H7 Bare-Metal BSP Verification)

```text
=== STM32H7 Bare-Metal BSP Verification Suite ===

[PASS] Test 1: Cortex-M7 FPU enabled with FZ=1 (Subnormal stall guard) & DN=1
[PASS] Test 2: TIM1/TIM8 12-bit PWM (ARR=4095) & TIM2 1 kHz ISR (Priority 0) armed
[PASS] Test 3: Dual DMAMUX (SPI1=37, SPI2=39) & Double-Buffer DMA Streams active
[PASS] Test 4: DMA ISRs invalidated DCache & copied 32-Ch EMG + 48-Ch Tactile buffers
[PASS] Test 5: TIM2 1 kHz ISR drove TIM1->CCR2=307/4095 & Haptic Pin HIGH
```

### `20_calib_capture.py` Output (Patient sEMG Calibration Self-Test)

```text
[SELF-TEST] Simulating 32-Ch Patient sEMG Calibration & C Kernel Verification...
[SUCCESS] Generated '/tmp/tmpqao5ttaw/test_patient_rom.h' (const EmgCalibrationROM patient_emg_rom_table).
[C-VERIFY] Rest->Mode0 | Fist->Mode1 | Pinch(31/32ch)->Mode2 | Tripod->Mode3
[SELF-TEST] PASSED: Patient sEMG ROM compiled and verified against C intent mapper.
```

### `21_verify_patient_rom_e2e.py` Output (End-to-End Patient ROM -> 5-Finger Hand Port)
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

### `22_` & `23_` Output (RISC-V RV64GC BSP Footprint & Register Verification)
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

### `24_sensory_feedback_port.py` Output (Charge-Balanced TENS Interlock)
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

### `25_test_gravity_slip.py` Output (Nonlinear Physical Plant Gravity-Slip Sweep)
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

### `26_test_tens_blanking_loop.py` Output (Closed-Loop 50 Hz TENS Blanking Sweep)
```text
=== Closed-Loop 50 Hz TENS Artifact -> Production Gated DSP Sweep ===
Blanking Hold-Off =  0 ms | False Grasp Ticks = 448/500 | Peak Spurious Torque = 3.13 Nm -> [FAIL (SELF-OSCILLATION)]
Blanking Hold-Off =  2 ms | False Grasp Ticks = 426/500 | Peak Spurious Torque = 0.84 Nm -> [FAIL (SELF-OSCILLATION)]
Blanking Hold-Off =  4 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  5 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  6 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
Blanking Hold-Off =  8 ms | False Grasp Ticks =   0/500 | Peak Spurious Torque = 0.00 Nm -> [PASS (IMMUNE)]
```

### `27_shadow_submcu_port.py` Output (Galvanically Isolated Shadow-Path Sub-MCU)
```text
=== FluxMesh Shadow-Path Sub-MCU SIL Verification ===
[PASS] Scenario 1: UART 16B Framing (20 OK) & 10 Hz BLE Binary Telemetry (CRC8 0x03)
[PASS] Scenario 2: Mid-Pulse UVLO (3201 mV) completed -I balance (0.000000 uC) before HV cutoff
[PASS] Scenario 3: Battery Hysteresis Recovery (3774 mV >= 3450 mV) auto-restored HV & TENS
[PASS] Scenario 4: Isolation Link Watchdog (> 30 ms stale) -> 0.00 mA E-Stop
All Sub-MCU Shadow-Path SIL Verification Tests PASSED!
```
