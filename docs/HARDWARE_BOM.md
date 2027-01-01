# Recommended Hardware Specifications (BOM & Architecture Guide)

> **Design Philosophy (Hardware-Agnostic by Design):**  
> **`fluxmesh-bionic-prosthesis-kernel`** is intentionally written in pure, zero-dependency C11 with offline-compiled ROM tables (`generate_topo_rom.py`) so that it is **not locked to any specific silicon vendor, RTOS, sensor brand, or motor driver**. You can deploy this kernel on any microcontroller or robotic hand topology.  
>  
> However, when designing a physical bionic prosthesis from scratch, pairing the kernel with the **reference hardware architecture below** maximizes real-time determinism, backdrivable mechanical compliance, and thermal safety.

---

## 1. System Bill of Materials (BOM) Overview

| Subsystem | Recommended Component | Key Specifications | Kernel Alignment |
| :--- | :--- | :--- | :--- |
| **Main MCU** | **STM32H743 / STM32H750**<br>*(Alt: STM32U5 / RISC-V RV64GC)* | ARM Cortex-M7 @ 480 MHz, Hardware DP-FPU (`fpv5-d16`), Multi-channel DMA, 12-bit PWM Timers | Matches `-mcpu=cortex-m7 -mfpu=fpv5-d16`; executes 1 kHz loop in **~1.13 µs** (16-Ch) / **~3.5–4.5 µs** (48-Ch 5-finger, < 0.5% CPU load) |
| **Actuator (×5)** | **Maxon DCX 14 L / 16 S**<br>*(or Faulhaber 1524T012SR)* | 12V Coreless Brushed DC, $K_t \approx 0.015\text{ Nm/A}$, $R \approx 1.8\ \Omega$, $I_{\text{cont}} \approx 1.5\text{–}1.8\text{ A}$ | Directly matches default `ActuatorDrivetrainROM` constants and $I^2t$ thermal model |
| **Gearbox (×5)** | **Planetary Gearhead (100:1)** | 3-stage planetary reduction (64:1 – 128:1), ~80% efficiency, **Backdrivable** | Preserves mechanical compliance and 1 ms incipient slip reflex response |
| **Motor Driver (×5)** | **TI DRV8876** *(Brushed)*<br>*(or TI DRV8316 for BLDC)* | Integrated H-Bridge, current mirror feedback, cycle-by-cycle current limiting | Compatible with 12-bit PWM (`0..4095`) and `max_di_per_tick` slew-rate control |
| **32-Ch sEMG AFE** | **Intan RHD2132**<br>*(Alt: 4× TI ADS1299)* | 32-Ch low-noise biopotential amplifier, 16-bit ADC, 1 kHz/ch sampling, SPI DMA | Feeds `±5000 uV` raw AC samples directly into `fluxmesh_emg_dsp_frontend.h` |
| **sEMG Electrodes** | **Medical Titanium / Gold-Plated Dry Domes (×32)** | Gel-free dry contact, sweat-resistant, high SNR | Supported by 60 Hz notch, 30–450 Hz BPF, and `alive_comp` dropout compensation |
| **48-Ch 3D Tactile** | **3-Axis Magnetic Soft Tactile Array**<br>*(e.g., XELA uSkin / MLX90393 nodes)* | 48 nodes (Thumb: 8-Ch, Digits 1–4: 10-Ch each), 1 kHz scan rate | Maps directly to `bionic_hand_5finger_48ch.csv` and 3D tangent curl ($\vec{n} \times \vec{G}$) |
| **Haptic Actuator** | **Coin LRA / ERM Vibration Motor** | 3.3V driven via MOSFET/GPIO, fast spin-up (< 15 ms) | Triggered by non-blocking 50 ms contact pulse (`HAND_HAPTIC_PULSE_MS`) |
| **Power Supply** | **3S LiPo / Li-Ion Battery Pack** | 11.1V nominal (12.6V max), 1,500–2,200 mAh (~90–120 g) | Matches `v_bus = 12.0f`; supports 16–20+ hrs operation via `__WFI()` sleep gating |
| **TENS Neuro-Feedback** *(Optional Shadow Path)* | **Isolated Sub-MCU + Biphasic Current Source** | Optical/digital isolation, $\le 2.0\ \mu\text{C}$ DC fuse, 1-bit GPIO blanking sync line | Connects via 16B CRC8 Shadow Bridge (`sensory_feedback_port.c`) and triggers `5 ms` `fluxmesh_emg_dsp_step_gated()` hold |

---

## 2. Detailed Engineering Rationale

### 2.1 Microcontroller (MCU) Selection
* **Hardware Double-Precision FPU (DP-FPU):** Layer-2 3D spatial routing (`fluxmesh_3d_core.h`) computes surface tangent cross-products ($\vec{n} \times \vec{G}$) in `double` (`FP64`) precision to keep `MaxTangentOrthoErr` at `2.78e-17`. Using an MCU with native `FP64` hardware support (such as **STM32H7** or **RISC-V RV64GC**) prevents software floating-point emulation overhead.
* **Zero-RTOS Low-Power Execution:** Because the entire 5-finger kernel requires only **~24.3 KB** (Flash + Static SRAM) and finishes within **~3.5–4.5 µs** per 1 ms tick, the CPU spends **>99.5%** of each cycle halted in `PROSTH_WFI_SLEEP()`, drastically reducing standby power and thermal dissipation inside the prosthetic socket.

### 2.2 Actuator & Gearbox Selection (Backdrivable vs. Non-Backdrivable)
* **Why Coreless DC + Planetary Gearhead (100:1):**
  * **Low Rotor Inertia:** Coreless motors lack an iron core, enabling instantaneous torque modulation within the **1 ms (1 kHz)** incipient slip reflex window.
  * **Mechanical Backdrivability:** Unlike non-backdrivable worm gears (which introduce backlash and rigid shock loads), a ~100:1 planetary gearhead absorbs external impacts without stripping gear teeth and allows the asymmetric ratchet controller (`fluxmesh_slip_torque.h`) to regulate delicate grip forces (`Mode 2` Precision Pinch) smoothly.

### 2.3 Biosignal & Tactile Sensor Integration
* **Ascending 32-Ch sEMG (`Intan RHD2132`):** A single-chip 32-channel digital electrophysiology interface minimizes PCB footprint inside the forearm socket. Configuring SPI with circular DMA transfers 32 channels every 1 ms directly into `g_emg_ping` / `g_emg_pong` with zero CPU intervention.
* **Descending 48-Ch 3D Tactile Array:**
  * **Primary Option (3-Axis Force Sensors):** Directly measures normal pressure ($F_z$) and tangential shear ($F_x, F_y$) across the curved fingertip shells.
  * **Cost-Effective Alternative (1-Axis Pressure Array):** Even if 1D piezoresistive/capacitive taxels are used, `fluxmesh_3d_core.h` reconstructs tangential slip flow vectors mathematically via the cross-product of spatial pressure gradients and precompiled 3D surface normals ($\vec{n} \times \vec{G}$).

---

## 3. Hardware Porting Checklist (`board_hardware_init()`)

When deploying `examples/multi_finger_hand_port.c` onto target silicon:

1. **Enable FPU & Flush-to-Zero (FTZ):** Set the `FZ` bit in the ARM `FPSCR` register during startup to prevent subnormal floating-point stalls during silent sEMG periods.
2. **Initialize Drivetrain ROM (`g_act_rom[0..4]`):** Call `fluxmesh_actuator_rom_init()` for all 5 digits using exact datasheet values ($K_t$, gear ratio, winding resistance $R$, $K_e$, $V_{\text{bus}}$, and thermal capacity $J$).
3. **Configure Hardware Timers & DMA:**
   * **TIM1 (5-Ch PWM):** Configure center-aligned PWM (`ARR = 4095`) and write `g_cmd_pwm_ticks[d]` to `TIM1->CCR[d]`.
   * **TIM2 (1 kHz Hard Real-Time ISR):** Trigger `prosth_1khz_timer_isr()` at the highest NVIC interrupt priority (`Priority 0`).
   * **SPI/ADC Circular DMA:** Trigger `prosth_emg_dma_isr()` and `prosth_tact_dma_isr()` at `Priority 1` upon half/full transfer completion.
