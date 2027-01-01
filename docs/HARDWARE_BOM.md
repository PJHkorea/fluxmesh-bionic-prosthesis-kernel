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

## 1.2 Tier 2: Low-Cost Maker & Prototyping BOM (~$150–$200 Target)

Because **`fluxmesh-bionic-prosthesis-kernel`** embeds software-level signal conditioning (60 Hz notch, 30–450 Hz BPF), mathematical 3D tangential slip reconstruction ($\vec{n} \times \vec{G}$), and multi-channel dropout compensation (`alive_comp`) directly in C11, the entire system can be built at **~10% of the clinical BOM cost** without modifying kernel source files—only updating ROM parameters.

| Subsystem | Low-Cost Alternative | Key Specifications | Kernel Alignment & Trade-Offs |
| :--- | :--- | :--- | :--- |
| **Main MCU** | **STM32G431 / STM32F411**<br>*(or Raspberry Pi RP2350)* | ARM Cortex-M4F / M33 @ 150–170 MHz, Single-Precision FPU, SPI/ADC DMA | **100% Compatible.** Soft-FP64 in Layer 2 takes ~150–200 µs (< 20% of 1 kHz budget) due to `sqrt()`-free math |
| **Actuator & Gearbox (×5)** | **12 mm Coreless Planetary DC Gearmotor** *(e.g., N20 / 1215 Planetary)* | 6V–12V Coreless DC + 3-stage metal planetary gearhead (100:1 – 150:1) | Update $K_t$, $R$, and gear ratio in `fluxmesh_actuator_rom_init()`; higher backlash absorbed by ratchet hysteresis |
| **Motor Driver (×5)** | **3× TI DRV8833** *(Dual H-Bridge)*<br>*(or TB6612FNG)* | Dual brushed DC driver per IC, 1.5 A continuous per channel, low $R_{\text{DS(on)}}$ | Driven directly by 12-bit PWM (`0..4095`); $I^2t$ thermal model protects low-cost windings from stall burnout |
| **sEMG AFE (16–32 Ch)** | **4× TI ADS1299** *(or INA333 Inst-Amp + 74HC4067 MUX -> MCU ADC)* | 24-bit biopotential ADC or 1000× analog gain stage + 1 kHz multiplexed ADC | Kernel's built-in 60 Hz notch + 30–450 Hz BPF suppresses raw analog hum without expensive AFE ASICs |
| **sEMG Electrodes** | **ENIG Gold-Plated FPCB Pads**<br>*(or Stainless Steel Snap Buttons)* | Integrated directly onto inner socket flex-PCB, zero recurring consumable cost | Electrode impedance drift and occasional dropouts automatically compensated via `alive_comp` (up to 2.0×) |
| **48-Ch Tactile Array** | **1D Piezoresistive (Velostat / FSR) Matrix + 3× 74HC4067 MUX** | 48 single-axis pressure taxels scanned at 1 kHz via 16-ch analog multiplexers | **Key Architectural Advantage:** Layer 2 computes $\vec{n} \times \vec{G}$ from 1D pressure gradients to synthesize 3D slip vectors |
| **Power Supply** | **2S / 3S 18650 Li-Ion Pack (×2–3 cells)** | 7.4V–11.1V nominal, 2,500 mAh, standard BMS protection board | Set `v_bus` in `ActuatorDrivetrainROM` to match pack voltage (`7.4f` or `11.1f`) |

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

---

---

## 4. Tier 2 Analog MUX Scanning & Pinout Guide (STM32G4 Reference)

When deploying the low-cost **Tier 2 BOM** (`STM32G431 / G474` + `5× 74HC4067` 16-ch analog multiplexers + 1D Velostat tactile matrix), all 80 analog channels (`32-Ch sEMG` + `48-Ch Tactile`) are scanned deterministically within each `1 ms` control period without CPU polling overhead.

### 4.1 Parallel MUX Topology & 16 kHz Hardware-Triggered Scan Timing

By wiring the 4-bit address lines (`S0–S3`) of all five `74HC4067` multiplexers to a shared GPIO port, one address transition simultaneously routes **5 parallel analog channels** (`2 sEMG` + `3 Tactile`) into dual hardware ADCs (`ADC1` & `ADC2`):

* **Parallel ADC Routing:**
  * `MUX_EMG_0` (Ch 0..15) $\rightarrow$ `ADC1_IN1` (`PA0`)
  * `MUX_EMG_1` (Ch 16..31) $\rightarrow$ `ADC1_IN2` (`PA1`)
  * `MUX_TACT_0` (Thumb + Index, 16-Ch) $\rightarrow$ `ADC2_IN1` (`PA4`)
  * `MUX_TACT_1` (Middle + Ring, 16-Ch) $\rightarrow$ `ADC2_IN2` (`PA5`)
  * `MUX_TACT_2` (Pinky + Palm, 16-Ch) $\rightarrow$ `ADC2_IN3` (`PA6`)

* **1 kHz (`1,000 µs`) Frame Timing & RC Settling Guard:**
  * **Step 0–15 (`16 kHz` `TIM6` Trigger, `62.5 µs` per step):** `TIM6` advances `S0–S3` (`0..15`) via a single-cycle `GPIOC->ODR` write. A hardware timer delay (`15–20 µs`) allows the multiplexer $R_{\text{on}}$ (~$70\ \Omega$) and Velostat divider ($10\text{ k}\Omega$) to settle before triggering simultaneous `ADC1 + ADC2` DMA conversion (`~2.5 µs`), eliminating inter-channel crosstalk.
  * **Frame Ready (`~955 µs`):** All 80 channels complete DMA transfer and flip the ping-pong bank pointer prior to the `1,000 µs` boundary.
  * **Control Execution (`1,000 µs` `TIM2` Priority 0 ISR):** Executes the full 5-finger `fluxmesh` pipeline (`~150–200 µs` on Cortex-M4F) and halts in `__WFI()` sleep for the remaining ~80% of the cycle.

### 4.2 Reference Pinout Map (`STM32G431 / G474`)

| Functional Group | STM32G4 Pin(s) | Target Hardware | Configuration Notes |
| :--- | :--- | :--- | :--- |
| **Shared MUX Address** | `PC0, PC1, PC2, PC3` | All `74HC4067` `S0–S3` | Contiguous lower 4 bits for atomic 1-clock switching |
| **MUX Global Enable** | `PC4` | All `74HC4067` `/EN` | Held `HIGH` during boot to block startup transients |
| **sEMG Analog Inputs** | `PA0`, `PA1` | `MUX_EMG_0/1` (`Z`) | Biased at `1.65 V` ($V_{\text{ref}}/2$) after `INA333` (`Gain = 1000×`) |
| **Tactile Analog Inputs** | `PA4`, `PA5`, `PA6` | `MUX_TACT_0/1/2` (`Z`) | Voltage divider with $10\text{ k}\Omega$ pull-down on `3.3 V` `VDDA` |
| **5-Digit Motor PWM** | `PA8..PA11`, `PB13` | `DRV8833` PWM Inputs | Center-aligned `20 kHz` PWM, `ARR = 4095` |
| **Motor Direction** | `PB0..PB4` | `DRV8833` Phase/Dir | Enables active release (`Mode 0`) and backdrive control |
| **Contact Haptics** | `PB5` (GPIO Out) | Coin LRA/ERM MOSFET | Include `1N4148` flyback diode across motor terminals |
| **TENS Blanking Sync** | `PB6` (EXTI / In) | Shadow Sub-MCU Sync | Drives `blanking_active` in `fluxmesh_emg_dsp_step_gated()` |

### 4.3 Division-Free 12-Bit ADC Scaling Constants

For `12-bit` ADC readings (`0..4095` at `3.3 V`) with a `1.65 V` mid-rail reference (`2048` counts) and `1000×` sEMG front-end gain, raw samples are converted into microvolts without runtime division:

$$
\mathtt{raw\_uv} = (\mathtt{adc\_val} - 2048.0\mathtt{f}) \times 0.80566\mathtt{f}
$$


For 1D Velostat taxels, subtracting the unloaded resting ADC baseline (`adc_idle`) yields a scalar pressure input that Layer 2 (`fluxmesh_3d_core.h`) automatically transforms into 3D tangential slip vectors via $\vec{n} \times \vec{G}$ .
