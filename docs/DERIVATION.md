# Mathematical Derivation & Numerical Stability Analysis

This document details the mathematical foundations behind the **FluxMesh Bionic Prosthesis Kernel** (`fluxmesh_emg_intent_mapper.h`, `fluxmesh_intent_bridge.h`, `fluxmesh_3d_core.h`, and `fluxmesh_slip_torque.h`), explaining how multi-channel neuromuscular intent projection, lock-free domain isolation, partial differential equations (PDEs), and transcendental functions are reduced into deterministic, branchless scalar arithmetic.


---

## 1. Layer 1: Scalar Joseph Form & Padé [1/2] Energy Gating

### 1.1 Scalar Joseph Form Covariance Guard
In standard Kalman filtering, the simplified covariance update $P_{k|k} = (I - K_k H) P_{k|k-1}$ is vulnerable to floating-point rounding errors in 32-bit `float` hardware, which can cause $P_{k|k}$ to flip negative and diverge.

To guarantee positive-definiteness ($P > 0$) indefinitely without matrix operations, we retain the full **Joseph Stabilized Form** with scalar observation ($H = 1$, $R = 1.0$) and zeroed cross-covariance ($p_{01} = 0$):

$$K = \frac{p_{00}}{p_{00} + 1.0}$$

$$p_{00}^{\text{new}} = (1 - K)^2 p_{00} + K^2$$

Because every term is squared, $p_{00}^{\text{new}} \ge 0$ holds unconditionally under IEEE-754 arithmetic, isolating numerical rounding errors to second-order $O(\epsilon^2)$.

### 1.2 Padé [1/2] Rational Approximant for Impulse Suppression
To crush high-energy electrical burst noise without invoking heavy `exp()` instructions or triggering FPU subnormal stalls, we approximate the Gaussian bandpass gate $f(E) = \frac{E}{2} e^{-E^2 / 12}$ using a **Padé [1/2] rational function**:

$$E = 0.01 \cdot (\text{raw\textunderscore in})^2$$

$$\text{gate}(E) = \frac{E}{2} \cdot \frac{1}{1 + \frac{E^2}{12}} = \frac{6E}{12 + E^2}$$


* **Low-to-Nominal Signal ($E \in [0.01, 1.0]$):** Matches the exact exponential curve within **$< 0.3\%$** error.
* **Peak Sensitivity ($E = \sqrt{12} \approx 3.464$):** Achieves maximum gain response ($\frac{\sqrt{3}}{2} \approx 0.866$).
* **Burst Noise Surge ($E \to \infty$):** Decays smoothly at $O(1/E)$, attenuating extreme impulse spikes by $> 99\%$ using only 3 multiplications, 1 addition, and 1 division.

---

## 2. Layer 2: 3D Curved Surface Tangent Curl Rerouting

### 2.1 Discrete 3D Spatial Gradient ($\vec{G}$)
For a non-planar sensor mesh with pre-computed unit direction vectors $\vec{u}\_k = (u_{x,k}, u_{y,k}, u_{z,k})$ and inverse-square distance weights $w_k = 1 / d_k^2$ stored in ROM, the local 3D spatial gradient is accumulated across $K = 6$ fixed neighbors:

$$
\vec{G} = \sum_{k=0}^{5} m_k \cdot w_k \cdot S_k \cdot \vec{u}_k
$$

where $m_k \in \{0, 1\}$ is a branchless bitmask that zeroes out out-of-bounds indices (`0xFFFF`) and isolated dead cells (`-99.0f`).

### 2.2 Singularity-Free Tangent Cross-Product Curl ($\vec{n} \times \vec{G}$)
To route signal flow around dead tactile cells along a curved 3D surface without solving PDEs, we take the cross product between the local surface unit normal $\vec{n} = (n_x, n_y, n_z)$ and the 3D gradient $\vec{G}$, scaled by an inverse-quadratic denominator to prevent divide-by-zero singularities:

$$\text{depth} = G_x^2 + G_y^2 + G_z^2, \quad \text{scale} = \frac{1.0}{1.0 + \text{depth}}$$

$$\vec{V}_{\text{curl}} = (\vec{n} \times \vec{G}) \cdot \text{scale} = \begin{bmatrix} n_y G_z - n_z G_y \\ n_z G_x - n_x G_z \\ n_x G_y - n_y G_x \end{bmatrix} \cdot \text{scale}$$

**Orthogonality Proof:** By vector identity, the dot product with the surface normal is strictly zero:

$$\vec{n} \cdot \vec{V}_{\text{curl}} = \vec{n} \cdot (\vec{n} \times \vec{G}) \cdot \text{scale} = 0$$

This guarantees that rerouted signal vectors remain strictly confined to the 3D tangent plane of the robotic link (`OrthoErr` $\approx 10^{-34}$ in FP64).

---

## 3. Layer 3: Dual-Mode Incipient Slip & Asymmetric Ratchet

To prevent blind spots across different physical slip regimes without invoking `sqrt()` or `acos()`, the controller evaluates two orthogonal, square-root-free slip metrics in a single $O(1)$ pass: **rotational moment curl** (for eccentric/twisting slip) and **net translational shear** (for uniform gravity-aligned downward slip).

### 3.1 Rotational Moment & Translational Shear Summation
On symmetric geometries under twisting loads, direct vector summation cancels out ($\sum \vec{V}_i \to \vec{0}$), whereas under pure vertical gravity slip, all tangent vectors align downward ($-\hat{z}$), leaving rotational angular spin near zero ($\sin^2\theta \to 0$). Therefore, both aggregates are computed simultaneously across active sensors ( $a_i = \mathbb{I}(\neg\text{isolated}_i)$ ) :

$$\vec{M}_t = \sum_{i=0}^{N-1} a_i \cdot (\vec{r}_i \times \vec{V}_{\text{curl}, i}), \qquad \vec{T}_t = \sum_{i=0}^{N-1} a_i \cdot \vec{V}_{\text{curl}, i}$$

### 3.2 Square-Root-Free Spin, Surge & Anti-Crush Hysteresis
1. **Rotational Slip Metric ($S_{\text{rot}}$):** Combines the squared sine of inter-tick moment rotation with normalized moment energy surge:

$$
\sin^2\theta = \frac{\|\vec{M}_{t-1} \times \vec{M}_t\|^2}{\|\vec{M}_{t-1}\|^2 \|\vec{M}_t\|^2 + \epsilon}, \quad \text{surge} = \max\left(0, \frac{\|\vec{M}_t\|^2 - \|\vec{M}_{t-1}\|^2}{\|\vec{M}_{t-1}\|^2 + \delta}\right)
$$

$$
S_{\text{rot}} = \mathbb{I}_{\text{topo\textunderscore stable}} \cdot \mathbb{I}(\|\vec{M}_t\|^2 \ge M_{\min}^2) \cdot \left(\sin^2\theta + 0.25 \cdot \text{surge}\right)
$$

2. **Translational Slip Metric ($S_{\text{trans}}$) with Deceleration Cutoff:** To arrest vertical gravity creep while preventing over-crushing deformable objects once slip deceleration begins, translational boost is gated by a branchless hysteresis check ($\|\vec{T}_t\|^2 \ge 0.99 \|\vec{T}\_{t-1}\|^2$):

$$
\mathbb{I}_{\text{trans}} = \mathbb{I}_{\text{topo\textunderscore stable}} \cdot \mathbb{I}(\|\vec{T}_t\|^2 > \theta_{\text{trans}}^2) \cdot \mathbb{I}(\|\vec{T}_t\|^2 \ge 0.99 \|\vec{T}_{t-1}\|^2)
$$

$$
S_{\text{trans}} = \mathbb{I}_{\text{trans}} \cdot k_{\text{scale}} \left(\|\vec{T}_t\|^2 - \theta_{\text{trans}}^2\right)
$$

3. **Unified Slip Telemetry & Asymmetric Ratchet Stability:**

$$\text{SlipScore}_t = S_{\text{rot}} + S_{\text{trans}}$$

$$
\tau_{\text{boost}, t} = \begin{cases} \min\big(\tau_{\max} - \tau_{\text{base}},\, \tau_{\text{boost}, t-1} + g_{\text{grip}} \cdot \Delta S_{\text{excess}}\big) & \text{if slipping} \\ \gamma_{\text{decay}} \cdot \tau_{\text{boost}, t-1} & \text{otherwise} \end{cases}
$$

where $\gamma_{\text{decay}} \in [0, 0.9999]$ is strictly bounded below unity to guarantee bounded-input bounded-output (BIBO) exponential decay during hold phases.


---

## 4. Ascending sEMG Synergy Projection & Bridge Integrity

### 4.1 Division-Free L1 Muscle Synergy Projection (`fluxmesh_emg_intent_mapper.h`)

To decode multi-channel neuromuscular intent in deterministic $O(1)$ time without runtime division or external ML solvers, per-channel rest baselines ($b_i$) and inverse MVC spans ( $\alpha_i = 1 / (\text{MVC}_i - b_i)$ ) are precomputed in ROM. At runtime, each surviving electrode ($i \in \mathcal{A}$, where $v_i = v_i$ and $v_i > -90.0$) is normalized and clamped to $[0, 1.5]$:

$$\hat{e}_i = \mathbb{I}(i \in \mathcal{A}) \cdot \text{clamp}\Big((|v_i| - b_i)\alpha_i,\, 0.0,\, 1.5\Big)$$

For each active grasp mode $m \in \{1, 2, 3\}$ with L1-normalized synergy weights ($\sum_{i=0}^{31} w_{m,i} = 1.0$), the compensated activation score is:

$$S_m = \min\!\left(\frac{32}{|\mathcal{A}|},\, 2.0\right) \sum_{i=0}^{31} w_{m,i} \, \hat{e}_i$$

where $|\mathcal{A}|$ is the surviving electrode count. If $|\mathcal{A}| < 8$ or $\max_m S_m \le \theta_{\text{dead}}$, the output defaults to Mode 0 (Rest/Open) with zero torque. Otherwise, post-deadzone confidence scales linearly into the hardware torque ceiling $\tau_{\max}$:

$$\tau_{\text{base}} = \tau_{\max} \cdot \text{clamp}\!\left(\frac{S_{m^*} - \theta_{\text{dead}}}{1.0 - \theta_{\text{dead}} + 10^{-6}},\, 0.0,\, 1.0\right)$$

### 4.2 Asynchronous Ping-Pong Isolation & Mode 0 Reflex Inhibition (`fluxmesh_intent_bridge.h`)

To decouple asynchronous sEMG updates ($100\text{–}500\text{ Hz}$) from the hard real-time $1\text{ kHz}$ tactile reflex ISR without mutex locks, intent frames are serialized into a 25-byte packed struct protected by a J1850 CRC8 lookup checksum (`0x1D` polynomial) and swapped atomically via single-byte bank indexing (`idx ^= 1`).

On the descending consumer side, voluntary hand opening (`active_mode == 0`) or a failed CRC8/health check immediately resets the asymmetric tactile ratchet state ($\tau_{\text{boost}} \leftarrow 0$, $\text{SlipScore} \leftarrow 0$), preventing residual reflex torque from opposing voluntary release.

---

## 5. Analog Front-End DSP & Electro-Thermal Actuator Dynamics

### 5.1 Direct Form II Transposed (DF2T) Biquad IIR Conditioning (`fluxmesh_emg_dsp_frontend.h`)

To condition raw microvolt sEMG signals ($F_s = 1\text{ kHz}$) with minimal SRAM state (2 delay registers per stage) and high numerical stability on 32-bit FPU hardware, each channel cascades a 60 Hz powerline notch filter ($Q = 10$, covering $59.5\text{–}60.5\text{ Hz}$ grid drift) and a 2nd-order Butterworth bandpass filter ($30\text{–}450\text{ Hz}$) using **Direct Form II Transposed (DF2T)** difference equations:

$$y[n] = b_0 x[n] + z_1[n-1]$$

$$z_1[n] = b_1 x[n] - a_1 y[n] + z_2[n-1], \qquad z_2[n] = b_2 x[n] - a_2 y[n]$$

To prevent limit-cycle oscillation or persistent state corruption after an ADC rail fault ($|x[n]| > 5000\ \mu\text{V}$) or IEEE-754 `NaN` injection, the delay registers are deterministically reset ($z_1 \leftarrow 0, z_2 \leftarrow 0$) and the stage emits the `-99.0f` isolation sentinel. Valid bandpass outputs are rectified and smoothed via a single-pole exponential Mean Absolute Value (MAV) envelope follower ($\alpha = 0.05$). Additionally, during active TENS sensory feedback pulses and their capacitive discharge window ($T_{\text{blank}} = 5\text{ ms}$ via `fluxmesh_emg_dsp_step_gated`), both the IIR delay states and MAV envelope are frozen (zero-order hold) to prevent stimulation tails from triggering false grasp synergies.

### 5.2 Division-Free Drivetrain Mapping & $I^2t$ Thermal Integration (`fluxmesh_actuator_driver.h`)

To convert clamped joint torque commands ($\tau_{\text{cmd}}$) into hardware timer PWM compare ticks without runtime floating-point division, inverse drivetrain constants ($\kappa_I = \frac{1}{K_t \cdot N_{\text{gear}} \cdot \eta}$ and $\kappa_{\text{PWM}} = \frac{\text{ARR}\_{\max}}{V_{\text{bus}}}$) are precomputed in ROM:

$$I_{\text{req}} = \text{clamp}\big(\tau_{\text{cmd}} \cdot \kappa_I,\ 0.0,\ I_{\text{peak}}\big), \qquad I_k = I_{k-1} + \text{clamp}\big(I_{\text{req}} - I_{k-1},\ -\Delta I_{\max},\ +\Delta I_{\max}\big)$$

Winding thermal energy $E_{\text{th}}$ (in Joules) is integrated over each step $\Delta t$ using a discrete 1st-order electro-thermal RC balance between Joule heating ($I_k^2 R \Delta t$) and Newtonian convective cooling ($\lambda_{\text{cool}} E_{\text{th}, k-1}$), clamped at an upper thermal ceiling of $1.2\, C_{\text{th}}$:

$$E_{\text{th}, k} = \text{clamp}\Big(E_{\text{th}, k-1} + I_k^2 R \Delta t - \lambda_{\text{cool}} E_{\text{th}, k-1},\ 0.0,\ 1.2\, C_{\text{th}}\Big)$$

When $E_{\text{th}, k}$ exceeds the $70\%$ warning threshold ($0.70\, C_{\text{th}}$), current is linearly derated toward $I_{\text{cont}}$ to prevent coil burnout under prolonged stall. Finally, armature voltage feed-forward compensates Back-EMF ($K_e \omega$) prior to PWM duty scaling:

$$V_{\text{cmd}} = I_k R + K_e \omega, \qquad \text{PWM}_{\text{ticks}} = \left\lfloor \text{clamp}\big(V_{\text{cmd}} \cdot \kappa_{\text{PWM}},\ 0.0,\ \text{ARR}_{\max}\big) \right\rfloor$$
