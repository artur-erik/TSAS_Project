# TSAS – Spacecraft Attitude Control with Four Reaction Wheels

System description of the TSAS simulation project (MATLAB/Simulink R2025b).

| Item | Value |
|---|---|
| Main model | `Models/System_simulation_v4.slx` (shortest-path attitude law; v3 is the previous version) |
| Wheel drive model (referenced 4×) | `Models/PMSM_FOC_v2.slx` |
| Parameter script | `Functions/init_project.m` |
| Post-processing | `Functions/animate_attitude_stopfcn.m` |
| Theory reference | C. J. Montalvo, *Aerospace Mechanics and Controls*, §6.2 (Reaction Wheel Model), §6.3 (Attitude Equations of Motion), §13.1.2 (Reaction Wheel Control) |

The document has two parts:

- **Part A – System description**: what is modelled and how (physics, control, motors, parameters).
- **Part B – How to use**: files, running the simulation, changing parameters.

---

# Part A – System description

## A1. Overview

The simulation rotates a rigid spacecraft from an initial attitude `q_init` to a target attitude `q_ref`, using four reaction wheels in a pyramid configuration. Each wheel is driven by a permanent-magnet synchronous motor (PMSM) under field-oriented control (FOC), modelled in Simscape Electrical.

The system has two nested control levels:

1. **Attitude controller** (outer loop): a quaternion PD law computes the 3-axis torque the spacecraft needs.
2. **Wheel torque controllers** (inner loops, 4×): each PMSM FOC drive tracks its wheel torque command with fast d/q current loops.

```mermaid
flowchart LR
    QREF["q_ref<br/>(normalised)"] --> QERR
    Q["q (body attitude)"] --> INV["Quaternion<br/>Inverse"] --> QERR["Quaternion<br/>Multiplication<br/>q_e = q⁻¹ · q_ref"]
    QERR --> SEL["q_err_shortest<br/>sign(q_e0) · q_e(2:4)"] --> KP["Kp_craft"]
    W["ω (body rate)"] --> KD["Kd_craft"]
    KP --> SUM(("Σ<br/>+ −"))
    KD --> SUM
    SUM -- "Torque t (3×1)" --> JP["J_plus = pinv(Aw)<br/>allocation"]
    JP -- "Torque n (4×1)" --> DMX["Demux"]
    DMX --> M1["Motor1<br/>PMSM_FOC_v2"] & M2["Motor2"] & M3["Motor3"] & M4["Motor4"]
    M1 & M2 & M3 & M4 --> MX["Mux"]
    MX -- "Torque_t+1 n (4×1)" --> AW["Aw<br/>wheel → body"]
    AW -- "Torque t+1 (3×1)" --> BD["Body_Dynamics<br/>Euler equations"]
    BD --> W
    W --> QD["Quaternion_derivative<br/>q̇ = ½ Ω(ω) q"] --> QI["Quaternion Integrator<br/>(IC = q_init)"] --> QN["Quaternion<br/>Normalize"] --> Q
```

Signal names in the diagram (`Torque t`, `Torque n`, `Torque_t+1 n`, `Torque t+1`, `omega`, `q`, `q_ref`) are the line names used in the Simulink model.

## A2. Spacecraft model

### A2.1 Rigid-body dynamics (`Body_Dynamics` subsystem)

The spacecraft is a rigid body with a diagonal (principal-axis) inertia tensor:

$$
J_{sc} = \mathrm{diag}(2,\ 1.5,\ 1)\ \mathrm{kg\,m^2}
$$

The subsystem implements Euler's rotational equation in the body frame:

$$
\dot{\boldsymbol\omega} = J_{sc}^{-1}\left(\boldsymbol\tau - \boldsymbol\omega \times (J_{sc}\,\boldsymbol\omega)\right),
\qquad \boldsymbol\omega(0) = \mathbf 0
$$

- `torque` input = body torque produced by the wheels (`Torque t+1`).
- `Inertia` and `Inertia_inv` are constants from `init_project.m`.
- One continuous integrator produces ω (3×1); a `Reshape` block makes it a column vector before it is fed back.

This is the reaction-wheel form of PDF eq. (62), with these modelling assumptions:

- the wheel torque is applied to the body as an external moment `M_R` (PDF eq. 61);
- the total inertia is the spacecraft inertia only (the wheel inertias of eq. 56–59 are not added to `Inertia`);
- the gyroscopic term uses `J_sc·ω` only (the wheel momentum part of `H_S`, eq. 60, is not included);
- there are no external disturbance torques (no propulsion, magnetorquer, gravity-gradient or drag torques);
- inertia is constant (`İ_S = 0`).

### A2.2 Attitude kinematics (`Quaternion_derivative` + `Quaternion Integrator`)

Attitude is a unit quaternion, **scalar first**: `q = [q0; q1; q2; q3]`. The MATLAB Function block in `Quaternion_derivative` computes:

$$
\dot{\mathbf q} = \tfrac12\,\Omega(\boldsymbol\omega)\,\mathbf q,
\qquad
\Omega(\boldsymbol\omega)=
\begin{bmatrix}
0 & -\omega_x & -\omega_y & -\omega_z\\
\omega_x & 0 & \omega_z & -\omega_y\\
\omega_y & -\omega_z & 0 & \omega_x\\
\omega_z & \omega_y & -\omega_x & 0
\end{bmatrix}
$$

which is $\dot{\mathbf q} = \tfrac12\,\mathbf q \otimes [0;\ \boldsymbol\omega]$ with body-frame rates.

`Quaternion Integrator` (initial condition `q_init = [1 0 0 0]ᵀ`) integrates q̇. Its output is renormalised every step (`Quaternion Normalize1`) to remove integration drift. The normalised `q` goes to the controller, back to the kinematics block, and to a `Terminator` (it is logged for the animation).

### A2.3 Reference attitude

```matlab
q_init = [1; 0; 0; 0];                 % identity
q_ref  = [0.556; 0.184; 0.533; 0.612]; % normalised in the model (Quaternion Normalize2)
```

`q_ref` is a rotation of about **112.5°** from the identity: θ = 2·acos(q0/‖q‖). An alternative, smaller target is kept commented out in `init_project.m`.

## A3. Attitude controller

### A3.1 Error quaternion

The error quaternion is computed with Aerospace Blockset blocks:

$$
\mathbf q_e = \mathbf q^{-1} \otimes \mathbf q_{ref}
\qquad(\text{Quaternion Inverse} \rightarrow \text{Quaternion Multiplication})
$$

For small errors $\mathbf q_{e,v} \approx \tfrac12\,\delta\boldsymbol\theta$, where δθ is the rotation still needed to reach the target.

The MATLAB Function block `q_err_shortest` produces the error vector used by the controller:

```matlab
function e = q_err_shortest(qe)
s = 1;
if qe(1) < 0
    s = -1;
end
e = s * qe(2:4);
e = e(:);
end
```

$$
\mathbf e = \mathrm{sign}(q_{e0})\,\mathbf q_{e,v}\qquad(\mathrm{sign}(0) := +1)
$$

**Why the sign is needed.** A quaternion and its negative, q and −q, describe the same attitude. When the scalar part q_e0 is negative, $\mathbf q_{e,v}$ points along the *longer* way round (rotation angle > 180°). Multiplying by sign(q_e0) always selects the shorter rotation (≤ 180°), and the controller has a stable equilibrium at both q_ref and −q_ref.

### A3.2 PD control law

The `Kp`, `Kd` gains and the `Sum` block (signs `+ −`) implement:

$$
\boldsymbol\tau_{cmd} = K_p\,\mathbf e - K_d\,\boldsymbol\omega
= K_p\,\mathrm{sign}(q_{e0})\,\mathbf q_{e,v} - K_d\,\boldsymbol\omega
$$

This is the quaternion form of the PD law in PDF eq. (232)–(233), with the error defined as *target − current*. Using quaternions instead of Euler angles avoids gimbal lock and gives one law for all three axes.

**Change from v3.** System_simulation_v3 used a `Selector` [2 3 4] (no sign term) and Sum signs `− −`, i.e. $\boldsymbol\tau_{cmd} = -K_p\,\mathbf q_{e,v} - K_d\,\boldsymbol\omega$. That law is unstable around q_ref and stable only around −q_ref. The spacecraft still reached the correct attitude, but by the long way: for the 112.5° target it rotated about 248°.

### A3.3 Gain design (`init_project.m`)

The gains are chosen so each axis behaves like a 2nd-order system with damping ζ and 2 % settling time `t_settle`. The largest principal inertia is used as the design inertia:

$$
\omega_n = \frac{4}{\zeta\, t_{settle}},\qquad
K_p = 2\,\omega_n^2\, J_{design}\, I_3,\qquad
K_d = 2\,\zeta\,\omega_n\, J_{design}\, I_3
$$

The factor 2 in $K_p$ compensates for $\mathbf q_{e,v}\approx\tfrac12\delta\boldsymbol\theta$.

| Parameter | Value |
|---|---|
| ζ (`zeta`) | 1.0 (critically damped) |
| `t_settle` | 1.9 s |
| ω_n (`wn`) | 2.105 rad/s |
| `J_design` = max(diag(Inertia)) | 2 kg·m² |
| `Kp_craft` | 17.73 · I₃ N·m |
| `Kd_craft` | 8.42 · I₃ N·m·s |

## A4. Reaction-wheel array

### A4.1 Geometry (pyramid configuration)

Four wheels are tilted by the elevation angle γ from the body x–y plane and spaced every 90° in azimuth, starting at β. With β = γ = 45° the spin axes are:

| Wheel | Azimuth | Spin axis in body frame $\hat n_i$ |
|---|---|---|
| 1 | 45° | [ 0.5,  0.5, 0.7071] |
| 2 | 135° | [−0.5,  0.5, 0.7071] |
| 3 | 225° | [−0.5, −0.5, 0.7071] |
| 4 | 315° | [ 0.5, −0.5, 0.7071] |

The distribution matrix (`Aw`, 3×4) has these axes as columns:

$$
A_w = \begin{bmatrix}
\cos\gamma\cos\beta & -\cos\gamma\cos\beta & -\cos\gamma\cos\beta & \cos\gamma\cos\beta\\
\cos\gamma\sin\beta & \cos\gamma\sin\beta & -\cos\gamma\sin\beta & -\cos\gamma\sin\beta\\
\sin\gamma & \sin\gamma & \sin\gamma & \sin\gamma
\end{bmatrix}
=\begin{bmatrix}
0.5 & -0.5 & -0.5 & 0.5\\
0.5 & 0.5 & -0.5 & -0.5\\
0.707 & 0.707 & 0.707 & 0.707
\end{bmatrix}
$$

The body torque from the wheels is (`Gain1` block, PDF eq. 61):

$$
\boldsymbol\tau_{body} = A_w\,\boldsymbol\tau_{w},\qquad \boldsymbol\tau_w = [\tau_1\ \tau_2\ \tau_3\ \tau_4]^T
$$

Four wheels in three dimensions give one redundant wheel. The null-space direction is $[1,\,-1,\,1,\,-1]^T$: wheel torques along it produce no body torque. With the pyramid, any single wheel can fail and full 3-axis control remains.

### A4.2 Torque allocation (`Gain` block)

The 3-axis command is mapped to four wheel torques with the Moore–Penrose pseudo-inverse. This is the minimum-norm (least-squares / Lagrange) solution of PDF eq. (234)–(235):

$$
\boldsymbol\tau_w = J^{+}\boldsymbol\tau_{cmd},\qquad
J^{+} = A_w^T\left(A_w A_w^T\right)^{-1} = \texttt{pinv(Aw)}
$$

For this geometry $A_wA_w^T = \mathrm{diag}(1,1,2)$, so

$$
J^{+}=\begin{bmatrix}
0.5 & 0.5 & 0.354\\
-0.5 & 0.5 & 0.354\\
-0.5 & -0.5 & 0.354\\
0.5 & -0.5 & 0.354
\end{bmatrix}
$$

In the PDF the allocated quantity is wheel angular acceleration (Ω̇ᵢ). Here it is wheel **torque**, because the motors run in torque-control mode.

The 4×1 vector is split with `Wheel_Torque_Demux` into `Motor1…Motor4`. The four measured wheel torques are recombined with `Wheel_Torque_Mux` and mapped back to body torque with `Aw`.

## A5. Wheel drive – `PMSM_FOC_v2.slx`

Each `MotorN` block is a **Model Reference** (Normal mode) to `PMSM_FOC_v2`. The interface is:

- **Input** `Inport`: wheel torque reference [N·m]
- **Output** `Torque_actual`: measured, low-pass-filtered torque delivered to the wheel [N·m]

```mermaid
flowchart LR
    TREF["Inport<br/>torque ref"] --> FOC["PMSM Field-Oriented<br/>Control block<br/>(torque mode, Tsc = 50 µs)"]
    VDC["Constant 48 V<br/>(Vdc input)"] --> FOC
    FOC -- "Output bus → modWave" --> DLY["Unit Delay (Ts)"] --> SPS["Simulink-PS"]
    FOC -. "G (gates, unused)" .-> TERM["Terminator"]
    BAT["Battery 48 V"] --> INVR["Average-Value<br/>3-phase inverter"]
    SPS --> INVR
    INVR --> CS["3-phase<br/>current sensor"] --> PMSM["PMSM<br/>8 pole pairs"]
    PMSM -- "rotor R" --> TS["Ideal torque<br/>sensor"] --> WH["Wheel inertia Ir"]
    PMSM -- "case C" --> GND["Mech. reference"]
    WH --> MS["Rotational motion<br/>sensor (ω, θ)"]
    CS -- "iabc" --> RT6["RT (Tsc)"] --> FOC
    MS -- "ω" --> RT5["RT (Tsc)"] --> FOC
    MS -- "θ" --> RT4["RT (Tsc)"] --> FOC
    TS -- "torque" --> RT1["RT (Tsc)"] --> LPF["Torque_LPF<br/>ω_lp/(s+ω_lp)"] --> OUT["Torque_actual"]
```

### A5.1 Power stage

| Block | Setting |
|---|---|
| **Battery** (Simscape Battery, ECM) | Nominal voltage `Vmax` = 48 V, very large capacity (14 000 Ah, initial charge 7 000 Ah) and small internal resistance (1 mΩ), so it acts as a nearly ideal 48 V DC bus |
| **Average-Value Voltage Source Converter (Three-Phase)** | Driven by the controller's modulation waveform (`modWave`). It models the inverter by its average output voltage, with no individual switching events. This keeps the 4-motor system simulation fast; the gate signal `G` is therefore terminated |
| **Unit Delay** `ModWave_Delay` (Ts) | Breaks the algebraic loop between the controller output and the Simscape network |
| **Current Sensor (Three-Phase)** | Measures i_abc for the FOC current loops |

### A5.2 Motor (Simscape Electrical `PMSM`)

The motor parameters come from a Maxon EC-type brushless motor (link in `init_project.m`). The model is a wye-wound PMSM with constant parameters, with the permanent-magnet flux defined by the torque constant.

| Parameter | Symbol in script | Value |
|---|---|---|
| Nominal voltage | `Vnom` | 48 V |
| Pole pairs | `p`, `N` | 8 |
| Torque constant | `Kt` | 62.4 mN·m/A |
| Back-EMF constant | `Kb` = `Kt` | 62.4 mV·s/rad |
| Terminal resistance (phase–phase) | `R_terminal` | 0.144 Ω |
| Terminal inductance (phase–phase) | `L_terminal` | 0.234 mH |
| Stator resistance per phase | `Rs` = R_terminal/2 | 0.072 Ω |
| d/q/zero-sequence inductance | `Ld` = `Lq` = `L0` = L_terminal/2 | 0.117 mH (surface-mounted, no saliency) |
| PM flux linkage (used by FOC) | `PM` = Kb/p | 7.8 mWb |
| Rotor inertia | `Jmotor`, `J` | 1.7·10⁻⁵ kg·m² |
| Rotor damping | — | 0 |
| Electrical time constant | Ld/Rs | ≈ 1.6 ms |

### A5.3 Mechanical side

- The PMSM rotor port `R` drives the **wheel inertia** `Ir = 0.003 kg·m²` through an **Ideal Torque Sensor**.
- The motor case port `C` is connected to a **Mechanical Rotational Reference**, so the stator is fixed in an inertial frame. Inside the motor model, the reaction torque on the spacecraft is not modelled. It is applied at system level through `Aw` (A4.1).
- An **Ideal Rotational Motion Sensor** measures rotor speed ω and angle θ relative to the case. Through `Goto/From` tags `Rotor_w` and `Rotor_theta`, these feed the FOC block.
- No friction or bearing losses are modelled.

The measured torque is the torque transmitted to the wheel inertia, `Ir·Ω̇`. It passes a Rate Transition at Tsc and a first-order low-pass filter (`Torque_LPF`) with cut-off `w_lp = 2π·100 rad/s`. The filter removes current-loop ripple before the torque goes to the spacecraft dynamics.

### A5.4 Field-oriented control (`PMSM Field-Oriented Control` block)

The block comes from Simscape Electrical's control library and is configured as follows.

| Setting | Value |
|---|---|
| Control mode | **Torque control** (the speed PI parameters `Kp_w`, `Ki_w`, `Kaw_w` are set but not active in this mode) |
| Current reference generation | **Zero d-axis control** (i_d* = 0, i_q* from torque) |
| Current controller | PI on d and q axes with anti-windup (`Kaw_id`, `Kaw_iq` = 4) and D-axis priority on voltage saturation |
| Feed-forward | On, constant parameters (Ld, Lq, PM) – decoupling of cross-coupling and back-EMF terms |
| Modulation | SPWM (sinusoidal PWM) |
| Switching frequency | `fsw` = 20 kHz |
| Controller sample time | `Tsc` = 1/fsw = 50 µs |
| Torque limits | `Tmax` = 4.8 N·m, power limit `Pmax` = 400 W (above base speed the torque limit falls as Pmax/ω) |
| DC voltage | Measured-voltage input fed by a constant 48 V; enable threshold parameter `Vdc_on` = `Vdc` = 10 V |

Feedback signals (i_abc, ω, θ) enter the controller through Rate Transition blocks (`RT4`, `RT5`, `RT6`) at `Tsc`.

**Current-loop tuning.** The plant seen by each current loop is $G(s)=1/(L s + R_s)$. The PI zero is placed on the electrical pole (pole–zero cancellation), so the closed loop becomes first order with bandwidth ω_c:

$$
K_{p,i} = \omega_c L,\qquad K_{i,i} = \omega_c R_s,\qquad
\omega_c = 2\pi\cdot 2000\ \mathrm{rad/s}
$$

| Gain | Value |
|---|---|
| `Kp_id`, `Kp_iq` | 1.470 V/A |
| `Ki_id`, `Ki_iq` | 904.8 V/(A·s) |

The torque loop therefore has a bandwidth of about 2 kHz, followed by the 100 Hz output filter. Both are much faster than the attitude loop (ω_n ≈ 0.34 Hz), so the wheels behave almost like ideal torque actuators for the attitude controller.

## A6. Solver and timing

| Item | System_simulation_v4 | PMSM_FOC_v2 (standalone) |
|---|---|---|
| Solver | ode4 (Runge–Kutta), fixed step | ode4, fixed step |
| Base step `Ts` | 5 µs | 5 µs |
| Stop time | 7 s | 0.6 s |
| Simscape local solver | — | Backward Euler, sample time `Ts` |
| Controller rate `Tsc` | 50 µs (inside each motor) | 50 µs |

Rates in the system:

| Rate | Period | What runs at it |
|---|---|---|
| Plant | 5 µs | spacecraft dynamics, quaternion kinematics, attitude PD, Simscape motor networks |
| FOC | 50 µs | current loops, PWM modulation reference |
| Filter | continuous (100 Hz) | torque LPF |

With four Simscape motor networks at 5 µs, a 7 s run takes 1.4 million steps. The simulation is slow and its logs are large (a full run in `Data/` is ~0.5 GB).

## A7. Complete parameter list (`Functions/init_project.m`)

| Group | Variable | Value | Used in |
|---|---|---|---|
| Spacecraft | `Inertia` | diag(2, 1.5, 1) kg·m² | Body_Dynamics |
| | `Inertia_inv` | inv(Inertia) | Body_Dynamics |
| | `Ir` | 0.003 kg·m² | wheel Inertia block |
| | `IR` | Ir + Jmotor | System_simulation_v0 only |
| Attitude PD | `zeta`, `t_settle`, `wn`, `J_design` | 1, 1.9 s, 2.105 rad/s, 2 kg·m² | gain design |
| | `Kp_craft`, `Kd_craft` | 17.73·I₃, 8.42·I₃ | Kp, Kd gains |
| | `q_init`, `q_ref` | see A2.3 | Quaternion Integrator, Constant |
| Motor | `Vnom`, `Vmax`, `Vdc` | 48 V, 48 V, 10 V | FOC, Battery, FOC |
| | `p`, `N` | 8 | FOC, PMSM |
| | `Kt`, `Kb` | 62.4·10⁻³ | PMSM |
| | `Rs`, `Ld`, `Lq`, `L0`, `J`, `PM` | see A5.2 | PMSM, FOC |
| | `Pmax`, `Tmax` | 400 W, 4.8 N·m | FOC |
| FOC | `fsw`, `Tsc` | 20 kHz, 50 µs | FOC, Rate Transitions |
| | `i_loop_bw_hz`, `wc_i` | 2000 Hz, 12 566 rad/s | gain design |
| | `Kp_id`, `Ki_id`, `Kp_iq`, `Ki_iq` | see A5.4 | FOC |
| | `Kaw_id`, `Kaw_iq` | 4 | FOC |
| | `Kp_w`, `Ki_w`, `Kaw_w` | 0.05, 0.5, 20 | FOC (speed mode only) |
| Geometry | `beta_deg`, `gamma_deg` | 45°, 45° | Aw |
| | `Aw`, `J_plus` | see A4 | Gain1, Gain |
| Simulation | `Ts` | 5 µs | solver, Unit Delay, FOC |
| | `w_lp` | 2π·100 rad/s | Torque_LPF |
| Other | `Tref_test` | 0.1 N·m | standalone motor test value |
| | `Kp_val`, `Ki_val`, `Kd_val`, `IR`, `input` | — | earlier versions (System_simulation_v0, Angle_simulation_sim) |
| | `KpM_val`, `KiM_val`, `KdM_val` | — | earlier version (BLDC_PWM_control) |
| | `max_alpha` | 50 | not referenced by any model |

---

# Part B – How to use

## B1. Project files

```
TSAS_Prj/
├── TSAS_prj.prj                  MATLAB project file – open this first
├── Functions/
│   ├── init_project.m            all parameters (run automatically by model InitFcn)
│   └── animate_attitude_stopfcn.m 3-D attitude animation (model StopFcn)
├── Models/
│   ├── System_simulation_v4.slx  ► main model (attitude + 4 wheel drives)
│   ├── PMSM_FOC_v2.slx           ► wheel drive, referenced 4× by v4 (and v2/v3)
│   ├── System_simulation_v0/v1/v2/v3.slx, PMSM_FOC.slx, BLDC_PWM_control.slx,
│   │   Angle_simulation_sim.slx, Copy_of_*.slx   earlier versions (Appendix)
├── Data/
│   └── Test session 1…4.mldatx   saved Simulation Data Inspector sessions
├── Recources/Images/             earlier wheel-sizing figures and notes
├── Documentation/                this document
├── slprj/, *.slxc                Simulink build caches (can be deleted, regenerated)
└── .satk/                        toolkit settings
```

## B2. Running the main simulation

1. In MATLAB R2025b, open `TSAS_prj.prj`. This adds the project folders to the path and sets the current folder to the project root.
2. Open `Models/System_simulation_v4.slx`.
3. Press **Run**. The model callbacks do the rest:
   - **InitFcn**: `run('Functions/init_project.m')`. The script starts with `clear; clc;`, so the base workspace is reset and rebuilt on every run. The relative path requires the current folder to be the project root.
   - **StopFcn**: `animate_attitude_stopfcn()`.
4. Results appear in the **Simulation Data Inspector** (signal logging is on). Logged signals include `q`, `omega`, the wheel torques, and the FOC output bus of each motor: currents, i_dq, voltage references, torque reference and limit, and electrical speed.

Required toolboxes: Simulink, Aerospace Blockset (quaternion blocks, `Aero.Animation`), Aerospace Toolbox (`quat2angle`), Simscape, Simscape Electrical (PMSM, inverter, FOC block), Simscape Battery (Battery block).

## B3. Attitude animation (StopFcn)

`animate_attitude_stopfcn.m`:

1. takes the last run from the Simulation Data Inspector and finds the signal named `q`;
2. converts the quaternions to yaw–pitch–roll (`quat2angle`, ZYX);
3. builds a 1 m cube body in `Aero.Animation` and plays it at 30 fps in real time;
4. draws the inertial axes (solid) and body axes (dotted), coloured x red, y green, z blue, and turns on 3-D rotation.

Any error is caught and reported as a warning, so the animation never stops a run. To replay the animation, call `animate_attitude_stopfcn` from the command line.

## B4. Running a single wheel drive

`PMSM_FOC_v2.slx` can be run by itself (stop time 0.6 s; its InitFcn also runs `init_project.m`). The top-level `Inport` is the torque reference. With *Configuration Parameters › Data Import/Export › Input* switched off (the current setting), it reads 0. To test with `Tref_test` (0.1 N·m), do one of these:

- enable *Input* and set it to a time series, e.g. `[0 Tref_test; 0.6 Tref_test]`;
- or temporarily replace the `Inport` with a `Constant` / `Step` block.

Changes saved in `PMSM_FOC_v2.slx` apply to all four motors of the system model, because they reference this same file.

## B5. Changing the setup

| To change… | Edit in `init_project.m` | Notes |
|---|---|---|
| Target attitude | `q_ref` (and `q_init`) | scalar-first; normalised inside the model |
| Slew speed / damping | `t_settle`, `zeta` | Kp, Kd recomputed automatically |
| Spacecraft mass properties | `Inertia` | `Inertia_inv` and `J_design` follow automatically |
| Wheel size | `Ir` | |
| Wheel layout | `beta_deg`, `gamma_deg` (or edit `Aw_T` for another layout) | `Aw`, `J_plus` follow automatically |
| Motor | `Kt`, `R_terminal`, `L_terminal`, `Jmotor`, `p`, `Vnom`/`Vmax`, `Tmax`, `Pmax` | `Rs`, `Ld`, `PM` and current-loop gains are derived |
| Current-loop speed | `i_loop_bw_hz` | keep well below `fsw` |
| PWM / controller rate | `fsw` | `Tsc` follows |
| Torque filter | `w_lp` | |
| Plant step | `Ts` | must divide `Tsc`; also the Simscape local solver step |
| Run length | Model Settings › Stop time | 7 s in v4 |

The bus voltage at the FOC input is a `Constant` with value `48` inside `PMSM_FOC_v2`. It is set in the model, not in the script.

---

# Appendix – Model history

| Model | Content |
|---|---|
| `Angle_simulation_sim` | Single-axis test: PID controller on a double integrator `1/(I s²)` with a constant angle reference `input` |
| `BLDC_PWM_control` | BLDC motor with Hall-sector six-step commutation, PWM and a discrete PID loop, DC source |
| `System_simulation_v0` | Single-axis attitude loop using `BLDC_PWM_control` as the actuator (Model Reference), with low-pass filter and allocation gain |
| `System_simulation_v1` | Full 3-axis quaternion PD with `Body_Dynamics` and quaternion kinematics, ideal torque (no wheels) |
| `PMSM_FOC` | First PMSM + FOC drive with a switching IGBT three-phase inverter and a step reference |
| `System_simulation_v2` | v1 + 4-wheel pyramid allocation (`J_plus`, `Aw`) + four `PMSM_FOC_v2` drives |
| `PMSM_FOC_v2` | PMSM + FOC with an average-value inverter (no switching), torque-control mode, torque sensor and LPF output |
| `System_simulation_v3` | Same structure as v2, PD retuned (git: "System_simulation_v3 PD tune"). Its law $-K_p\mathbf q_{e,v}-K_d\boldsymbol\omega$ reached the target the long way (~248° for a 112.5° slew) |
| `System_simulation_v4` | Current version: v3 with the shortest-path attitude law – `Selector` replaced by `q_err_shortest` (sign(q_e0)·q_e,v) and Sum signs changed to `+ −` (see A3) |

# References

1. C. J. Montalvo, *Aerospace Mechanics and Controls*, University of South Alabama, last update 28 Sep 2025 – §6.2 Reaction Wheel Model (eq. 56–61), §6.3 Attitude Equations of Motion (eq. 62), §13.1.2 Reaction Wheel Control (eq. 232–235).
2. MathWorks documentation: *PMSM Field-Oriented Control*, *PMSM*, *Average-Value Voltage Source Converter (Three-Phase)* (Simscape Electrical); *Quaternion Multiplication*, *Quaternion Inverse*, *Aero.Animation* (Aerospace Blockset).
