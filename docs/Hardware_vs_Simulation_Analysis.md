# Furuta Pendulum: why the hardware is worse than the simulation

**Short answer:** the Simulink/Simscape model is ideal. It has perfect angles and velocities, continuous-time control, pure viscous friction and exactly the right gains. The real rig has a gear motor with a dead zone, friction and backlash. It gets velocities by differencing coarse encoders every 5 ms and zeroes its pendulum encoder by hand. Until this cleanup it could also pick up the wrong gain set. Each of these was measured one at a time in `analysis/hardware_gap_study.m`. The friction/dead zone does the most damage, and noisy velocity estimates come second.

![study](figures/hardware_gap_study.png)

## 1. Causes, ranked by impact

Results below come from `analysis/hardware_gap_study.m`: nonlinear model, final parameters, upright LQR, a start 3° off upright and a tap at t = 5 s. Each row adds one effect to the row above.

| Scenario | Pendulum wobble (RMS θ1) | Arm wandering (max \|θ0\|) | Voltage chatter per step |
|---|---|---|---|
| Ideal (what Simulink phase 3 assumes) | 0.00° | 12.6° | 0.05 V |
| + 5 ms sampling | 0.00° | 12.4° | 0.33 V |
| + encoder quantization and raw d/dt velocity | 0.07° | 12.6° | **5.34 V** |
| + motor dead zone 1.5 V and friction | **3.27°** | **69.6°** | 5.53 V |
| + 1° pendulum-encoder zero error (≈ real hardware) | 3.25° | **89.5°** | 5.47 V |

### 1.1 Motor dead zone, gearbox friction and backlash (biggest cause, not modelled)
The model only has viscous damping `Dm`. A GA25-370 gear motor doesn't move until roughly 1–2 V because of brush and gearbox static friction. On top of that, its gearbox has backlash. Near upright the LQR asks for small voltages, so the arm sticks, the pendulum leans, then a big voltage breaks the arm free and it overshoots. That gives a sustained 3–5° wobble with the arm swinging back and forth by tens of degrees, which is the typical "not as perfect" behaviour. Backlash isn't in the study, so the real rig is somewhat worse than the table.

### 1.2 Velocities from raw differentiation of quantized encoders
The hardware model gets dθ0/dt and dθ1/dt with a plain *Discrete Derivative* at Ts = 5 ms:
- Arm: 224 PPR × 4 = 896 counts/rev, so one count per step = **1.40 rad/s** jump.
- Pendulum: 600 PPR × 4 = 2400 counts/rev, so one count = **0.52 rad/s** jump.

Through the LQR velocity gains (2.56 and 9.26 V per rad/s), that is **≈ 3.6 V + 4.9 V of voltage noise** on a 10.8 V motor. The simulation feeds in perfect velocities, so it never shows this. On the rig it shows up as a buzzing motor, heat and extra gearbox wear.

### 1.3 Wrong or stale gains could be loaded (configuration bug, now fixed)
There were three different parameter scripts in the folder:
- `furuta_params_analysis.m`: old 118 g steel-rod pendulum, **torque** input.
- `Parameters.m`: steel rod, voltage input.
- `furuta_params_analysis_final.m`: current Allen-key pendulum, voltage input. This is the correct one.

Opening `Furuta_phase3.slx` ran `Furuta_DataFile → furuta_params_analysis` (which also runs `clear`!). That put **K_lqr = [-1 14.6 -0.71 1.75]** (torque-domain gains for the wrong pendulum) into the base workspace. The ESP32 model `Furuta_Pendulum_Control.slx` has no callback and simply uses whatever is in the base workspace. The correct voltage gains are **K_lqr = [-3.16 93.3 -2.56 9.26]**, so the stale ones are 6.4× too weak on θ1. If the board was ever built after opening the phase-3 model, it was running the wrong controller.

### 1.4 Pendulum encoder zero and sign
- θ1 = encoder count + π assumes the pendulum is **perfectly still and hanging** when the ESP32 powers up. Any error is a permanent bias. The LQR then holds the pendulum slightly off vertical, and the arm has to keep moving to compensate (89.5° vs 69.6° of arm wandering in the table).
- `hardware/encoder_test/encoder_test.ino` uses pendulum **A = GPIO17, B = GPIO16**, but the Simulink encoder block uses **A = 16, B = 17**. That flips the sign of θ1. It may be intentional, but **check it** (procedure in §3.1). A wrong sign on θ0, θ1 or the motor polarity turns stabilizing feedback into destabilizing feedback.

### 1.5 The hardware PID is not the PID that was simulated
- Simulated PID (phase 3, mode 3): a 5-state law on [arm error, θ1, dθ0, dθ1, ∫arm error] with **K_pid = [-3.08 31.4 -1.41 2.11 -4.32]**.
- Hardware PID block: **P = 0.8, I = 0.2, D = 0.08 on θ1 only**, with no arm loop. In volts it needs about 31 V/rad, so 0.8 can't hold the pendulum up, and without an arm term the arm would drift anyway.

### 1.6 Pole placement is weak in the voltage domain
K_pp has a θ1 gain of only 22 V/rad, against 93 V/rad for LQR. With the rig's friction it gives a 9° wobble and 140° of arm travel in the study. It's the worst of the three on hardware.

### 1.7 Other effects that aren't modelled
- **Swing-up gain `k_swing = 75000`** turns the energy law into bang-bang ±10.8 V control. The simulated arm already swings ±215° during swing-up. On the rig that means cable wrap, gearbox shock loads and backlash at every reversal. The fixed 5 V "kick" when the pendulum is still also pushes the arm in one direction only.
- **Motor driver and supply.** IN1/IN2/PWM drivers such as the L298N lose about 1.5–2 V, and the supply sags under load, so 255 PWM ≠ 10.8 V. The model assumes an ideal linear volts-to-PWM map. PWM is also at the 490 Hz default.
- **Very light pendulum.** 18.6 g with its centre of mass 14 mm from the pivot gives a maximum gravity torque of only **0.0026 N·m**. Pendulum-encoder shaft friction, cable drag and frame vibration are all significant compared with that.
- **Frame rigidity.** The Simscape model is perfectly rigid. Any flex or a loose base adds unmodelled modes.
- **Safety default.** `Start = 0` multiplies the whole control signal, so the motor gets 0 V unless someone edits that block before every build.

## 2. What was fixed in software

| Fix | Where |
|---|---|
| Single source of truth: `setup_project.m` adds every folder to the path and loads `furuta_params_analysis_final.m` | root |
| Phase-3 model now preloads the final parameters (not the old torque-domain script) | `simulation/Furuta_phase3.slx` (PreLoadFcn) |
| Model-workspace files repointed from `D:\…` absolute paths to files on the path (phase 1, 2, 3 now open on any PC) | `simulation/*.slx` |
The simulation models themselves were **not** changed apart from those path and preload fixes. Everything below is hardware-only.

### 2.1 The fixed ESP32 model
**`hardware/Furuta_Pendulum_Control_fixed.slx`** is generated by `hardware/apply_hardware_fixes.m`. The original `Furuta_Pendulum_Control.slx` is kept byte-for-byte unchanged. Rerun the script any time to regenerate the fixed model.

| # | Change | Block / subsystem |
|---|---|---|
| 0 | Custom `ESP32QuadEncoder` (`esp32_quad_encoder.cpp`) using `INPUT_PULLUP`, `IRAM_ATTR`, atomic GPIO register reads, and a 4× `quadTable` (replaces Simulink's `arduinosensorlib/Encoder`, which dropped 1 in 4 reverse edges) | `motor_encoder`, `pendulum_encoder` |
| 1 | 500 Hz loop (`FixedStep = Ts_hw = 2 ms`) + 30 Hz low-pass filter on both encoder velocities | root, `motor_encoder`, `pendulum_encoder` |
| 2 | Pendulum zero trim `Bias = pi − th1_offset` | `State_Assembler` |
| 3 | Gentle motor dead-zone compensation `u + (V_dz_scale·V_dz)·tanh(u/V_dz_eps)` (`0.85·V_dz`, `0.35 V` width), re-saturated, explicit `uint8` PWM cast, and **20 kHz** PWM frequency | `motor_drive`, `PWM` |
| 4 | `Start = 0` replaced by `hw_enable` (defaults to **0 = OFF** at boot for safety) | root |
| 5 | **Bumpless catch.** All stabilizers act on `[θ0 − th0_ref, θ1, dθ0, dθ1]`, where `th0_ref` is the arm angle at the moment of capture. | `Controller` |
| 6 | **Real discrete PID.** `-K_pid_hw·[x_err; ∫arm error]` discretized at `Ts_hw`, with output anti-windup (`±1.5 rad·s`) and integral reset at every catch. | `Controller` |
| 7 | **Discrete hardware gains** `K_lqr_hw`, `K_pp_hw` (poles `[-3.5±2.5j, -10, -65]`), and `K_pid_hw` (poles `[-3±2j, -2.5, -10, -65]`) | `Controller` |
| 8 | **Swing-up** limited to `V_swing = 8 V`, plus arm centering `k_arm_sw = [2 0]` | `Controller/MATLAB Function` |
| 9 | **Stateflow `Idle` default state (mode 6 → 0 V)** while `Start == 0`. Transitions to `Swing_Up` only when `Start > 0.5`, and returns to `Idle` if `Start <= 0.5`, preventing false `Safe_Stop` latches or integrator windup while disabled. | `Controller/Chart` |
| 10 | Stabilization entry requires `\|θ1_w\| < 0.25 && \|dθ1\| < 3.0 && \|dθ0\| < 8.0` (prevents catching while the arm is spinning fast), and sets `mode = stab_mode; th0_ref = theta0;` (1 LQR, 2 PP, 3 PID). | `Controller/Chart` |
| 11 | **Stateflow `Safe_Stop` state (mode 5 → 0 V)**, latched when `\|θ0\| > th0_limit` while enabled (checked first). Reset the ESP32 to leave it. | `Controller/Chart` |
| 12 | InitFcn reloads `furuta_params_analysis_final` before every build, so stale gains can't get in | model callbacks |
| 13 | **External mode** (XCP on Serial, USB, 921600 baud, COM4, 16 KB static buffer), StopTime = inf, parameters tunable, plus a **live dashboard** with `Motor_Enable` (starts OFF) and `Stabilizer_Select`. Start with Hardware tab > Monitor & Tune. | root, `Controller` |

All new constants are in section 8 of `params/furuta_params_analysis_final.m`: `Ts_hw, fc_vel, a_vel, V_dz, V_dz_scale, V_dz_eps, th1_offset, th0_limit, hw_enable, stab_mode, V_swing, k_arm_sw, K_lqr_hw, K_pp_hw, K_pid_hw`. `hardware/encoder_test/encoder_test.ino` was also aligned to `PEND_ENC_A = 16, PEND_ENC_B = 17` to match the Simulink model and `rig_identification.ino`. The simulation models don't use any of these.

### 2.2 How it was verified (without the board)
- **`hardware/test_controller_harness.m`** copies the *generated* `Controller` subsystem (chart, swing-up, LQR/PP/PID) into a plain model and closes the loop with the nonlinear plant at `Ts_hw = 2 ms`:
  - **Ideal plant:** all three stabilizers swing up, catch at `0.50 s`, and balance (`final θ1 = 0.00°`).
  - **Realistic hardware loop** (encoder quantization, 30 Hz LPF, `DeadZone_Comp`, 1-step delay, `V_dz = 1.5 V`, `τ_c1 = 2×10⁻⁴ N·m`): all three stabilizers catch at `2.81 s` and stay balanced (`final θ1 = −1.20°` LQR, `−4.50°` PP, `+3.60°` PID).
  - **Safety checks:** with `Start = 0` and `|θ0| > th0_limit`, the controller stays in `Idle` (`mode = 6`) with `0.000 V` (does not falsely latch `Safe_Stop`); with `Start = 1` and `th0_limit = 60°`, `Safe_Stop` trips at `0.13 s`, stays latched, and outputs `0.000 V` afterwards.
- **`analysis/hardware_hybrid_study.m`** runs the full swing-up → catch → balance with every hardware effect included (quantization, raw/filtered d/dt, 1-step loop delay, dead zone, friction, zero error, 8-bit PWM):

| Configuration | Catch | Balanced at 20 s | Falls | Max arm travel | Wobble (RMS θ1) | Chatter |
|---|---|---|---|---|---|---|
| ORIGINAL, LQR (as deployed, 5 ms) | 0.57 s | yes | 0 | 254° (exceeds ±240° limit) | 0.39° | 3.77 V |
| ORIGINAL, PID block (P 0.8, D 0.08) | 0.57 s | **no** | **15** | **539°** (arm keeps spinning) | 87.56° | 5.61 V |
| **FIXED, LQR (2 ms discrete)** | 1.99 s | yes | 0 | **157°** | **4.31°** | 2.72 V |
| **FIXED, pole placement (2 ms)** | 1.99 s | yes | 0 | **136°** | 4.96° | **1.55 V** |
| **FIXED, PID (2 ms)** | 1.99 s | yes | 0 | **136°** | 5.85° | **1.81 V** |

![hybrid](figures/hardware_hybrid_study.png)

The fixed swing-up settings (8 V, arm centering 2 V/rad) keep arm travel within `±160°` across all three stabilizers (down from `254°` on the original LQR), and LQR/PP/PID all balance with zero falls and 28–59% lower voltage chatter even under a full 1-step loop delay.

> ⚠ **The arm needs up to about 160–205° of travel during swing-up** depending on dead zone and friction. `th0_limit = 240°`, so the pendulum-encoder cable must tolerate ±240°. Use a slip ring, or leave slack and route the cable along the axis.

### 2.3 Upright-only test (`analysis/hardware_gap_study.m`, with 1-step loop delay)

| Scenario | RMS θ1 | max \|θ0\| | RMS V | chatter | % sat |
|---|---|---|---|---|---|
| Ideal (= Simulink phase 3) | 0.00° | 12.6° | 0.18 V | 0.05 V | 0.0% |
| Hardware as it was (`5 ms`, raw d/dt, 1-step delay) | 1.01° | 71.2° | 6.78 V | 6.46 V | 17.9% |
| Prior 5 ms LPF + aggressive DZ comp (`ε = 0.25`) | 1.14° | 68.2° | 9.22 V | 7.10 V | 54.4% |
| FIX 1: `2 ms` discrete LQR + 30 Hz LPF | 4.82° | 113.6° | 3.46 V | 2.01 V | **0.0%** |
| FIX 2: + gentle DZ comp (`0.85×`, `ε = 0.35`) | 4.21° | 94.3° | 3.57 V | 2.76 V | **0.0%** |
| FIX 3: + offset calibrated (`0.1°`) | 4.10° | **71.5°** | 3.56 V | **2.75 V** | **0.0%** |
| Option: FIX 3 with arm-tight LQR (`Q = diag(20,100,0.1,2)`) | 5.07° | **31.1°** | 4.00 V | 3.86 V | **0.0%** |

At `5 ms` with a 1-step loop delay, aggressive dead-zone compensation (`ε = 0.25 V`, 7× small-signal gain) drives the original LQR into rail-to-rail chatter (`7.10 V`, `54.4%` saturated). Switching to `Ts_hw = 2 ms` discrete gains with gentler compensation eliminates saturation (`0.0%`) and cuts chatter by more than half (`2.75 V` vs `6.46 V`). Use the arm-tight LQR if cables or end stops limit arm travel.

> ⚠ These results assume V_dz = 1.5 V, pendulum friction 2×10⁻⁴ N·m and a 1° zero error. **Measure them on your rig (§3.1)** and put the values in `furuta_params_analysis_final.m` §8 and at the top of `hardware_gap_study.m`. With `V_dz_scale = 0.85`, once you measure the true keep-moving dead zone you can set `V_dz` directly and tune `V_dz_scale` between `0.75` and `0.90`.

**Not done here:** `Furuta_Pendulum_Control_fixed.slx` has not been built or flashed to the ESP32, and every number above is from simulation with *assumed* friction values. The first real test is yours. It boots with `hw_enable = 0` (Idle, mode 6); flip **Motor_Enable** ON in the dashboard with a hand on the hardware e-stop.

## 3. What to do on the hardware

### 3.1 Measurements and checks (in this order)
1. **Signs.** With `hw_enable = 0`, rotate the arm by hand: θ0 must increase in the direction a **positive** voltage turns it. (Apply +2 V open loop to check which way that is.) Then tip the pendulum toward +θ0 and compare the sign of θ1 with the simulation. If anything is reversed, swap the encoder A/B pins or put a −1 gain in the block, never in the gains.
2. **Dead zone `V_dz`.** Ramp the voltage up slowly from 0 in each direction and note the voltage where the arm first moves. Average the two directions. `hardware/rig_identification/rig_identification.ino` (send `d`) does this through the real driver, on the HIL model's pins, and prints a suggested `V_dz`.
3. **Pendulum zero `th1_offset`.** Hold the pendulum exactly upright (use a square or spirit level) and read `theta1_wrapped`. That reading is `th1_offset`. Also power up with the pendulum hanging still, every time.
4. **Motor constants.** Re-identify Kt, Kb, Rm and the inertia with a voltage step test: measure arm speed and current, then fit. Remember the driver voltage drop: measure the actual voltage across the motor at PWM 255.
5. **Pendulum friction `b1`.** Free-decay test: let it swing from the bottom, log θ1, fit the decay, then compare with the simulation. `analysis/fit_free_decay.m` captures the run from the same sketch (`fit_free_decay('COM4')`) or takes a CSV / Data Inspector export, and fits viscous `b1` and Coulomb friction from the energy lost per half-swing. Tested on simulated decays: period within 0.6 %, friction within about 10 %.
6. Put the measured values in section 8 of `furuta_params_analysis_final.m` and in `hw_cfg` in `analysis/hardware_hybrid_study.m`. Re-run `hardware_hybrid_study` and `hardware/test_controller_harness`, then **Build, Deploy & Start** `Furuta_Pendulum_Control_fixed.slx`.
7. First runs, in order:
   - `stab_mode = 1` (LQR), pendulum held near upright by hand, so you test balancing alone.
   - The full swing-up.
   - `stab_mode = 2` and `stab_mode = 3`, for the benchmarking table.

### 3.2 Hardware improvements (most useful first)
1. **Lower-backlash, lower-friction actuator.** Backlash is the one thing software can't cancel. Options: a GA25-370 with a lower gear ratio, a planetary or "zero-backlash" gearbox, or best, a direct-drive gimbal BLDC or a coreless DC motor.
2. **Better motor driver.** Replace an L298N-type bridge with a MOSFET driver (TB6612FNG, DRV8871, BTS7960). It loses far less voltage and is more linear. Raise the PWM to ~20 kHz (ESP32 LEDC supports this) so the motor is quieter and current ripple is lower.
3. **Stiff 12 V supply** with enough current for stall (≈ 4–5 A). Check that the voltage doesn't sag during swing-up.
4. **Pendulum design.** A slightly heavier and longer pendulum (e.g., 50–100 g with its centre of mass 80–120 mm from the pivot) has a slower unstable pole. That makes it easier to balance, and encoder friction and cable drag matter less. If you change it, update the CAD mass properties and re-run the parameter script.
5. **Cable management.** The pendulum encoder rides on the arm, so its cable drags and winds up. Use a slip ring, or a soft, light, strain-relieved cable plus the arm soft limit. Add mechanical end stops for the demo.
6. **Rigid mounting.** Clamp the base to the table, tighten every set screw (flats on the D-shaft) and remove any coupling play. The hex brass coupling and the motor shaft are common sources of slop.
7. **Faster, cleaner sensing.** Run the controller at 2 ms (the ESP32 can easily). If you can, use a higher-resolution arm encoder (motor-side encoder × gear ratio), or estimate velocity with a Luenberger/Kalman observer from the linear model instead of differencing.

### 3.3 Controller items still open
The hardware PID, pole placement, swing-up limit, Safe_Stop and External mode with the live dashboard are now done in the fixed model (§2.1). These are still open:
- **Digital twin in the dashboard.** The Simscape model can't run on the ESP32, so the animation has to run on the PC from the streamed θ0/θ1. One option: a small host-side MATLAB figure or Simulink 3D Animation driven by the External mode signals.
- **A hardware e-stop input.** The dashboard Motor_Enable switch only works while the USB link is up. A push button on a free GPIO that forces Safe_Stop (or simply cuts the motor supply) is still needed for the demo.
- **Logging for the report.** In the Simulink Data Inspector, turn on recording of the test-point signals during Monitor & Tune, then export the runs for the sim-vs-experiment plots.
