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
| **New model `Furuta_Pendulum_Control_fixed.slx`**, generated by `apply_hardware_fixes.m` (original kept) | `hardware/` |
| ↳ InitFcn loads the final parameters before every build, so no stale gains | |
| ↳ 30 Hz low-pass filter on both encoder velocities | encoder subsystems |
| ↳ Motor dead-zone compensation `u + V_dz·tanh(u/0.25)`, then saturation | `motor_drive` |
| ↳ Pendulum zero trim `Bias = pi − th1_offset` | `State_Assembler` |
| ↳ Enable flag `hw_enable` plus arm soft limit (motor off when \|θ0\| > `th0_limit` = 160°) | root |
| New hardware constants `Ts_hw, fc_vel, a_vel, V_dz, th1_offset, th0_limit, hw_enable` | `params/furuta_params_analysis_final.m` §8 |

Effect, same test as above:

| Scenario | RMS θ1 | max \|θ0\| | chatter |
|---|---|---|---|
| Hardware as it was | 3.25° | 89.5° | 5.47 V |
| + filtered velocity only | 4.08° | 104.8° | 2.56 V |
| + dead-zone compensation | **1.37°** | 68.5° | 4.72 V |
| + encoder zero calibrated (0.1°) | 1.62° | **50.0°** | 4.67 V |
| Option: arm-tight LQR `Q = diag(20,100,0.1,2), R = 0.1` | 5.13° | **29.1°** | 3.96 V |

The filter alone halves the voltage noise but adds lag, so it has to be paired with dead-zone compensation. **Lowering the LQR gains to reduce noise makes things worse**: friction then dominates. That was tested and rejected. Use the arm-tight LQR if cables or end stops limit the arm's travel.

> ⚠ These results assume V_dz = 1.5 V, pendulum friction 2×10⁻⁴ N·m and a 1° zero error. **Measure them on your rig (§3.1)** and put the values in `furuta_params_analysis_final.m` §8 and at the top of `hardware_gap_study.m`. Compensation set too high will make the arm chatter, so start at 70–80% of the measured dead zone.

`Furuta_Pendulum_Control_fixed.slx` was generated and checked for wiring, but it has **not** been built or run on the ESP32 here.

## 3. What to do on the hardware

### 3.1 Measurements and checks (in this order)
1. **Signs.** With `hw_enable = 0`, rotate the arm by hand: θ0 must increase in the direction a **positive** voltage turns it. (Apply +2 V open loop to check which way that is.) Then tip the pendulum toward +θ0 and compare the sign of θ1 with the simulation. If anything is reversed, swap the encoder A/B pins or put a −1 gain in the block, never in the gains.
2. **Dead zone `V_dz`.** Ramp the voltage up slowly from 0 in each direction and note the voltage where the arm first moves. Average the two directions.
3. **Pendulum zero `th1_offset`.** Hold the pendulum exactly upright (use a square or spirit level) and read `theta1_wrapped`. That reading is `th1_offset`. Also power up with the pendulum hanging still, every time.
4. **Motor constants.** Re-identify Kt, Kb, Rm and the inertia with a voltage step test: measure arm speed and current, then fit. Remember the driver voltage drop: measure the actual voltage across the motor at PWM 255.
5. **Pendulum friction `b1`.** Free-decay test: let it swing from the bottom, log θ1, fit the decay, then compare with the simulation.
6. Re-run `analysis/hardware_gap_study.m` with the measured numbers, then build `Furuta_Pendulum_Control_fixed.slx`.

### 3.2 Hardware improvements (most useful first)
1. **Lower-backlash, lower-friction actuator.** Backlash is the one thing software can't cancel. Options: a GA25-370 with a lower gear ratio, a planetary or "zero-backlash" gearbox, or best, a direct-drive gimbal BLDC or a coreless DC motor.
2. **Better motor driver.** Replace an L298N-type bridge with a MOSFET driver (TB6612FNG, DRV8871, BTS7960). It loses far less voltage and is more linear. Raise the PWM to ~20 kHz (ESP32 LEDC supports this) so the motor is quieter and current ripple is lower.
3. **Stiff 12 V supply** with enough current for stall (≈ 4–5 A). Check that the voltage doesn't sag during swing-up.
4. **Pendulum design.** A slightly heavier and longer pendulum (e.g., 50–100 g with its centre of mass 80–120 mm from the pivot) has a slower unstable pole. That makes it easier to balance, and encoder friction and cable drag matter less. If you change it, update the CAD mass properties and re-run the parameter script.
5. **Cable management.** The pendulum encoder rides on the arm, so its cable drags and winds up. Use a slip ring, or a soft, light, strain-relieved cable plus the arm soft limit. Add mechanical end stops for the demo.
6. **Rigid mounting.** Clamp the base to the table, tighten every set screw (flats on the D-shaft) and remove any coupling play. The hex brass coupling and the motor shaft are common sources of slop.
7. **Faster, cleaner sensing.** Run the controller at 2 ms (the ESP32 can easily). If you can, use a higher-resolution arm encoder (motor-side encoder × gear ratio), or estimate velocity with a Luenberger/Kalman observer from the linear model instead of differencing.

### 3.3 Controller items still to do
- Replace the hardware `PID Controller` block (P = 0.8, I = 0.2, D = 0.08 on θ1 only) with the simulated 5-state law: Gain `-K_pid` on [θ0 − th0_ref, θ1, dθ0, dθ1, ∫(θ0 − th0_ref)]. Reuse the wiring that `archive/fix_pid_final.m` built in the phase-3 model, including the integrator reset on entering Stabilization.
- Retune pole placement for the voltage domain. Faster dominant poles, e.g. `[-6±4j, -15, -20]`, give a θ1 gain closer to the LQR's. Check the result in `hardware_gap_study.m`.
- Reduce `k_swing` (or saturate the swing-up voltage at ~6–7 V) so swing-up doesn't hit full voltage. Add the dead-zone compensation to swing-up too, and replace the one-direction 5 V kick with a short alternating pulse.
- Add a **Safe_Stop** state to the Stateflow chart (|θ0| > limit or a manual stop puts it in mode 0, V = 0), as the project brief requires.
- Turn on **External mode** (XCP over serial/Wi-Fi) for the live dashboard and digital twin, and log θ0, θ1, V and mode for the sim-vs-experiment plots.
- Make the Simscape model more realistic by adding a dead zone or Coulomb friction (*Rotational Friction* block) and encoder quantization blocks. Then the "simulation vs actual" comparison in the report can be shown in Simulink too.
