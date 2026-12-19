# Tuning from the rig data (17 Dec run)

## What the log and video show
Source: `hardware/data/hw_run.mat` and the 17 Dec video.

1. **The arm sticks.** It needs about 4-6 V to start moving (1.5 V was assumed) and only about 1 V to keep moving. Dead-zone compensation was off (`V_dz_scale = 0`). The pendulum leans 5-8 deg before the arm reacts, then the arm jumps. This causes the bursts, the staircase arm motion and the wandering.
2. **The swing-up ignores the pendulum.** It sweeps the arm between +/-100 deg whatever the pendulum is doing. In the log it caught after 1.5 s, after 7.4 s, and not at all in 6.9 s.
3. **There is play or flex in the drive.** The pendulum reacts about 5 ms after the arm encoder moves.

## What the tuned model changes
| | Working `_fixed` | New `_tuned` |
|---|---|---|
| Friction compensation | off | 2.8 V when the arm is still, fading to 0.8 V when it moves |
| Swing-up | blind +/-100 deg sweep, 9.8 V | pushes in step with the pendulum, 6.2 V + compensation |
| LQR | [-1.5 32 -1.2 1.1] | [-2.0 31 -1.5 1.9] |
| PP | [-0.9 25 -1.0 1.0] | [-1.5 28 -1.3 1.6] |
| PID | [-1.0 26 -1.0 1.0 -0.4] | [-1.5 29 -1.4 1.7 -0.3] |
| Catch window | 0.38 rad, 5 rad/s, arm 8 rad/s | 0.32 rad, 7.5 rad/s, arm 11 rad/s |
| Arm return to 0 | 0.5 s | 1 s |

Settings are in `params/furuta_params_tuned.m`. The working model and its parameter file are unchanged.

## Predicted result (NOT yet run on the rig)
Simulated with 200 variations of a rig model fitted to the log. With the flashed LQR the model gives 4.5 deg wobble and 122 deg arm wander; the real rig gave 4.2 deg and 128 deg.

| | Working | Tuned |
|---|---|---|
| Balanced at the end of a 15 s run | 70 % | 98 % |
| Time until balanced for good (median) | 4.3 s | 0.8 s |

In a separate balancing test (100 variations, with two taps), LQR wobble fell from 4.3 to 1.9 deg and arm wander from 161 to 84 deg.
Re-check at any time, without the board: `test_on_rig_model`.

## Mechanical fixes first (motor supply off)
1. Clamp the base to a solid table. In the video it stands loose on a folding table.
2. Tighten the set screws and couplings on the motor, arm and pendulum. Remove any play you can feel by hand.
3. Support the pendulum encoder cable from above, with slack, so that it does not pull on the arm.
4. Turn the arm by hand through its whole range. If one spot is tighter, check alignment and grease the gearbox.

## Test procedure
1. Run `setup_project`, open `Furuta_Pendulum_Control_tuned`, then Monitor & Tune. Keep a hand on the motor supply.
2. Pendulum hanging still, arm in the middle. Set **Friction_Slider** to **0.5**, then Motor_Enable ON.
3. If it balances without buzzing, raise the slider to 0.75, then 1.0. Arm buzzes: lower it. Arm sticks and then jumps: raise it (max 1.25).
4. Put the best value in `fric_scale` in `params/furuta_params_tuned.m`.
5. Record 30 s per stabilizer in the Data Inspector and save it under a new file name.

## Going back
Open `Furuta_Pendulum_Control_fixed` and press Monitor & Tune. If that file is ever damaged, copy it and the parameter file from `backup/working_2026-12-17/`.

**Do not run `apply_hardware_fixes.m`.** It overwrites `_fixed.slx`, and it does not contain the swing-up and catch settings edited by hand in the model.
