% =========================================================================
% furuta_params_tuned.m - settings for Furuta_Pendulum_Control_tuned.slx ONLY
% Loads the working parameter file, then overrides the hardware gains.
% furuta_params_analysis_final.m (used by the working "_fixed" model) is NOT
% changed, so the working model keeps behaving exactly as before.
%
% Tuned on a rig model identified from hardware/data/hw_run.mat (2026-12-17):
%   arm breakaway voltage 3.6-6 V (was assumed 1.5 V), running friction ~1 V
% =========================================================================
furuta_params_analysis_final;

% --- stabilizer gains on [arm error, theta1, dtheta0, dtheta1 (, integral)]
K_lqr_hw = [-2.0, 31, -1.5, 1.9];        % working model: [-1.5 32 -1.2 1.1]
K_pp_hw  = [-1.5, 28, -1.3, 1.6];        % working model: [-0.9 25 -1.0 1.0]
K_pid_hw = [-1.5, 29, -1.4, 1.7, -0.3];  % working model: [-1.0 26 -1.0 1.0 -0.4]

% --- arm friction compensation (added to the command, volts)
fric_scale = 1;      % 0 = off ... 1 = tuned. Live slider on the dashboard.
                     % Arm buzzes -> lower it; arm sticks then jumps -> raise it.
V_fric_run = 0.8;    % while the arm is moving
V_fric_brk = 2.8;    % while the arm is still (deliberately below the real 3.6-6 V)
w_fric     = 3;      % arm speed over which it fades from brk to run (rad/s)
u_fric     = 0.5;    % smoothing around zero command (V)

% --- swing-up (pumps energy in step with the pendulum)
V_sw_max = 6.2;      % swing-up voltage before friction compensation (V)
G_rig    = 208;      % measured m*g*l/J of the pendulum (1/s^2)
E_sw_ref = 50;       % target energy above upright, divided by J (1/s^2)
k_sw_E   = 0.26;     % energy error -> voltage
k_sw_arm = 2.2;      % pulls the arm back towards 0 (V/rad)
