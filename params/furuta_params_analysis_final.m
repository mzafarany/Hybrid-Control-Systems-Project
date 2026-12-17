% =========================================================
% Furuta Pendulum — Real Hardware Parameters (Voltage Input)
% =========================================================
clc;

g = 9.81;     % Gravity acceleration (m/s^2)
k = 1e-9;     % g.mm^2 -> kg.m^2

% 1. Real Motor Parameters (GA25-370)
Rm    = 2.5372;       % Armature resistance (Ohm)
Lm    = 1.0935e-4;    % Armature inductance (H)
Kt    = 0.0221;       % Torque constant at output shaft (N.m/A)
Kb    = 0.0304;       % Back-EMF constant at output shaft (V.s/rad)
Jm    = 2.3453e-4;    % Motor + gearbox inertia (kg.m^2)
Dm    = 0.0032;       % Motor + gearbox viscous damping (N.m.s/rad)
N     = 1;            % Effective gear ratio
V_max = 10.8;         % Measured max motor voltage (V)

% 2. Arm / Hub Group (from SolidWorks Mass Properties 1)
m_arm_g    = 222.65;          % Mass (g)
Izz_arm_SW = 74442.34;        % Izz about Coordinate System1 (g.mm^2)

m0       = m_arm_g / 1000;          % Arm hub mass (kg)
J_arm_SW = Izz_arm_SW * k;          % Arm hub inertia (kg.m^2)
J0       = J_arm_SW + N^2 * Jm;     % Total Arm + Motor inertia (kg.m^2)
b0       = Dm;                      % Arm joint mechanical damping (N.m.s/rad)

% 3. Pendulum Group (from SolidWorks Mass Properties 2)
m1_g   = 18.61;               % Mass (g)
xc     = 48.35;               % CoM X (mm)
yc     = 0.00;                % CoM Y (mm)
zc     = -14.04;              % CoM Z (mm)

Lxx_SW = 8788.34;             % About CoM, X-parallel (g.mm^2)
Lzz_SW = 3672.43;             % About CoM, Z-parallel (g.mm^2)
Ixx_SW = 12459.71;            % About CS1 X-axis (g.mm^2)
Izz_SW = 47183.11;            % About CS1 Z-axis (g.mm^2)
Ixz_SW = -16415.89;           % Product of inertia at CS1 (g.mm^2)

J_enc_shaft = 15 * 1e-7;      % Encoder shaft inertia: 15 g.cm^2 (kg.m^2)

m1  = m1_g / 1000;            % Pendulum mass (kg)
L0  = xc / 1000;              % Effective arm length (m)
l1  = abs(zc) / 1000;         % Pivot to pendulum CoM (m)
J1  = Lxx_SW * k + J_enc_shaft;
J1a = Lzz_SW * k;


% 4. Linearized Mass Matrix at Upright
M11 = J0 + Izz_SW * k;
M22 = Ixx_SW * k + J_enc_shaft;
M12 = abs(Ixz_SW) * k;
b1  = (6*M22)/2.25;                 % Pendulum bearing friction (N.m.s/rad)

% 5. Linearized State-Space (Input u = Voltage V)
b0_eff = Dm + (Kt * Kb) / Rm;
E = M11 * M22 - M12^2;

A32 =  (M12 * m1 * g * l1) / E;
A33 = -b0_eff * M22 / E;
A34 = -b1 * M12 / E;

A42 =  (M11 * m1 * g * l1) / E;
A43 = -b0_eff * M12 / E;
A44 = -b1 * M11 / E;

A = [  0,   0,   1,   0;
       0,   0,   0,   1;
       0, A32, A33, A34;
       0, A42, A43, A44 ];

B = (Kt / Rm) * [ 0;
                  0;
                  M22 / E;
                  M12 / E ];

C = eye(4);
D = zeros(4, 1);

sys_linear = ss(A, B, C, D);

% 6. Simscape Link & Initial Conditions
l0 = L0 / 2;
L1 = 0.070;

theta0_init  = 0;
dtheta0_init = 0;
theta1_init  = deg2rad(180);
dtheta1_init = 0;

% 7. Controllers (Output is Voltage in Volts)
Q = diag([1, 100, 0.1, 5]);
R = 0.1;
K_lqr = lqr(A, B, Q, R);

desired_poles = [-4 + 3j, -4 - 3j, -12, -15];
K_pp = place(A, B, desired_poles);

k_swing = 75000;
ctrl_mode = 4;
%% PID = state feedback on [arm error, theta1, dtheta0, dtheta1, integral of arm error]
Aa = [A, zeros(4,1); 1 0 0 0, 0];
Ba = [B; 0];
p_pid = [-8+6j, -8-6j, -20, -2.5+2j, -2.5-2j];
K_pid = place(Aa, Ba, p_pid);
Kp0 = K_pid(1); Kp1 = K_pid(2); Kd0 = K_pid(3); Kd1 = K_pid(4); Ki0 = K_pid(5);
disp('PID gain K_pid = [Kp0 Kp1 Kd0 Kd1 Ki0] ='); disp(K_pid);

% 8. Hardware implementation (used by hardware/Furuta_Pendulum_Control_fixed.slx)
%    See docs/Hardware_vs_Simulation_Analysis.md for how to measure each value.
Ts_hw      = 0.002;                     % controller sample time on the ESP32 (s)
fc_vel     = 20;                        % velocity low-pass cut-off (Hz)
a_vel      = exp(-2*pi*fc_vel*Ts_hw);   % 1st-order filter pole for d/dt of encoders
V_dz       = 1.5;                       % motor dead zone (V)  <-- MEASURE on your rig
V_dz_scale = 0;                      % gentle dead-zone comp without high-freq buzz
V_dz_eps   = 0.55;                      % wider tanh transition (V) to avoid gain spike at 0 V
th1_offset = 0;                         % pendulum encoder zero trim (rad) <-- MEASURE
th0_limit  = deg2rad(280);              % arm soft limit -> latched Safe_Stop (rad).
                                        % Swing-up needs up to ~205 deg of arm travel:
                                        % cables / end-stops must allow +/-240 deg.
hw_enable  = 0;                         % 0 = motor disabled at boot (safe), 1 = run

% Hardware-only controller settings (the simulation models do not use these)
stab_mode  = 1;                         % stabilizer used on the ESP32: 1 LQR, 2 PP, 3 PID
V_swing  = 9.8;                    % swing-up voltage limit (V) - faster pump without hitting rail
k_arm_sw   = [2 0];                     % arm-centering during swing-up [V/rad, V.s/rad]
                                        % (any arm DAMPING kills the energy pumping - keep 0)

% Discrete-time hardware controller gains at Ts_hw
% Measured rig acceleration per volt is ~1.75x the CAD model (45.4 vs 25.9 rad/s^2/V)
B_hw_scale = 1.30;
B_hw       = B_hw_scale * B;
sys_d_hw   = c2d(ss(A, B_hw, C, D), Ts_hw);
Q_lqr_hw   = diag([10, 45, 0.25, 0.03]);
R_lqr_hw   = 1.6;

% K_lqr_hw   = lqrd(A, B_hw, Q_lqr_hw, R_lqr_hw, Ts_hw);
K_lqr_hw = [-1.5, 32, -1.2, 1.1];

p_pp_hw    = [-3.5+2.5j, -3.5-2.5j, -10, -48];

%K_pp_hw    = place(sys_d_hw.A, sys_d_hw.B, exp(p_pp_hw * Ts_hw));
K_pp_hw    = [-0.9, 25.0, -1.0, 1.0];

Ad_pid_hw  = [sys_d_hw.A, zeros(4,1); Ts_hw, 0, 0, 0, 1];
Bd_pid_hw  = [sys_d_hw.B; 0];
p_pid_hw   = [-3.0+2.0j, -3.0-2.0j, -1.0, -10, -50];
%K_pid_hw   = place(Ad_pid_hw, Bd_pid_hw, exp(p_pid_hw * Ts_hw));
K_pid_hw   = [-1.0, 26.0, -1.0, 1.0, -0.4];
