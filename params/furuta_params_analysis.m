% =========================================================
% furuta_params.m — Unified Team Parameters & State-Space Script
% =========================================================
clear; clc;

g = 9.81;     % Gravity acceleration (m/s^2)
k = 1e-9;     % g.mm^2 -> kg.m^2

%% ---------------- Pendulum (steel rod.ipt) ----------------
m1_g   = 118.404555;                       % mass (g)
xc     = 121.843715;  yc = -17.204860;  zc = -68.279103;   % COM (mm)
Ixx_SW = 1114268.653785;                   % about pivot axis (g.mm^2)
Iyy_SW = 2908129.398590;                   % (g.mm^2)
Lzz_SW = 127046.0;                         % about COM, Z-parallel (g.mm^2)
Lxx_SW = 527213.759057;                    % about COM, X-parallel (g.mm^2)
Pxy_SW = -278247.180483;                   % product of inertia (g.mm^2)
Pxz_SW = -1112953.06;                      % product of inertia (g.mm^2)

m1  = m1_g/1000;                    % [SW] Pendulum mass (kg)
L0  = xc/1000;                      % [SW] Motor axis -> plane of pendulum COM (m)
l1  = hypot(yc, zc)/1000;           % [SW] Pivot axis -> pendulum COM (m)
J1  = Lxx_SW*k;                     % [SW] Pendulum inertia about its COM (kg.m^2)

Izz_SW = Lzz_SW + m1_g*(xc^2 + yc^2);      % rod Izz about motor axis (g.mm^2)
Sxx    = (Iyy_SW + Izz_SW - Ixx_SW)/2;     % integral of x^2 dm (g.mm^2)
J1a = (Sxx - m1_g*xc^2)*k;          % [SW] Pendulum inertia about vertical axis through COM (kg.m^2)
Pc  = hypot(Pxy_SW, Pxz_SW)*k;      % [SW] Pendulum product of inertia (kg.m^2)
b1  = 0.0005;                       % Pendulum joint friction (N.m.s/rad)

%% ---------------- Arm / rotating hub ----------------
m_asm_g = 411.082180;     % [SW] Assembly mass (g)
Izz_asm = 2651775.22;     % [SW] Assembly Izz at output coord. system (g.mm^2)

m_hub_g = 40.742824;      % [SW] (g)
J_hub   = 11998.879*k;    % [SW] Izz about motor axis (kg.m^2)
J_arm_SW = (Izz_asm - Izz_SW)*k;        % [SW] = 7.319e-4 kg.m^2
J_enc_flex = J_arm_SW - J_hub;          % encoder + flexible coupling part
m_enc_flex_g = m_asm_g - m1_g - m_hub_g;% = 251.9 g

N  = 1;                 % Gear ratio
Jm = 0;                 % Rotor inertia (kg.m^2)

J0 = J_arm_SW + N^2*Jm; % Arm inertia about motor axis (kg.m^2)
b0 = 0.001;             % Arm joint friction (N.m.s/rad)

%% ---------------- Linearized mass matrix at upright --------------------
M11 = J0 + m1*L0^2 + J1a;   % = J0 + pendulum Izz about motor axis
M22 = J1 + m1*l1^2;         % = Ixx_SW (pendulum about pivot axis)
M12 = Pc;                   % coupling term

%% ---------------- Linearized model about upright (theta_1 = 0) -----------
% State vector x = [theta_0, theta_1, theta_0_dot, theta_1_dot]^T
% Input u = Motor Torque (tau)
E = M11*M22 - M12^2;

A32 =  (M12 * m1 * g * l1) / E;
A33 = -b0 * M22 / E;
A34 = -b1 * M12 / E;

A42 =  (M11 * m1 * g * l1) / E;
A43 = -b0 * M12 / E;
A44 = -b1 * M11 / E;

A = [  0,   0,   1,   0;
       0,   0,   0,   1;
       0, A32, A33, A34;
       0, A42, A43, A44 ];

B = [ 0;
      0;
      M22 / E;
      M12 / E ];

C = eye(4);
D = zeros(4, 1);

sys_linear = ss(A, B, C, D);

%% ---------------- Simulation & Simscape Link Variables ----------------
m0 = (m_asm_g - m1_g) / 1000;   % Arm mass without pendulum rod [kg]
l0 = L0 / 2;                    % Arm CoM distance [m]
L1 = 2 * l1;                    % Total pendulum rod length [m]

theta0_init  = 0;               % Initial arm angle [rad]
dtheta0_init = 0;               % Initial arm angular velocity [rad/s]
theta1_init  = deg2rad(180);     % Initial pendulum angle (10 deg) [rad]
dtheta1_init = 0;               % Initial pendulum angular velocity [rad/s]



%% ---------------- Phase 2: 3 Controllers Design ----------------
% 1. LQR Controller
% Q penalizes state errors: [theta0, theta1, dtheta0, dtheta1]
% R penalizes motor torque effort (u)
Q = diag([1, 50, 0.1, 1]);
R = 1;
K_lqr = lqr(A, B, Q, R);

% 2. Pole Placement Controller
desired_poles = [-3 + 2j, -3 - 2j, -10, -12];
K_pp = place(A, B, desired_poles);

% Select active controller for Simulink (switch between K_lqr and K_pp)
K = K_lqr;
% Controller selector: 1 = LQR, 2 = Pole Placement, 3 = PID
%ctrl_mode = 1;
disp('LQR Gain K_lqr ='); disp(K_lqr);
disp('Pole Placement Gain K_pp ='); disp(K_pp);



%% ---------------- Phase 3: Swing up controller Design ----------------
k_swing = 20;
ctrl_mode = 4;