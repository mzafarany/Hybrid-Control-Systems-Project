% =========================================================================
% Furuta Pendulum - Unified Optimal Model & Controller Design (Phases 1 & 2)
%   Input  : u = Motor Voltage V (Volts, saturated at +/- 10.8 V)
%   States : x = [theta0; theta1; theta0_dot; theta1_dot]
%            theta0 = arm angle (rad), theta1 = pendulum angle (0 = UPRIGHT)
% =========================================================================
clear; clc; close all;

g = 9.81;                           % Gravitational acceleration (m/s^2)
k = 1e-9;                           % Conversion: g.mm^2 -> kg.m^2

%% ======================= 1) PARAMETERS ==================================
% ---- Estimated DC Motor Parameters (Output Shaft, 224 PPR) ----
Rm        = 2.5372;                 % Armature resistance (Ohm)
Lm        = 1.0935e-4;              % Armature inductance (H)
Kt        = 0.0221;                 % Torque constant at output shaft (N.m/A)
Kb        = 0.0304;                 % Back-EMF constant at output shaft (V.s/rad)
Jm        = 2.3453e-4;              % Motor + gearbox inertia (kg.m^2)
Dm        = 0.0032;                 % Motor + gearbox viscous damping (N.m.s/rad)
N         = 1;                      % Effective gear ratio (estimated at output shaft)
V_max     = 10.8;                   % Measured max motor voltage from AVO (V)

% ---- Pendulum Parameters (SolidWorks) ----
m1_g   = 118.404555;
xc     = 121.843715;  yc = -17.204860;  zc = -68.279103;    % COM (mm)
Ixx_SW = 1114268.653785;  Iyy_SW = 2908129.398590;
Lzz_SW = 127046.0;        Lxx_SW = 527213.759057;
Pxy_SW = -278247.180483;  Pxz_SW = -1112953.06;

m1     = m1_g / 1000;                                       % Pendulum mass (kg)
L0     = xc / 1000;                                         % Arm length (m)
l1     = hypot(yc, zc) / 1000;                              % Pivot -> COM (m)
J1     = Lxx_SW * k;                                        % Pendulum Ixx about COM (kg.m^2)
Izz_SW = Lzz_SW + m1_g * (xc^2 + yc^2);                     % Rod Izz about motor axis (g.mm^2)
Sxx    = (Iyy_SW + Izz_SW - Ixx_SW) / 2;
J1a    = (Sxx - m1_g * xc^2) * k;                           % Pendulum Izz about COM (kg.m^2)
Pc     = hypot(Pxy_SW, Pxz_SW) * k;                         % Product of inertia (kg.m^2)
b1     = 5e-4;                                              % Pendulum pivot damping (N.m.s/rad)

% ---- Arm / Hub Parameters (SolidWorks) ----
m_asm_g  = 411.082180;
Izz_asm  = 2651775.22;
J_arm_SW = (Izz_asm - Izz_SW) * k;                          % Arm + encoder + coupling (kg.m^2)
b0_ext   = 0.0;                                             % Extra bearing friction

% ---- Combined Electromechanical & Mass-Matrix Terms ----
J0    = J_arm_SW + (N^2) * Jm;                              % Total arm-axis inertia (kg.m^2)
b0    = (N^2) * Dm + b0_ext;                                % Mechanical damping (N.m.s/rad)
b_emf = (N^2 * Kt * Kb) / Rm;                               % Back-EMF damping (N.m.s/rad)
b_eq  = b0 + b_emf;                                         % Equivalent arm damping (N.m.s/rad)
Kv    = (N * Kt) / Rm;                                      % Voltage-to-torque gain (N.m/V)

M11 = J0 + m1 * L0^2 + J1a;
M22 = J1 + m1 * l1^2;
M12 = Pc;
Js  = M22 - J1a;
E   = M11 * M22 - M12^2;

P = struct('M11',M11,'M22',M22,'M12',M12,'Js',Js,'m1',m1,'l1',l1, ...
           'g',g,'b_eq',b_eq,'b1',b1,'Kv',Kv);

%% ======================= 2) LINEAR STATE-SPACE (INPUT = VOLTAGE V) ======
% Upright equilibrium (theta1 = 0)
A = [ 0, 0,                  1,               0;
      0, 0,                  0,               1;
      0, M12*m1*g*l1/E,     -b_eq*M22/E,     -b1*M12/E;
      0, M11*m1*g*l1/E,     -b_eq*M12/E,     -b1*M11/E ];
B = [ 0; 0; Kv*M22/E; Kv*M12/E ];
C = eye(4);
D = zeros(4, 1);
sys_up = ss(A, B, C, D);

% Hanging equilibrium (theta1 = pi)
Mh = [M11, M12; M12, M22];
Ah = [zeros(2), eye(2);
      Mh\[0, 0; 0, -m1*g*l1],  Mh\diag([-b_eq, -b1])];
Bh = [0; 0; Mh\[Kv; 0]];

%% ======================= 3) OPEN-LOOP VALIDATION ========================
T_ol   = 5;
tt     = (0:0.001:T_ol).';
odeopt = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);

% (a) Hanging release (10 deg from bottom -> stable damped oscillation)
x0h = [0; pi - deg2rad(10); 0; 0];
[~, Xh] = ode45(@(t,x) furuta_nl_volt(t, x, 0, P), tt, x0h, odeopt);
Xh_lin  = lsim(ss(Ah, Bh, eye(4), 0), zeros(size(tt)), tt, x0h - [0; pi; 0; 0]);
Xh_lin(:,2) = Xh_lin(:,2) + pi;

% (b) Upright release (1 deg from top -> unstable fall)
x0u = [0; deg2rad(1); 0; 0];
tu  = (0:0.001:1.5).';
[~, Xu] = ode45(@(t,x) furuta_nl_volt(t, x, 0, P), tu, x0u, odeopt);
Xu_lin  = lsim(sys_up, zeros(size(tu)), tu, x0u);

% Frequency check (hanging)
f_lin = max(abs(imag(eig(Ah)))) / (2*pi);
th1h  = Xh(:,2) - mean(Xh(:,2));
NF    = numel(th1h); F_fft = abs(fft(th1h)); fr = (0:NF-1).' / (NF*0.001);
[~, iF] = max(F_fft(2:floor(NF/2))); f_nl = fr(iF+1);
fprintf('Hanging frequency: Nonlinear = %.2f Hz | Linear = %.2f Hz\n', f_nl, f_lin);

figure('Name', 'Open-Loop Validation (V = 0)');
subplot(2,1,1);
plot(tt, rad2deg(Xh(:,2)), 'b', tt, rad2deg(Xh_lin(:,2)), 'r--', 'LineWidth', 1.2); grid on;
title('Hanging (\theta_1 = 180^\circ): Stable Damped Oscillation');
ylabel('\theta_1 (deg)'); legend('Nonlinear', 'Linear');
subplot(2,1,2);
plot(tu, rad2deg(Xu(:,2)), 'b', tu, rad2deg(Xu_lin(:,2)), 'r--', 'LineWidth', 1.2); grid on;
title('Upright (\theta_1 = 0^\circ): Open-Loop Unstable'); ylim([-200 200]);
xlabel('Time (s)'); ylabel('\theta_1 (deg)'); legend('Nonlinear', 'Linear');

%% ======================= 4) STABILITY, CTRB & OBSV ======================
C_meas = [1 0 0 0; 0 1 0 0];        % Measured encoder outputs [theta0; theta1]
Co = ctrb(A, B);
Ob = obsv(A, C_meas);

fprintf('\n--- Stability & Structural Properties ---\n');
fprintf('Open-loop eigenvalues (Upright):'); disp(eig(A).');
fprintf('Open-loop eigenvalues (Hanging):'); disp(eig(Ah).');
fprintf('Rank(Co) = %d / 4 | Rank(Ob) = %d / 4\n', rank(Co), rank(Ob));

%% ======================= 5) CONTROLLER DESIGN (OUTPUT = VOLTS) ==========
% ---- (i) PID on pendulum angle: V = -(Kp*th1 + Ki*int(th1) + Kd*th1_dot)
% ---- (i) Dual-Loop PID (Pendulum) + PD (Arm) ----
% Inner loop balances theta_1; outer loop (negative gains) centers theta_0
Kp1 = 95;   Ki1 = 20;   Kd1 = 10.0;     % Pendulum PID gains
Kp0 = -6.0;             Kd0 = -4.5;     % Arm PD gains (opposite sign)

Aa    = [A, zeros(4,1); 0 1 0 0 0];
Ba    = [B; 0];
K_pid = [Kp0, Kp1, Kd0, Kd1, Ki1];

% ---- (ii) Configurable Pole Placement ----
OS_pct       = 5;                  % Desired % Overshoot
Ts_des       = 2;                 % Desired Settling Time (s)
non_dom_mult = [4, 5];              % Fast non-dominant pole multipliers

OS    = OS_pct / 100;
zeta  = -log(OS) / sqrt(pi^2 + log(OS)^2);
sigma = 4 / Ts_des;
wn    = sigma / zeta;
wd    = wn * sqrt(1 - zeta^2);
P_des = [-sigma + 1i*wd, -sigma - 1i*wd, -non_dom_mult(1)*sigma, -non_dom_mult(2)*sigma];
K_pp  = place(A, B, P_des);

% ---- (iii) LQR (Voltage-Domain Weights) ----
Q_lqr = diag([10, 100, 1, 1]);
R_lqr = 0.1;                        % Tuned to keep peak voltage near +/- 10.8 V
K_lqr = lqr(A, B, Q_lqr, R_lqr);

fprintf('\n--- Controller Gains (Voltage Input) & Closed-Loop Poles ---\n');
fprintf('PID : Kp=%.1f, Ki=%.1f, Kd=%.2f\n', Kp_pid, Ki_pid, Kd_pid); disp(eig(Aa - Ba*K_pid).');
fprintf('PP  : K = [%s]\n', num2str(K_pp, '%.3f ')); disp(eig(A - B*K_pp).');
fprintf('LQR : K = [%s]\n', num2str(K_lqr, '%.3f ')); disp(eig(A - B*K_lqr).');

%% ======================= 6) NONLINEAR SIMULATION & BENCHMARKING =========
x0 = [0; deg2rad(10); 0; 0];        % 10 deg initial pendulum offset
tc = (0:0.002:5).';
satV = @(v) min(max(v, -V_max), V_max);

ctrls = { 'PID', @(x) satV(-K_pid * x),      true;
          'PP',  @(x) satV(-K_pp  * x(1:4)), false;
          'LQR', @(x) satV(-K_lqr * x(1:4)), false };

fprintf('\n%-5s | %8s | %8s | %8s | %8s | %8s | %8s | %9s\n', ...
    'Ctrl', 'Ts (s)', 'Peak V', 'RMS V', 'IAE', 'ISE', 'ITAE', 'End th0');
fprintf('%s\n', repmat('-', 1, 80));

figure('Name', 'Closed-Loop Nonlinear Comparison (Voltage Saturated +/- 10.8V)');
for i = 1:3
    nm = ctrls{i,1}; ctl = ctrls{i,2}; aug = ctrls{i,3};
    if aug
        f = @(t,z) [furuta_nl_volt(t, z(1:4), ctl(z), P); z(2)];
        [~, X] = ode45(f, tc, [x0; 0], odeopt);
    else
        [~, X] = ode45(@(t,x) furuta_nl_volt(t, x, ctl(x), P), tc, x0, odeopt);
    end
    
    V_log = arrayfun(@(j) ctl(X(j,:).'), 1:numel(tc)).';
    idx   = find(abs(rad2deg(X(:,2))) > 0.5, 1, 'last');
    ts    = 0; if ~isempty(idx), ts = tc(idx); end
    
    IAE  = trapz(tc, abs(X(:,2)));
    ISE  = trapz(tc, X(:,2).^2);
    ITAE = trapz(tc, tc .* abs(X(:,2)));
    
    fprintf('%-5s | %8.2f | %8.2f | %8.2f | %8.4f | %8.5f | %8.4f | %8.1f deg\n', ...
        nm, ts, max(abs(V_log)), rms(V_log), IAE, ISE, ITAE, rad2deg(X(end,1)));
    
    subplot(3,1,1); hold on; plot(tc, rad2deg(X(:,2)), 'LineWidth', 1.3, 'DisplayName', nm);
    subplot(3,1,2); hold on; plot(tc, rad2deg(X(:,1)), 'LineWidth', 1.3, 'DisplayName', nm);
    subplot(3,1,3); hold on; plot(tc, V_log,           'LineWidth', 1.3, 'DisplayName', nm);
end

subplot(3,1,1); grid on; ylabel('\theta_1 (deg)'); legend; title('10^\circ Initial Pendulum Angle (Nonlinear + Voltage Saturation)');
subplot(3,1,2); grid on; ylabel('\theta_0 (deg)');
subplot(3,1,3); grid on; ylabel('Voltage V (V)'); xlabel('Time (s)');
yline(V_max, 'k:'); yline(-V_max, 'k:');

%% ======================= LOCAL NONLINEAR MODEL ==========================
function dx = furuta_nl_volt(~, x, V, P)
    t1 = x(2); w0 = x(3); w1 = x(4);
    s = sin(t1); c = cos(t1);
    M = [P.M11 + P.Js*s^2,  -P.M12*c;
         -P.M12*c,           P.M22   ];
    % Motor voltage + back-EMF damping (b_eq = b0 + Kt*Kb/Rm)
    rhs = [ P.Kv*V - P.b_eq*w0 - P.M12*s*w1^2 - 2*P.Js*s*c*w0*w1;
           -P.b1*w1 + P.Js*s*c*w0^2 + P.m1*P.g*P.l1*s ];
    dx = [w0; w1; M\rhs];
end