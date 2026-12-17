function R = hardware_gap_study(makePlots)
% =========================================================================
% hardware_gap_study.m  -  WHY the hardware is worse than the simulation
%
% Simulates the upright LQR stabilization on the NONLINEAR Furuta model
% (final hardware parameters) and adds the real-world effects one at a time,
% exactly as they exist in hardware/Furuta_Pendulum_Control.slx:
%   - 5 ms fixed-step controller (ESP32, FixedStepDiscrete, Ts = 0.005)
%   - encoder quantization (224 PPR x4 arm, 600 PPR x4 pendulum)
%   - velocities from a raw Discrete Derivative (backward difference)
%   - gear-motor dead zone / Coulomb friction, pendulum-encoder friction
%   - pendulum encoder zero offset (encoder zeroed by hand at power-up)
%   - 8-bit PWM
% Then applies the software fixes one at a time.
%
% Test: start 3 deg from upright, tap the pendulum (+1 rad/s) at t = 5 s.
% Values marked (ASSUMED) are not measured yet - measure them (see
% docs/Hardware_vs_Simulation_Analysis.md) and put the real numbers here.
% =========================================================================
if nargin < 1, makePlots = true; end
furuta_params_analysis_final;                      % A, B, K_lqr, V_max, M11 ...
J1a_ = Lzz_SW * k;
P = struct('M11',M11,'M22',M22,'M12',M12,'Js',M22 - J1a_,'mgl',m1*g*l1, ...
           'b0',b0_eff,'b1',b1,'Kv',Kt/Rm);

% ---------------- hardware non-idealities (ASSUMED values) ---------------
Vdz     = 1.5;        % (ASSUMED) motor+gearbox dead zone [V]  -> Coulomb torque Kv*Vdz
tau_c1  = 2e-4;       % (ASSUMED) pendulum encoder bearing Coulomb friction [N.m]
off_deg = 1.0;        % (ASSUMED) pendulum encoder zero error [deg]
Ts_orig = 0.005;      % original hardware model fixed step [s]
cnt0    = 4*224;  cnt1 = 4*600;   % counts / rev

% ---------------- optional "arm-tight" LQR -------------------------------
% Same pendulum gain, 3x stiffer arm: trades ~3 deg more pendulum wobble for
% half the arm wandering (useful if cables / end-stops limit theta0).
% NOTE: LOWERING the gains to fight noise makes things WORSE on hardware -
% friction then dominates (checked: wobble 3 -> 5.5 deg).
K_arm = lqrd(A, B, diag([20, 100, 0.1, 2]), 0.1, Ts_hw);

% ---------------- scenarios (cumulative) ---------------------------------
%  name, Ts, quant, Vdz, tau_c1, offset, velFilt_Hz, dzScale, dzEps, dly, K
S = {
 'Ideal (= Simulink phase 3)',                0,       0, 0,   0,      0,       0,  0,          0.25, 0, K_lqr
 '+ 5 ms sampling + 1-step delay',            Ts_orig, 0, 0,   0,      0,       0,  0,          0.25, 1, K_lqr
 '+ encoder quantization, raw d/dt',          Ts_orig, 1, 0,   0,      0,       0,  0,          0.25, 1, K_lqr
 '+ motor dead zone & friction',              Ts_orig, 1, Vdz, tau_c1, 0,       0,  0,          0.25, 1, K_lqr
 '+ 1 deg encoder offset  (= HARDWARE)',      Ts_orig, 1, Vdz, tau_c1, off_deg, 0,  0,          0.25, 1, K_lqr
 '5ms LPF + aggressive DZ (old fix)',         Ts_orig, 1, Vdz, tau_c1, off_deg, 30, 1.0,        0.25, 1, K_lqr
 'FIX 1: 2ms discrete LQR + 30Hz LPF',        Ts_hw,   1, Vdz, tau_c1, off_deg, 30, 0,          V_dz_eps, 1, K_lqr_hw
 'FIX 2: + gentle DZ comp (0.85x, eps 0.35)', Ts_hw,   1, Vdz, tau_c1, off_deg, 30, V_dz_scale, V_dz_eps, 1, K_lqr_hw
 'FIX 3: + offset calibrated (0.1 deg)',      Ts_hw,   1, Vdz, tau_c1, 0.1,     30, V_dz_scale, V_dz_eps, 1, K_lqr_hw
 'OPTION: FIX 3 with arm-tight LQR',          Ts_hw,   1, Vdz, tau_c1, 0.1,     30, V_dz_scale, V_dz_eps, 1, K_arm
};

dt = 2.5e-4;  T = 10;  t = (0:dt:T).';  n = numel(t);
fprintf('\n%-40s | %4s | %9s | %9s | %7s | %9s | %6s\n', 'Scenario', 'Up?', 'RMS th1', 'max|th0|', 'RMS V', 'chatter', '%sat');
fprintf('%s\n', repmat('-', 1, 100));
R = struct([]);
for s = 1:size(S,1)
    [nm, Ts, qz, vdz, tc1, off, fc, dzs, dze, dly, K] = S{s,:};
    x = [0; deg2rad(3); 0; 0];
    X = zeros(n,4); V = zeros(n,1);
    every = max(1, round(Ts/dt));
    prev = []; vf = [0 0]; Vk = 0; u_buf = zeros(1, dly + 1);
    a = 0; if fc > 0, a = exp(-2*pi*fc*Ts); end
    for i = 1:n
        if abs(t(i) - 5) < dt/2, x(4) = x(4) + 1.0; end          % tap disturbance
        if mod(i-1, every) == 0                                   % ---- controller tick
            th = x(1:2) + [0; deg2rad(off)];
            if qz
                th = [round(th(1)*cnt0/(2*pi)) * 2*pi/cnt0;
                      round(th(2)*cnt1/(2*pi)) * 2*pi/cnt1];
            end
            if Ts == 0
                w = x(3:4).';
            else
                if isempty(prev), prev = th; end
                wr = ((th - prev) / Ts).';  prev = th;            % Discrete Derivative
                vf = a*vf + (1-a)*wr;  w = vf;                    % optional low-pass
            end
            u = -K * [th; w.'];
            if dzs > 0, u = u + (dzs*vdz)*tanh(u/dze); end        % dead-zone compensation
            u = min(max(u, -V_max), V_max);
            if Ts > 0, u = sign(u) * round(abs(u)/V_max*255) * V_max/255; end   % 8-bit PWM
            u_buf = [u_buf(2:end), u];
            Vk = u_buf(1);
        end
        X(i,:) = x.'; V(i) = Vk;
        f = @(z) furuta_rhs(z, Vk, P, vdz, tc1);
        k1 = f(x); k2 = f(x + dt/2*k1); k3 = f(x + dt/2*k2); k4 = f(x + dt*k3);
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        if abs(x(2)) > pi/2, X(i+1:end,:) = NaN; V(i+1:end) = NaN; break; end
    end
    up   = all(abs(X(~isnan(X(:,2)),2)) < deg2rad(30)) && ~any(isnan(X(:,2)));
    late = t > 2 & t < 5 & ~isnan(X(:,2));                       % steady window before tap
    r.name = nm; r.up = up; r.t = t; r.X = X; r.V = V;
    r.rms_th1 = rad2deg(sqrt(mean(X(late,2).^2)));
    r.max_th0 = rad2deg(max(abs(X(:,1))));
    r.rms_V   = sqrt(mean(V(~isnan(V)).^2));
    Vs = V(1:every:end); Vs = Vs(~isnan(Vs));
    r.chatter = sqrt(mean(diff(Vs).^2));                         % volts per controller tick
    r.sat     = 100*mean(abs(Vs) >= V_max - 1e-6);
    R = [R, r]; %#ok<AGROW>
    fprintf('%-40s | %4s | %7.2f d | %7.1f d | %6.2f V | %7.2f V | %5.1f\n', nm, ...
        ternary(up,'yes','NO'), r.rms_th1, r.max_th0, r.rms_V, r.chatter, r.sat);
end
fprintf('\nK_lqr (current) = %s\nK_arm (option)  = %s\n', mat2str(K_lqr,3), mat2str(K_arm,3));

if makePlots
    pick = [1 5 9];
    fig = figure('Name','Simulation vs hardware effects','Position',[100 100 1000 800]);
    lbl = {'\theta_1 (deg)','\theta_0 (deg)','Motor voltage (V)'};
    for p = 1:3
        subplot(3,1,p); hold on; grid on;
        for j = pick
            if p < 3, y = rad2deg(R(j).X(:,3-p)); else, y = R(j).V; end
            plot(R(j).t, y, 'LineWidth', 1.1, 'DisplayName', R(j).name);
        end
        ylabel(lbl{p});
    end
    subplot(3,1,1); legend('Location','best'); title('Upright LQR: ideal sim vs realistic hardware vs fixed');
    subplot(3,1,3); xlabel('Time (s)');
    out = fullfile(fileparts(mfilename('fullpath')), '..', 'docs', 'figures');
    if ~exist(out,'dir'), mkdir(out); end
    exportgraphics(fig, fullfile(out, 'hardware_gap_study.png'), 'Resolution', 130);
end
end

% ---------------- nonlinear Furuta model, voltage input ------------------
function dx = furuta_rhs(x, V, P, Vdz, tau_c1)
    t1 = x(2); w0 = x(3); w1 = x(4); s = sin(t1); c = cos(t1);
    M  = [P.M11 + P.Js*s^2, -P.M12*c; -P.M12*c, P.M22];
    tf0 = P.Kv*Vdz * tanh(w0/0.02);              % gearbox stiction ~ dead zone of Vdz volts
    tf1 = tau_c1   * tanh(w1/0.02);
    rhs = [P.Kv*V - P.b0*w0 - tf0 - P.M12*s*w1^2 - 2*P.Js*s*c*w0*w1;
           -P.b1*w1 - tf1 + P.Js*s*c*w0^2 + P.mgl*s];
    dx = [w0; w1; M\rhs];
end

function o = ternary(c, a, b), if c, o = a; else, o = b; end, end
