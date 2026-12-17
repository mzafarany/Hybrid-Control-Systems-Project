function R = hardware_hybrid_study(cfgs, makePlots)
% =========================================================================
% hardware_hybrid_study.m  -  full HYBRID run (swing-up -> catch -> balance)
% as the ESP32 executes it, on the nonlinear Furuta model with hardware
% effects (5 ms sampling, encoder quantization, gear-motor dead zone and
% friction, encoder zero error, 8-bit PWM).
%
% Compares the ORIGINAL hardware logic (hardware/Furuta_Pendulum_Control.slx)
% with the FIXED one (hardware/Furuta_Pendulum_Control_fixed.slx) for each
% stabilizer (1 = LQR, 2 = pole placement, 3 = PID).
%
%   R = hardware_hybrid_study            % default comparison table + plot
%   R = hardware_hybrid_study(cfgs)      % your own configurations (see hw_cfg)
% =========================================================================
if nargin < 2, makePlots = true; end
furuta_params_analysis_final;                                   % gains + hardware constants
W = who; for i = 1:numel(W), prm.(W{i}) = eval(W{i}); end       % everything into a struct

if nargin < 1 || isempty(cfgs)
    cfgs = {struct('kind', 'original'), ...
            struct('kind', 'original', 'stab_mode', 3, 'K', {{[], [], [0 0.8 0 0.08 0]}}, ...
                   'name', 'ORIGINAL - PID block (P0.8 D0.08)')};   % I term ignored
    for sm = 1:3
        cfgs{end+1} = struct('kind', 'fixed', 'stab_mode', sm); %#ok<AGROW>
    end
end
% each entry: struct('kind','original'|'fixed', <any hw_cfg field to override>)
for i = 1:numel(cfgs)
    o = cfgs{i}; c = hw_cfg(prm, o.kind);
    for f = setdiff(fieldnames(o).', {'kind'}), c.(f{1}) = o.(f{1}); end
    if strcmp(o.kind, 'fixed') && ~isfield(o, 'name')
        c.name = sprintf('FIXED    - %s', c.stabNames{c.stab_mode});
    end
    cfgs{i} = c;
end

fprintf('\n%-34s | %7s | %6s | %5s | %8s | %8s | %7s\n', 'Configuration', 'catch s', 'up@end', 'falls', 'max|th0|', 'RMS th1', 'chatter');
fprintf('%s\n', repmat('-', 1, 92));
R = struct([]);
for c = 1:numel(cfgs)
    r = run_hybrid(cfgs{c}, prm);
    R = [R, r]; %#ok<AGROW>
    fprintf('%-34s | %7s | %6s | %5d | %6.0f d | %6.2f d | %5.2f V\n', r.name, num2str(r.t_catch, '%.2f'), ...
        ternary(r.up_end, 'yes', 'NO'), r.falls, r.max_th0, r.rms_th1, r.chatter);
end

if makePlots
    fig = figure('Name', 'Hybrid hardware study', 'Position', [100 100 1000 850]);
    lab = {'\theta_1 wrapped (deg)', '\theta_0 (deg)', 'Motor voltage (V)', 'Mode'};
    for p = 1:4
        subplot(4,1,p); hold on; grid on; ylabel(lab{p});
        for j = 1:numel(R)
            y = {rad2deg(R(j).th1w), rad2deg(R(j).X(:,1)), R(j).V, R(j).mode};
            plot(R(j).t, y{p}, 'LineWidth', 1, 'DisplayName', R(j).name);
        end
    end
    subplot(4,1,1); legend('Location', 'southeast'); title('Swing-up + catch + balance on hardware-like plant');
    subplot(4,1,4); xlabel('Time (s)'); yticks(1:5); yticklabels({'LQR','PP','PID','Swing','Safe'});
    out = fullfile(fileparts(mfilename('fullpath')), '..', 'docs', 'figures');
    if ~exist(out, 'dir'), mkdir(out); end
    exportgraphics(fig, fullfile(out, 'hardware_hybrid_study.png'), 'Resolution', 120);
end
end

% =========================================================================
function c = hw_cfg(p, kind)
% Hardware effects (ASSUMED until measured - same as hardware_gap_study.m)
c.Vdz_true = 1.5;  c.tau_c1 = 2e-4;  c.off = deg2rad(1);  c.T = 20;
c.stabNames = {'LQR', 'pole placement', 'PID'};
c.K = {p.K_lqr, p.K_pp, p.K_pid};
switch kind
    case 'original'          % what Furuta_Pendulum_Control.slx does today
        c.name = 'ORIGINAL - LQR (as deployed)';
        c.Ts = 0.005; c.delay_steps = 1;
        c.stab_mode = 1; c.capture_ref = false; c.fc = 0; c.dz_comp = 0; c.dz_eps = 0.25;
        c.V_swing = p.V_max; c.k_swing = p.k_swing; c.k_arm_sw = [0 0];
        c.th0_limit = inf; c.w0_catch_lim = inf; c.off_used = 0;
    case 'fixed'             % Furuta_Pendulum_Control_fixed.slx
        c.name = 'FIXED';
        c.Ts = p.Ts_hw; c.delay_steps = 1;
        c.stab_mode = p.stab_mode; c.capture_ref = true; c.fc = p.fc_vel;
        c.dz_comp = p.V_dz_scale * p.V_dz; c.dz_eps = p.V_dz_eps;
        c.V_swing = p.V_swing; c.k_swing = p.k_swing; c.k_arm_sw = p.k_arm_sw;
        c.th0_limit = p.th0_limit; c.w0_catch_lim = 8.0; c.off_used = c.off; % offset calibrated
        c.K = {p.K_lqr_hw, p.K_pp_hw, p.K_pid_hw};
end
end

% =========================================================================
function r = run_hybrid(c, p)
P = struct('M11',p.M11,'M22',p.M22,'M12',p.M12,'Js',p.M22 - p.Lzz_SW*p.k,'mgl',p.m1*p.g*p.l1, ...
           'b0',p.b0_eff,'b1',p.b1,'Kv',p.Kt/p.Rm);
Ts = c.Ts; dt = 2.5e-4; every = round(Ts/dt);
t = (0:dt:c.T).'; n = numel(t);
x = [0; pi; 0; 0];                                  % hanging, at rest
a = 0; if c.fc > 0, a = exp(-2*pi*c.fc*Ts); end
q0 = 2*pi/896; q1 = 2*pi/2400;
X = zeros(n,4); V = zeros(n,1); MD = zeros(n,1); TW = zeros(n,1);
mode = 4; prev = []; vf = [0 0]; Vk = 0; u_buf = zeros(1, c.delay_steps + 1);
th0_ref = 0; integ = 0; tw = 0;
falls = 0; t_catch = NaN; safe = false;
for i = 1:n
    if mod(i-1, every) == 0
        % ---------- sensors ----------
        th0m = round(x(1)/q0)*q0;
        th1m = round((x(2) + c.off)/q1)*q1 - c.off_used;           % calibrated zero trim
        th = [th0m; th1m];
        if isempty(prev), prev = th; end
        wr = ((th - prev)/Ts).'; prev = th; vf = a*vf + (1-a)*wr; w = vf;
        th1w = atan2(sin(th1m), cos(th1m));
        % ---------- Stateflow supervisor ----------
        if abs(th0m) > c.th0_limit, safe = true; end
        if safe
            mode = 5;
        elseif mode == 4 && abs(th1w) < 0.25 && abs(w(2)) < 3.0 && abs(w(1)) < c.w0_catch_lim
            mode = c.stab_mode; th0_ref = 0;
            if c.capture_ref, th0_ref = th0m; end                  % bumpless capture
            integ = 0; if isnan(t_catch), t_catch = t(i); end
        elseif mode <= 3 && abs(th1w) > 0.45
            mode = 4; falls = falls + 1;
        end
        % ---------- control laws ----------
        xe = [th0m - th0_ref; th1w; w(1); w(2)];
        switch mode
            case {1, 2}
                u = -c.K{mode} * xe;
            case 3
                integ = min(max(integ + Ts*xe(1), -1.5), 1.5);
                u = -c.K{3} * [xe; integ];
            case 4
                E = 0.5*p.M22*w(2)^2 + p.m1*p.g*p.l1*(cos(th1w) - 1);
                u = c.k_swing*(0 - E)*tanh(w(2)*cos(th1w)/0.1);
                u = min(max(u, -c.V_swing), c.V_swing) - c.k_arm_sw(1)*th0m - c.k_arm_sw(2)*w(1);
                if abs(w(2)) < 0.175 && abs(th1w) > 2.8, u = 5; end   % pendulum resting: kick
            otherwise
                u = 0;
        end
        if c.dz_comp > 0 && mode ~= 5, u = u + c.dz_comp*tanh(u/c.dz_eps); end
        u = min(max(u, -p.V_max), p.V_max);
        u = sign(u)*round(abs(u)/p.V_max*255)*p.V_max/255;
        u_buf = [u_buf(2:end), u];
        Vk = u_buf(1);
        tw = th1w;
    end
    X(i,:) = x.'; V(i) = Vk; MD(i) = mode; TW(i) = tw;
    f = @(z) rhs(z, Vk, P, c.Vdz_true, c.tau_c1);
    k1 = f(x); k2 = f(x + dt/2*k1); k3 = f(x + dt/2*k2); k4 = f(x + dt*k3);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
tw_true = atan2(sin(X(:,2)), cos(X(:,2)));
last = t > c.T - 5;
r.name = c.name; r.t = t; r.X = X; r.V = V; r.mode = MD; r.th1w = tw_true;
r.t_catch = t_catch; r.falls = falls;
r.up_end  = all(MD(last) <= 3) && all(abs(tw_true(last)) < deg2rad(15));
r.max_th0 = rad2deg(max(abs(X(:,1))));
r.rms_th1 = rad2deg(sqrt(mean(tw_true(last).^2)));
Vs = V(1:every:end); ts_v = t(1:every:end); r.chatter = sqrt(mean(diff(Vs(ts_v > c.T - 5)).^2));
end

function dx = rhs(x, V, P, Vdz, tc1)
t1 = x(2); w0 = x(3); w1 = x(4); s = sin(t1); c = cos(t1);
M = [P.M11 + P.Js*s^2, -P.M12*c; -P.M12*c, P.M22];
q = [P.Kv*V - P.b0*w0 - P.Kv*Vdz*tanh(w0/0.02) - P.M12*s*w1^2 - 2*P.Js*s*c*w0*w1;
     -P.b1*w1 - tc1*tanh(w1/0.02) + P.Js*s*c*w0^2 + P.mgl*s];
dx = [w0; w1; M\q];
end

function o = ternary(c, a, b), if c, o = a; else, o = b; end, end
