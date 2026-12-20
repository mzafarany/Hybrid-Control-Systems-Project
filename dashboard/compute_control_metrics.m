function M = compute_control_metrics(t, th0_deg, th1w_deg, u_V, mode, V_max)
%COMPUTE_CONTROL_METRICS Quantitative Furuta pendulum benchmarking metrics.
%   Computes transient, steady-state, integral-error, and control-effort
%   metrics per project specification Section 4.7.
%
%   Inputs:
%     t        - time vector (s)
%     th0_deg  - arm angle (deg)
%     th1w_deg - wrapped pendulum angle from upright (deg, in [-180, 180])
%     u_V      - motor voltage command (V)
%     mode     - hybrid mode (1=LQR, 2=PP, 3=PID, 4=SwingUp, 5=SafeStop, 6=Idle)
%     V_max    - voltage rail limit (V, default 10.8)

if nargin < 6 || isempty(V_max), V_max = 10.8; end

M = struct( ...
    't_total', NaN, 't_catch', NaN, 'active_mode', 'Idle', ...
    'balanced', false, 'ts_2deg', NaN, 'ts_5deg', NaN, ...
    'tr_deg', NaN, 'tp_after_catch', NaN, 'peak_th1_after', NaN, ...
    'ess_th1_deg', NaN, 'rms_th1_deg', NaN, 'max_abs_th0_deg', NaN, ...
    'IAE_deg_s', NaN, 'ISE_deg2_s', NaN, 'ITAE_deg_s2', NaN, ...
    'peak_u_V', NaN, 'rms_u_V', NaN, 'pct_sat', NaN);

if numel(t) < 3, return; end

t = t(:);
th0_deg = th0_deg(:);
th1w_deg = th1w_deg(:);
u_V = u_V(:);
mode = mode(:);

M.t_total = t(end) - t(1);
M.max_abs_th0_deg = max(abs(th0_deg));
M.peak_u_V = max(abs(u_V));
M.rms_u_V  = sqrt(mean(u_V.^2));
M.pct_sat  = 100 * mean(abs(u_V) >= 0.98 * V_max);

lastMode = round(mode(end));
modeNames = {'LQR (1)', 'Pole Placement (2)', 'PID (3)', 'Swing-Up (4)', 'Safe Stop (5)', 'Idle (6)'};
if lastMode >= 1 && lastMode <= 6
    M.active_mode = modeNames{lastMode};
end

% Catch time: first transition into stabilization {1,2,3}
ic = find(mode >= 1 & mode <= 3, 1, 'first');
if isempty(ic)
    return;
end

M.t_catch = t(ic);
idx = ic:numel(t);
tc = t(idx) - t(ic);
e  = th1w_deg(idx);
ae = abs(e);

if numel(tc) < 3, return; end

% Balanced check over the final 1 s (or final 20% if shorter)
tailWin = tc >= max(0, tc(end) - min(1.0, 0.2*tc(end)));
M.balanced = all(mode(idx(tailWin)) >= 1 & mode(idx(tailWin)) <= 3) && all(ae(tailWin) < 10.0);

% Settling times (time from catch until |theta1| stays within 2 deg / 5 deg)
out2 = find(ae > 2.0, 1, 'last');
if isempty(out2)
    M.ts_2deg = 0;
elseif out2 < numel(tc)
    M.ts_2deg = tc(out2 + 1);
end

out5 = find(ae > 5.0, 1, 'last');
if isempty(out5)
    M.ts_5deg = 0;
elseif out5 < numel(tc)
    M.ts_5deg = tc(out5 + 1);
end

% Regulation rise time (90% -> 10% of initial catch angle)
e0 = ae(1);
if e0 > 1.0
    i90 = find(ae <= 0.9 * e0, 1, 'first');
    i10 = find(ae <= 0.1 * e0, 1, 'first');
    if ~isempty(i90) && ~isempty(i10) && i10 >= i90
        M.tr_deg = tc(i10) - tc(i90);
    end
end

% Peak overshoot / peak deviation after initial catch decay (or first 0-crossing)
zc = find(e(1:end-1).*e(2:end) <= 0, 1, 'first');
if ~isempty(zc) && zc < numel(tc)
    [pk, ipk] = max(ae(zc:end));
    M.peak_th1_after = pk;
    M.tp_after_catch = tc(zc + ipk - 1);
else
    [pk, ipk] = max(ae);
    M.peak_th1_after = pk;
    M.tp_after_catch = tc(ipk);
end

% Steady-state error (last 2 s or last 25%) and RMS wobble (after settling or last half)
ssWin = tc >= max(0, tc(end) - min(2.0, 0.25*tc(end)));
M.ess_th1_deg = abs(mean(e(ssWin)));
rmsWin = tc >= 0.5 * tc(end);
M.rms_th1_deg = sqrt(mean(e(rmsWin).^2));

% Error integrals (trapezoidal integration from catch)
M.IAE_deg_s   = trapz(tc, ae);
M.ISE_deg2_s  = trapz(tc, e.^2);
M.ITAE_deg_s2 = trapz(tc, tc .* ae);
end
