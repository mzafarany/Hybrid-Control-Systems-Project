function R = fit_free_decay(varargin)
%FIT_FREE_DECAY  Pendulum friction and swing period from a free-decay test.
%
%   R = fit_free_decay('COM5')          capture a run live from the ESP32
%                                       running hardware/rig_identification
%   R = fit_free_decay('run.csv')       a CSV saved by a previous capture
%   R = fit_free_decay(t, theta1)       vectors, e.g. exported from the
%                                       Simulation Data Inspector (s, rad)
%   R = fit_free_decay(t, theta1_deg, 'Units', 'deg')
%   ... 'Plot', false                   no figure
%
%   theta1 may be measured from hanging (sketch) or from upright (the HIL
%   model, hanging = +/-180 deg): the convention is detected automatically.
%
%   Fits each half-swing amplitude as A(k+1) = r*A(k) - c, i.e. viscous
%   friction (ratio r) plus dry/Coulomb friction (fixed drop c), and reports
%     b1      viscous pendulum friction (N.m.s/rad) -> params file, b1
%     tau_c1  Coulomb pendulum friction (N.m)       -> hardware_hybrid_study hw_cfg
%     T       small-angle swing period, compared with the CAD model.
%   Run setup_project first so the parameter file is on the path.

if nargin >= 2 && isnumeric(varargin{2})
    a = varargin{1}; b = varargin{2}; opts = varargin(3:end);
else
    a = varargin{1}; b = []; opts = varargin(2:end);
end
p = inputParser;
p.addParameter('Units', 'rad');
p.addParameter('Plot', true);
p.addParameter('Baud', 115200);
p.parse(opts{:});

% ---------------- model values ----------------
P = load_params();

% ---------------- get the data ----------------
src = '';
if ischar(a) || isstring(a)
    a = char(a);
    if startsWith(upper(a), 'COM') || startsWith(a, '/dev/')
        [t, th] = capture(a, p.Results.Baud);
        src = sprintf('live capture on %s', a);
    else
        [t, th] = read_csv(a);
        src = a;
    end
else
    t = a(:); th = b(:);
    if strcmpi(p.Results.Units, 'deg'), th = deg2rad(th); end
    src = 'vectors';
end
t = t(:) - t(1); th = th(:);

% angle from hanging: if the signal rests near +/-pi it is upright-referenced
wrap = @(x) mod(x + pi, 2*pi) - pi;
tail = t > t(end) - 2;
if abs(median(wrap(th(tail)))) > pi/2
    e = wrap(th - pi);
else
    e = th;
end
% start at the release (largest deflection), remove the rest offset
i0 = find(abs(e) >= max(abs(e)) - 1e-9, 1, 'last');   % release = end of the held plateau
t = t(i0:end) - t(i0); e = e(i0:end);
rest = median(e(t > t(end) - 2));
e = e - rest;

% ---------------- half-swing amplitudes ----------------
q = 2*pi/2400;                    % one pendulum count
h = 2*q;                          % hysteresis band against encoder flicker
% A(i) = amplitude of the half-swing that ends at zero crossing tc(i);
% crossings are detected with hysteresis, then timed by linear interpolation
sgn = sign(e(1)); seg_start = 1; A = []; tc = []; tp = [];
for k = 2:numel(e)
    if (sgn > 0 && e(k) < -h) || (sgn < 0 && e(k) > h)
        seg = abs(e(seg_start:k));
        A(end+1) = max(seg);                                     %#ok<AGROW>
        tp(end+1) = mean(t(seg_start - 1 + find(seg == A(end))));      %#ok<AGROW> % peak time (plateau centre)
        j = seg_start - 1 + find(sgn*e(seg_start:k) > 0, 1, 'last');   % last sample on the old side
        m = j + find(-sgn*e(j+1:k) > 0, 1, 'first');                     % first on the new side
        tc(end+1) = t(j) + e(j)/(e(j) - e(m))*(t(m) - t(j));             %#ok<AGROW>
        seg_start = k; sgn = -sgn;
    end
end
keep = A > 4*q;                   % ignore the last swings inside the friction band
A = A(keep); tc = tc(keep); tp = tp(keep);
if numel(A) < 4
    error('fit_free_decay:short', ['Only %d usable half-swings. Release from 45-60 deg with the ' ...
        'motor off; if it still stops this fast, the pendulum bearing/encoder friction is very high.'], numel(A));
end
if numel(A) < 8
    fprintf('  Note: only %d half-swings; the friction split (viscous vs Coulomb) is rough.\n', numel(A));
end

% period: peaks are half a period apart (unlike zero crossings, dry friction
% does not shift them); each half-period is corrected to small amplitude
Am = (A(1:end-1) + A(2:end))/2;
hp = diff(tp) ./ (1 + Am.^2/16);
small = Am < deg2rad(15);
if nnz(small) >= 3, T = 2*mean(hp(small)); else, T = 2*mean(hp); end

% ---------------- energy-balance fit ----------------
% Energy lost in a half-swing from amplitude x to y:
%   K(cos y - cos x) = tau_c*(x + y) + b1*(pi/2)*w*(x^2 + y^2)/2
% (dry friction works over the path x+y, viscous over the integral of speed^2).
% Valid up to large release angles; solved for [tau_c; b1] >= 0.
K = P.m1*P.g*P.l1;                % gravity stiffness (N.m/rad)
w = 2*pi/T;
x = A(1:end-1)'; y = A(2:end)';
dE  = K*(cos(y) - cos(x));
Phi = [x + y, (pi/2)*w*(x.^2 + y.^2)/2];
th_c = lsqnonneg(Phi, dE);        tau_c = th_c(1); b1 = th_c(2);
b1_v    = lsqnonneg(Phi(:,2), dE);   % viscous only
tau_c_c = lsqnonneg(Phi(:,1), dE);   % Coulomb only
res = @(tc_, b_) rms(arrayfun(@(xi) next_amp(xi, tc_, b_, K, w), x) - y);
res_comb = res(tau_c, b1); res_v = res(0, b1_v); res_c = res(tau_c_c, 0);

T_model = 2*pi*sqrt(P.M22/K);                 % undamped, from the CAD values
zeta = min(b1/(2*sqrt(K*P.M22)), 0.99);
T0 = T*sqrt(1 - zeta^2);                      % measured period with damping removed

% ---------------- report ----------------
R = struct('source', src, 'T', T, 'T_undamped', T0, 'T_model', T_model, 'b1', b1, 'tau_c1', tau_c, ...
    'b1_viscous_only', b1_v, 'tau_c1_coulomb_only', tau_c_c, ...
    'rms_combined', res_comb, 'rms_viscous', res_v, 'rms_coulomb', res_c, ...
    'rest_offset_deg', rad2deg(rest), 'n_half_swings', numel(A), 'A', A, 't_cross', tc);

fprintf('\nFree-decay fit (%s), %d half-swings from %.1f to %.1f deg\n', src, numel(A), ...
    rad2deg(A(1)), rad2deg(A(end)));
fprintf('  Swing period      T = %.4f s, undamped %.4f s (CAD model %.4f s, difference %+.1f %%)\n', ...
    T, T0, T_model, 100*(T0 - T_model)/T_model);
if abs(T0 - T_model)/T_model > 0.05
    fprintf('  -> more than 5%% off: check the pendulum mass / CoM / inertia in the parameter file.\n');
end
fprintf('  Combined fit (best estimate):\n');
fprintf('    viscous  b1     = %.3g N.m.s/rad   (parameter file now %.3g)\n', b1, P.b1);
fprintf('    Coulomb  tau_c1 = %.3g N.m         (hardware_hybrid_study assumes 2e-4)\n', tau_c);
fprintf('  Which friction dominates (RMS residual of each model, smaller = better):\n');
fprintf('    combined %.3f deg | viscous only %.3f deg | Coulomb only %.3f deg\n', ...
    rad2deg(res_comb), rad2deg(res_v), rad2deg(res_c));
fprintf('  Rest position is %+.2f deg from where it was at power-up.\n', rad2deg(rest));
fprintf(['  Next: put b1 in params/furuta_params_analysis_final.m (line "b1 = ..."), \n' ...
         '        tau_c1 as c.tau_c1 in hw_cfg of analysis/hardware_hybrid_study.m, then rerun the study.\n\n']);

if p.Results.Plot
    figure('Name', 'Pendulum free decay', 'Color', 'w');
    subplot(2,1,1);
    plot(t, rad2deg(e), 'Color', [0.2 0.4 0.8]); hold on; grid on;
    fc = zeros(size(A)); fv = fc; fq = fc; fc(1) = A(1); fv(1) = A(1); fq(1) = A(1);
    for k = 2:numel(A)
        fc(k) = next_amp(fc(k-1), tau_c, b1, K, w);
        fv(k) = next_amp(fv(k-1), 0, b1_v, K, w);
        fq(k) = next_amp(fq(k-1), tau_c_c, 0, K, w);
    end
    stairs(tc, rad2deg(fc), 'k--'); stairs(tc, -rad2deg(fc), 'k--');
    xlim([0, min(t(end), tc(end) + 2)]);
    xlabel('time (s)'); ylabel('\theta_1 from hanging (deg)');
    title(sprintf('Free decay: T = %.3f s, b_1 = %.2g N·m·s/rad, \\tau_c = %.2g N·m', T, b1, tau_c));
    subplot(2,1,2);
    n = 0:numel(A)-1;
    plot(n, rad2deg(A), 'ko', 'MarkerFaceColor', 'k'); hold on; grid on;
    plot(n, rad2deg(fc), 'b-', n, rad2deg(fv), 'g--', n, rad2deg(fq), 'r:', 'LineWidth', 1.2);
    legend('measured', 'combined', 'viscous only', 'Coulomb only');
    xlabel('half-swing number'); ylabel('amplitude (deg)');
end
end

% =====================================================================
function y = next_amp(x, tau_c, b, K, w)
% amplitude after one half-swing from x, from the energy balance used in the fit
f = @(y) K*(cos(y) - cos(x)) - tau_c*(x + y) - b*(pi/2)*w*(x^2 + y^2)/2;
if f(0) <= 0, y = 0; else, y = fzero(f, [0 x]); end
end

function P = load_params()
if exist('furuta_params_analysis_final', 'file') ~= 2
    error('fit_free_decay:path', 'Run setup_project first (parameter file not on the path).');
end
furuta_params_analysis_final;   % defines m1, g, l1, M22, b1 in this workspace
P = struct('m1', m1, 'g', g, 'l1', l1, 'M22', M22, 'b1', b1);
end

function [t, th] = capture(port, baud)
fprintf('Opening %s. The ESP32 resets now: keep the pendulum hanging still...\n', port);
s = serialport(port, baud, 'Timeout', 60);
configureTerminator(s, 'LF');
cleanup = onCleanup(@() delete(s));
pause(2.5); flush(s);
writeline(s, 'f');
fprintf('Lift the pendulum 30-60 deg during the countdown, hold still, release on GO.\n');
lines = strings(0);
started = false;
while true
    L = strtrim(readline(s));
    if ismissing(L), error('fit_free_decay:timeout', 'No data from the ESP32.'); end
    if ~started
        if L == "DATA_BEGIN", started = true; fprintf('Logging 35 s...\n');
        elseif strlength(L) > 0, fprintf('  ESP32: %s\n', L); end
        continue
    end
    if L == "DATA_END", break; end
    lines(end+1) = L; %#ok<AGROW>
end
lines = lines(2:end);             % drop the header
M = double(split(lines, ','));
t = M(:,1)/1000; th = M(:,2)*2*pi/2400;
here = fileparts(mfilename('fullpath'));
outdir = fullfile(here, '..', 'data');
if ~exist(outdir, 'dir'), mkdir(outdir); end
f = fullfile(outdir, ['free_decay_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.csv']);
writematrix([M(:,1) M(:,2) M(:,3)], f);
fprintf('Saved %s\n', f);
end

function [t, th] = read_csv(f)
M = readmatrix(f);
M = M(all(isfinite(M(:,1:2)), 2), :);
t = M(:,1)/1000; th = M(:,2)*2*pi/2400;    % format written by capture(): t_ms, pend_counts, arm_counts
end
