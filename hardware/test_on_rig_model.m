function out = test_on_rig_model(models, stab_modes, n_rigs, T, do_plot)
% =========================================================================
% test_on_rig_model - desktop test against the MEASURED rig (no board needed)
% Takes the real Controller block out of each model and runs it on a plant
% identified from hardware/data/hw_run.mat: 3.6-6 V arm breakaway, encoder
% steps, velocity filter, 6 ms delay. A tap hits the pendulum at 70% of the run.
%   test_on_rig_model                                  % working vs tuned, LQR
%   test_on_rig_model({'Furuta_Pendulum_Control_tuned'}, 1:3)
% =========================================================================
if nargin < 1 || isempty(models), models = {'Furuta_Pendulum_Control_fixed', 'Furuta_Pendulum_Control_tuned'}; end
if nargin < 2 || isempty(stab_modes), stab_modes = 1; end
if nargin < 3 || isempty(n_rigs), n_rigs = 6; end
if nargin < 4 || isempty(T), T = 12; end
if nargin < 5, do_plot = false; end
names = {'LQR', 'PP', 'PID'}; out = struct([]);
for im = 1:numel(models)
    src = models{im}; load_system(src);
    evalin('base', get_param(src, 'InitFcn'));
    h = 'rig_model_test'; if bdIsLoaded(h), close_system(h, 0); end
    new_system(h);
    set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'Ts_hw', 'StopTime', num2str(T));
    add_block([src '/Controller'], [h '/Controller'], 'Position', [300 100 420 200]);
    add_block('simulink/Sources/Constant', [h '/Start'], 'Value', 'rig_start');
    add_block('simulink/Discrete/Unit Delay', [h '/Delay'], 'SampleTime', 'Ts_hw', 'Position', [470 135 500 165]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [h '/Rig'], 'Position', [540 120 640 180]);
    add_block('simulink/Sinks/Out1', [h '/V']); add_block('simulink/Sinks/Out1', [h '/Y']);
    pl = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [h '/Rig']); pl.Script = rig_script();
    for nm = {'rig_q', 'a_vel', 'Ts_hw', 'rig_tap'}
        d = find(pl, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter';
    end
    add_line(h, 'Start/1', 'Controller/1'); add_line(h, 'Rig/1', 'Controller/2'); add_line(h, 'Rig/2', 'Controller/3');
    add_line(h, 'Controller/1', 'Delay/1'); add_line(h, 'Delay/1', 'Rig/1');
    add_line(h, 'Controller/1', 'V/1'); add_line(h, 'Rig/3', 'Y/1');
    pc = get_param([h '/Controller/Chart'], 'PortHandles');
    set_param(pc.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'mode');
    assignin('base', 'rig_start', 1); assignin('base', 'rig_tap', round(0.7*T/evalin('base', 'Ts_hw')));
    for sm = stab_modes
        assignin('base', 'stab_mode', sm); r = [];
        for k = 1:n_rigs
            assignin('base', 'rig_q', rig_sample(k));
            so = sim(h, 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
            md = squeeze(so.logsout.get('mode').Values.Data); t = so.tout;
            V = squeeze(so.yout.getElement(1).Values.Data); Y = squeeze(so.yout.getElement(2).Values.Data); if size(Y,1) == 2, Y = Y.'; end
            bad = find(md > 3, 1, 'last'); bad(isempty(bad)) = 0; ok = bad < numel(md) && t(bad+1) < T - 2;
            b = t > T - 5; th1 = atan2(sin(Y(:,2)), cos(Y(:,2)));
            q.ok = ok; q.settled = NaN; if ok, q.settled = t(bad+1); end
            q.th1 = rad2deg(rms(th1(b))); q.arm = rad2deg(range(Y(b,1))); q.max_arm = rad2deg(max(abs(Y(:,1)))); q.safe = any(md == 5);
            q.t = t; q.Y = Y; q.V = V; q.mode = md; r = [r, q]; %#ok<AGROW>
        end
        g = [r.ok];
        fprintf('%-30s %-3s | balanced %d/%d | settled after %5.2f s (median) | wobble %5.2f deg | arm wander %4.0f deg | max arm %4.0f deg | Safe_Stop %d\n', ...
            src, names{sm}, nnz(g), n_rigs, median([r.settled], 'omitnan'), median([r(g).th1]), median([r(g).arm]), max([r.max_arm]), nnz([r.safe]));
        out = [out, struct('model', src, 'stab', names{sm}, 'runs', r)]; %#ok<AGROW>
    end
    % safety: disabled -> 0 V, arm limit -> latched stop at 0 V
    assignin('base', 'rig_start', 0); so = sim(h, 'StopTime', '1', 'ReturnWorkspaceOutputs', 'on');
    v0 = max(abs(squeeze(so.yout.getElement(1).Values.Data)));
    assignin('base', 'rig_start', 1); lim = evalin('base', 'th0_limit'); assignin('base', 'th0_limit', deg2rad(30));
    so = sim(h, 'StopTime', '3', 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    md = squeeze(so.logsout.get('mode').Values.Data); V = squeeze(so.yout.getElement(1).Values.Data); i5 = find(md == 5, 1);
    assignin('base', 'th0_limit', lim);
    fprintf('%-30s     | motor OFF: max %.3f V | arm limit: stopped %s, %.3f V afterwards\n', src, v0, ...
        char(string(~isempty(i5) && all(md(i5:end) == 5))), max(abs(V(i5:end))));
    evalin('base', get_param(src, 'InitFcn'));
    close_system(h, 0); close_system(src, 0);
end
if do_plot
    f = figure('Color', 'w', 'Position', [50 50 1100 700]);
    for i = 1:min(numel(out), 2)
        q = out(i).runs(1); S = {wrap180(rad2deg(q.Y(:,2))), rad2deg(q.Y(:,1)), q.V}; L = {'\theta_1 pendulum (deg)', '\theta_0 arm (deg)', 'command (V)'};
        for j = 1:3, subplot(3, 2, 2*(j-1) + i); plot(q.t, S{j}); grid on; ylabel(L{j}); if j == 1, title(strrep(out(i).model, '_', ' ')); end, end
        xlabel('time (s)');
    end
    here = fileparts(mfilename('fullpath')); exportgraphics(f, fullfile(here, '..', 'docs', 'figures', 'tuned_vs_working.png'), 'Resolution', 110);
end
end

function y = wrap180(x), y = mod(x + 180, 360) - 180; end

function q = rig_sample(k)
% [kv bm be Fc Fs/kv ws cA cP G bp tp ve js a0 off]; k = 1 is the nominal fit
nom = [52 7 16 45 4.5 5 .03 1.28 208 1 8 .06 .95 0 0];
lo  = [42 4 10 25 3.6 2 .02 1.1  200 .6 3 .02 .9 -18 -.015];
hi  = [62 11 22 80 6  7 .06 1.4  214 2 16 .2  1  18  .015];
q = nom;
if k > 1, s = RandStream('mt19937ar', 'Seed', k); z = 2*rand(s, 1, 15) - 1; q = nom + max(z, 0).*(hi - nom) + min(z, 0).*(nom - lo); end
end

function s = rig_script()
s = strjoin({ ...
 'function [X, th1w, Y] = Rig(V, rig_q, a_vel, Ts_hw, rig_tap)'
 'persistent a p w v prev vf ub n'
 'q0 = 2*pi/896; q1 = 2*pi/2400;'
 'if isempty(a), a = 0; p = pi; w = 0; v = 0; prev = [0; round(pi/q1)*q1]; vf = [0; 0]; ub = [0 0]; n = 0; end'
 'q = rig_q; n = n + 1;'
 'if n > 1'
 '  u = ub(2); ub = [V ub(1)]; h = Ts_hw/8;'
 '  if n == rig_tap, v = v + 2.5; end'
 '  for i = 1:8'
 '    s = sin(p); c = cos(p); jA = q(13)*q(7)/q(8); m = 1 + jA*s^2;'
 '    r2 = q(9)*s - q(10)*v + q(13)*s*c*w^2;'
 '    aw = (q(1)*u - q(2)*w - q(3)*abs(u)/10.8*w - q(7)*s*v^2 - 2*jA*s*c*w*v + q(14) + q(7)*c*r2)/m;'
 '    F = q(4) + (q(5)*q(1) - q(4))*exp(-abs(w)/q(6));'
 '    wt = w + h*aw; wn = sign(wt)*max(abs(wt) - h*F, 0); if wn*w < 0, wn = 0; end'
 '    v = v + h*(r2 + q(8)*c*(wn - w)/h - q(11)*tanh(v/q(12)));'
 '    w = wn; a = a + h*w; p = p + h*v;'
 '  end'
 'end'
 'th = [round(a/q0)*q0; round(p/q1)*q1]; vf = a_vel*vf + (1 - a_vel)*(th - prev)/Ts_hw; prev = th;'
 'tm = th(2) + q(15); th1w = atan2(sin(tm), cos(tm)); X = [th(1); th1w; vf(1); vf(2)]; Y = [a; p];'
 'end'}, newline);
end
