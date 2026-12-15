function out = test_controller_harness(stab_modes, T, overrides)
% =========================================================================
% test_controller_harness.m - desktop test of the ESP32 controller, no board
% Copies the Controller subsystem (Stateflow supervisor + swing-up + LQR/PP/PID)
% out of Furuta_Pendulum_Control_fixed.slx into a plain Simulink model and
% closes the loop with the nonlinear Furuta plant at the hardware sample time.
% Run it after every change to the hardware model, BEFORE deploying.
%
%   test_controller_harness            % all three stabilizers, 10 s each
%   test_controller_harness(1, 15)     % LQR only, 15 s
%   test_controller_harness(1, 5, struct('th0_limit', deg2rad(60)))  % Safe_Stop test
% =========================================================================
if nargin < 1, stab_modes = 1:3; end
if nargin < 2, T = 10; end
if nargin < 3, overrides = struct(); end
evalin('base', 'furuta_params_analysis_final;');
for f = fieldnames(overrides).', assignin('base', f{1}, overrides.(f{1})); end
src = 'Furuta_Pendulum_Control_fixed'; h = 'controller_harness';
load_system(src);
if bdIsLoaded(h), close_system(h, 0); end
new_system(h);
set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'Ts_hw', 'StopTime', num2str(T));

add_block([src '/Controller'], [h '/Controller'], 'Position', [300 100 420 200]);
add_block('simulink/Sources/Constant', [h '/Start'], 'Value', '1', 'Position', [150 100 180 120]);
add_block('simulink/Discrete/Unit Delay', [h '/Delay'], 'SampleTime', 'Ts_hw', 'Position', [470 135 500 165]);
add_block('simulink/User-Defined Functions/MATLAB Function', [h '/Plant'], 'Position', [540 120 640 180]);
add_block('simulink/Sinks/Out1', [h '/V'], 'Position', [700 40 730 60]);
add_block('simulink/Sinks/Out1', [h '/X'], 'Position', [700 140 730 160]);

pl = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [h '/Plant']);
pl.Script = sprintf([ ...
 'function [X, th1w] = Plant(V, M11, M22, M12, Lzz_SW, k, m1, g, l1, b0_eff, b1, Kt, Rm, Ts_hw)\n' ...
 'persistent x\n' ...
 'if isempty(x), x = [0; pi; 0; 0]; end\n' ...
 'th1w = atan2(sin(x(2)), cos(x(2)));\n' ...
 'X = [x(1); th1w; x(3); x(4)];\n' ...
 'P = [M11, M22, M12, M22 - Lzz_SW*k, m1*g*l1, b0_eff, b1, Kt/Rm];\n' ...
 'n = 20; dt = Ts_hw/n;\n' ...
 'for i = 1:n\n' ...
 '  k1 = f(x, V, P); k2 = f(x + dt/2*k1, V, P); k3 = f(x + dt/2*k2, V, P); k4 = f(x + dt*k3, V, P);\n' ...
 '  x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);\n' ...
 'end\n' ...
 'end\n' ...
 'function dx = f(x, V, P)\n' ...
 's = sin(x(2)); c = cos(x(2));\n' ...
 'M = [P(1) + P(4)*s^2, -P(3)*c; -P(3)*c, P(2)];\n' ...
 'r = [P(8)*V - P(6)*x(3) - P(3)*s*x(4)^2 - 2*P(4)*s*c*x(3)*x(4);\n' ...
 '     -P(7)*x(4) + P(4)*s*c*x(3)^2 + P(5)*s];\n' ...
 'dx = [x(3); x(4); M\\r];\n' ...
 'end\n']);
for nm = {'M11','M22','M12','Lzz_SW','k','m1','g','l1','b0_eff','b1','Kt','Rm','Ts_hw'}
    d = find(pl, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter';
end
add_line(h, 'Start/1', 'Controller/1');
add_line(h, 'Plant/1', 'Controller/2', 'autorouting', 'on');
add_line(h, 'Plant/2', 'Controller/3', 'autorouting', 'on');
add_line(h, 'Controller/1', 'Delay/1');
add_line(h, 'Delay/1', 'Plant/1');
add_line(h, 'Controller/1', 'V/1', 'autorouting', 'on');
add_line(h, 'Plant/1', 'X/1', 'autorouting', 'on');
pc = get_param([h '/Controller/Chart'], 'PortHandles');
set_param(pc.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'mode');

names = {'LQR', 'pole placement', 'PID'};
out = struct([]);
for sm = stab_modes
    assignin('base', 'stab_mode', sm);
    so = sim(h, 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    md = so.logsout.get('mode').Values; M = squeeze(md.Data);
    Xs = so.yout.getElement(2).Values; X = squeeze(Xs.Data); if size(X,1) == 4, X = X.'; end
    tt = Xs.Time;
    ic = find(M <= 3, 1);
    last = tt > T - 3;
    r.name = names{sm}; r.t = tt; r.X = X; r.mode = M;
    r.catch = NaN; if ~isempty(ic), r.catch = md.Time(ic); end
    r.up = all(M(end) == sm) && all(abs(X(last,2)) < deg2rad(10));
    r.max_th0 = rad2deg(max(abs(X(:,1))));
    Vo = so.yout.getElement(1).Values; r.V = squeeze(Vo.Data);
    out = [out, r]; %#ok<AGROW>
    if any(M == 5)
        i5 = find(M == 5, 1);
        fprintf('HARNESS Safe_Stop entered at %.2f s, latched: %s, max |V| after: %.3f V\n', md.Time(i5), ...
            ternary(all(M(i5:end) == 5), 'yes', 'NO'), max(abs(r.V(Vo.Time > md.Time(i5) + 0.011))));
    end
    fprintf('HARNESS %-15s | catch %5.2f s | balanced at end: %-3s | final mode %d | max|th0| %4.0f deg | final th1 %6.2f deg\n', ...
        r.name, r.catch, ternary(r.up, 'yes', 'NO'), M(end), r.max_th0, rad2deg(X(end,2)));
end
evalin('base', 'furuta_params_analysis_final;');      % restore stab_mode from the file
close_system(h, 0); close_system(src, 0);
end

function o = ternary(c, a, b), if c, o = a; else, o = b; end, end
