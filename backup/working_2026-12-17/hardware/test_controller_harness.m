function out = test_controller_harness(stab_modes, T, overrides)
% =========================================================================
% test_controller_harness.m - desktop test of the ESP32 controller, no board
% Copies the Controller subsystem (Stateflow supervisor + swing-up + LQR/PP/PID)
% out of Furuta_Pendulum_Control_fixed.slx into a plain Simulink model and
% closes the loop with the nonlinear Furuta plant at Ts_hw.
% Run it after every change to the hardware model, BEFORE deploying.
%
%   test_controller_harness            % ideal + realistic (quantized/LPF/DZ/delay)
%                                      % + Idle (Start=0) + Safe_Stop checks
%   test_controller_harness(1, 15)     % LQR only, 15 s
%   test_controller_harness(1, 5, struct('th0_limit', deg2rad(60)))  % Safe_Stop test
% =========================================================================
if nargin < 1, stab_modes = 1:3; end
if nargin < 2, T = 10; end
if nargin < 3, overrides = struct(); end

run_full_suite = (nargin == 0);
out = run_harness_batch(stab_modes, T, overrides, false, 'IDEAL');

if run_full_suite
    fprintf('\n--- Realistic hardware loop (quantization + 30Hz LPF + DeadZone_Comp + 1-step delay) ---\n');
    run_harness_batch(1:3, 12, struct(), true, 'REALISTIC');

    fprintf('\n--- Safety checks (Idle gating, latched Safe_Stop, Safe_Stop reset) ---\n');
    run_harness_batch(1, 2, struct('start_val', 0, 'th0_limit', deg2rad(5), ...
        'x0_init', [deg2rad(10); pi; 0; 0]), false, 'IDLE_GATE');
    run_harness_batch(1, 5, struct('th0_limit', deg2rad(60)), false, 'SAFE_STOP');
    verify_safe_stop_reset();
end
end

% =========================================================================
function verify_safe_stop_reset()
evalin('base', 'furuta_params_analysis_final;');
assignin('base', 'th0_limit', deg2rad(60));
assignin('base', 'harness_x0_init', [deg2rad(65); pi; -8; 0]);

src = 'Furuta_Pendulum_Control_fixed'; h = 'controller_harness_reset';
load_system(src);
if bdIsLoaded(h), close_system(h, 0); end
new_system(h);
set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'Ts_hw', 'StopTime', '1.5');

add_block([src '/Controller'], [h '/Controller'], 'Position', [300 100 420 200]);
add_block('simulink/Sources/Step', [h '/Start_Off'], 'Time', '0.6', 'Before', '1', 'After', '0', 'Position', [100 85 130 105]);
add_block('simulink/Sources/Step', [h '/Start_On'],  'Time', '1.0', 'Before', '0', 'After', '1', 'Position', [100 125 130 145]);
add_block('simulink/Math Operations/Sum', [h '/Start_Pulse'], 'Inputs', '++', 'Position', [165 100 190 125]);
add_block('simulink/Discrete/Unit Delay', [h '/Delay'], 'SampleTime', 'Ts_hw', 'Position', [470 135 500 165]);
add_block('simulink/User-Defined Functions/MATLAB Function', [h '/Plant'], 'Position', [540 120 640 180]);
add_block('simulink/Sinks/Out1', [h '/V'], 'Position', [700 40 730 60]);
add_block('simulink/Sinks/Out1', [h '/X'], 'Position', [700 140 730 160]);

pl = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [h '/Plant']);
pl.Script = sprintf([ ...
 'function [X, th1w] = Plant(V, M11, M22, M12, Lzz_SW, k, m1, g, l1, b0_eff, b1, Kt, Rm, Ts_hw, harness_x0_init)\n' ...
 'persistent x\n' ...
 'if isempty(x), x = harness_x0_init; end\n' ...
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
for nm = {'M11','M22','M12','Lzz_SW','k','m1','g','l1','b0_eff','b1','Kt','Rm','Ts_hw','harness_x0_init'}
    d = find(pl, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter';
end
add_line(h, 'Start_Off/1', 'Start_Pulse/1');
add_line(h, 'Start_On/1',  'Start_Pulse/2');
add_line(h, 'Start_Pulse/1', 'Controller/1');
add_line(h, 'Plant/1', 'Controller/2', 'autorouting', 'on');
add_line(h, 'Plant/2', 'Controller/3', 'autorouting', 'on');
add_line(h, 'Controller/1', 'Delay/1');
add_line(h, 'Controller/1', 'V/1', 'autorouting', 'on');
add_line(h, 'Delay/1', 'Plant/1');
add_line(h, 'Plant/1', 'X/1', 'autorouting', 'on');
pc = get_param([h '/Controller/Chart'], 'PortHandles');
set_param(pc.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'mode');

assignin('base', 'stab_mode', 1);
so = sim(h, 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
md = so.logsout.get('mode').Values; M = squeeze(md.Data); tt = md.Time;
Xs = so.yout.getElement(2).Values; X = squeeze(Xs.Data); if size(X,1) == 4, X = X.'; end

i5 = find(M == 5, 1);
latched_while_on = ~isempty(i5) && all(M(tt >= tt(i5) & tt < 0.59) == 5);
i6 = find(tt >= 0.62 & M == 6, 1);
re_enabled = ~isempty(i6) && any(tt > 1.02 & M <= 4);
ok = latched_while_on && re_enabled && (abs(X(find(tt >= 0.59, 1), 1)) < 0.9 * deg2rad(60));
fprintf('SAFE_STOP_RESET Safe_Stop -> Idle (Start=0, unwound) -> re-enabled: %s (mode: %d -> %d -> %d)\n', ...
    ternary(ok, 'yes', 'NO'), M(i5), M(i6), M(end));

evalin('base', 'furuta_params_analysis_final;');
close_system(h, 0); close_system(src, 0);
end

% =========================================================================
function out = run_harness_batch(stab_modes, T, overrides, realistic, tag)
evalin('base', 'furuta_params_analysis_final;');
start_val = 1;
x0_init = [0; pi; 0; 0];
if isfield(overrides, 'start_val'), start_val = overrides.start_val; overrides = rmfield(overrides, 'start_val'); end
if isfield(overrides, 'x0_init'),   x0_init   = overrides.x0_init;   overrides = rmfield(overrides, 'x0_init');   end
for f = fieldnames(overrides).', assignin('base', f{1}, overrides.(f{1})); end
assignin('base', 'harness_x0_init', x0_init);

src = 'Furuta_Pendulum_Control_fixed'; h = 'controller_harness';
load_system(src);
if bdIsLoaded(h), close_system(h, 0); end
new_system(h);
set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'Ts_hw', 'StopTime', num2str(T));

add_block([src '/Controller'], [h '/Controller'], 'Position', [300 100 420 200]);
add_block('simulink/Sources/Constant', [h '/Start'], 'Value', num2str(start_val), 'Position', [150 100 180 120]);
add_block('simulink/Discrete/Unit Delay', [h '/Delay'], 'SampleTime', 'Ts_hw', 'Position', [470 135 500 165]);
add_block('simulink/User-Defined Functions/MATLAB Function', [h '/Plant'], 'Position', [540 120 640 180]);
add_block('simulink/Sinks/Out1', [h '/V'], 'Position', [700 40 730 60]);
add_block('simulink/Sinks/Out1', [h '/X'], 'Position', [700 140 730 160]);

if realistic
    % Include generated DeadZone_Comp + Comp_Sat + quantized backward-diff + LPF
    add_block([src '/motor_drive/DeadZone_Comp'], [h '/DeadZone_Comp'], 'Position', [425 135 455 165]);
    add_block([src '/motor_drive/Comp_Sat'],      [h '/Comp_Sat'],      'Position', [460 135 480 165]);
    set_param([h '/Delay'], 'Position', [495 135 520 165]);
    set_param([h '/Plant'], 'Position', [555 120 655 180]);
    dz_true = evalin('base', 'V_dz');
    tc1_val = 2e-4;
    q_on    = 1;
else
    dz_true = 0;
    tc1_val = 0;
    q_on    = 0;
end

pl = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [h '/Plant']);
pl.Script = sprintf([ ...
 'function [X, th1w] = Plant(V, M11, M22, M12, Lzz_SW, k, m1, g, l1, b0_eff, b1, Kt, Rm, Ts_hw, a_vel, harness_x0_init)\n' ...
 'persistent x prev vf\n' ...
 'if isempty(x), x = harness_x0_init; prev = x(1:2); vf = [0; 0]; end\n' ...
 'q_on = %d; dz_true = %.6g; tc1 = %.6g;\n' ...
 'if q_on\n' ...
 '  q0 = 2*pi/896; q1 = 2*pi/2400;\n' ...
 '  thm = [round(x(1)/q0)*q0; round(x(2)/q1)*q1];\n' ...
 '  wr = (thm - prev)/Ts_hw; prev = thm;\n' ...
 '  vf = a_vel*vf + (1 - a_vel)*wr;\n' ...
 '  th1w = atan2(sin(thm(2)), cos(thm(2)));\n' ...
 '  X = [thm(1); th1w; vf(1); vf(2)];\n' ...
 'else\n' ...
 '  th1w = atan2(sin(x(2)), cos(x(2)));\n' ...
 '  X = [x(1); th1w; x(3); x(4)];\n' ...
 'end\n' ...
 'P = [M11, M22, M12, M22 - Lzz_SW*k, m1*g*l1, b0_eff, b1, Kt/Rm, dz_true, tc1];\n' ...
 'n = 20; dt = Ts_hw/n;\n' ...
 'for i = 1:n\n' ...
 '  k1 = f(x, V, P); k2 = f(x + dt/2*k1, V, P); k3 = f(x + dt/2*k2, V, P); k4 = f(x + dt*k3, V, P);\n' ...
 '  x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);\n' ...
 'end\n' ...
 'end\n' ...
 'function dx = f(x, V, P)\n' ...
 's = sin(x(2)); c = cos(x(2));\n' ...
 'M = [P(1) + P(4)*s^2, -P(3)*c; -P(3)*c, P(2)];\n' ...
 'tf0 = P(8)*P(9)*tanh(x(3)/0.02); tf1 = P(10)*tanh(x(4)/0.02);\n' ...
 'r = [P(8)*V - P(6)*x(3) - tf0 - P(3)*s*x(4)^2 - 2*P(4)*s*c*x(3)*x(4);\n' ...
 '     -P(7)*x(4) - tf1 + P(4)*s*c*x(3)^2 + P(5)*s];\n' ...
 'dx = [x(3); x(4); M\\r];\n' ...
 'end\n'], q_on, dz_true, tc1_val);
for nm = {'M11','M22','M12','Lzz_SW','k','m1','g','l1','b0_eff','b1','Kt','Rm','Ts_hw','a_vel','harness_x0_init'}
    d = find(pl, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter';
end
add_line(h, 'Start/1', 'Controller/1');
add_line(h, 'Plant/1', 'Controller/2', 'autorouting', 'on');
add_line(h, 'Plant/2', 'Controller/3', 'autorouting', 'on');
if realistic
    add_line(h, 'Controller/1', 'DeadZone_Comp/1');
    add_line(h, 'DeadZone_Comp/1', 'Comp_Sat/1');
    add_line(h, 'Comp_Sat/1', 'Delay/1');
    add_line(h, 'Comp_Sat/1', 'V/1', 'autorouting', 'on');
else
    add_line(h, 'Controller/1', 'Delay/1');
    add_line(h, 'Controller/1', 'V/1', 'autorouting', 'on');
end
add_line(h, 'Delay/1', 'Plant/1');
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
    if start_val == 0
        fprintf('%-9s Idle check (Start=0, |th0|>th0_limit): stayed mode 6: %s | max |V|: %.3f V\n', ...
            tag, ternary(all(M == 6), 'yes', 'NO'), max(abs(r.V)));
    elseif any(M == 5)
        i5 = find(M == 5, 1);
        fprintf('%-9s Safe_Stop entered at %.2f s, latched: %s, max |V| after: %.3f V\n', tag, md.Time(i5), ...
            ternary(all(M(i5:end) == 5), 'yes', 'NO'), max(abs(r.V(Vo.Time > md.Time(i5) + 2*evalin('base','Ts_hw')))));
    else
        fprintf('%-9s %-15s | catch %5.2f s | balanced at end: %-3s | final mode %d | max|th0| %4.0f deg | final th1 %6.2f deg\n', ...
            tag, r.name, r.catch, ternary(r.up, 'yes', 'NO'), M(end), r.max_th0, rad2deg(X(end,2)));
    end
end
evalin('base', 'furuta_params_analysis_final;');      % restore parameters from the file
close_system(h, 0); close_system(src, 0);
end

function o = ternary(c, a, b), if c, o = a; else, o = b; end, end
