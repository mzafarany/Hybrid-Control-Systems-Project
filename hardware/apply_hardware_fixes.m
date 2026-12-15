function apply_hardware_fixes
% =========================================================================
% apply_hardware_fixes.m
% Builds hardware/Furuta_Pendulum_Control_fixed.slx from the original ESP32
% HIL model (the original is left untouched). Every change was first tested
% in analysis/hardware_gap_study.m and analysis/hardware_hybrid_study.m.
%
%  SENSING
%   1. 30 Hz low-pass on both encoder velocities (raw d/dt of a 5 ms encoder
%      gave ~8 V of voltage noise through the LQR)
%   2. Pendulum encoder zero trim            Bias = pi - th1_offset
%  ACTUATION
%   3. Motor dead-zone compensation          u + V_dz*tanh(u/0.25), re-saturated
%   4. hw_enable flag replaces the hard-coded Start = 0
%  CONTROL (Controller subsystem)
%   5. Bumpless capture: all stabilizers act on [theta0 - th0_ref, ...] where
%      th0_ref = arm angle at the catch (was: drive the arm back to 0)
%   6. PID = the simulated 5-state law -K_pid*[x_err; integral(arm error)]
%      (replaces the continuous PID block P=0.8/I=0.2/D=0.08 on theta1 only,
%      which cannot balance and is illegal under the discrete solver)
%   7. Pole placement uses K_pp_hw (faster poles, usable voltage-domain gains)
%   8. Swing-up: limited to V_swing, plus arm centering k_arm_sw
%  HYBRID SUPERVISOR (Stateflow)
%   9. Stabilization entry: mode = stab_mode (1 LQR, 2 PP, 3 PID - chosen in
%      the parameter file), th0_ref = theta0
%  10. Latched Safe_Stop state (mode 5 -> 0 V) when |theta0| > th0_limit
%  BUILD
%  11. InitFcn reloads furuta_params_analysis_final before every build
%
% Run setup_project.m first. Requires the Simulink Support Package for Arduino.
% =========================================================================
src  = 'Furuta_Pendulum_Control';
dst  = 'Furuta_Pendulum_Control_fixed';
here = fileparts(mfilename('fullpath'));
evalin('base', 'furuta_params_analysis_final;');

if bdIsLoaded(dst), close_system(dst, 0); end
load_system(fullfile(here, [src '.slx']));
save_system(src, fullfile(here, [dst '.slx']));     % work on a copy
close_system(src, 0);
m = dst;  C = [m '/Controller'];  sw = sprintf('Multiport\nSwitch');

%% 11) always load the authoritative parameters before build / run
set_param(m, 'InitFcn', 'furuta_params_analysis_final;');

%% 1) filtered velocities
add_vel_filter([m '/motor_encoder'],    'Theta0_Dot', 'theta0_dot');
add_vel_filter([m '/pendulum_encoder'], 'Theta1_Dot', 'theta1_dot');

%% 2) pendulum zero trim
set_param([m '/State_Assembler/Bias'], 'Bias', 'pi - th1_offset');

%% 3) dead-zone compensation inside motor_drive
s = [m '/motor_drive'];
pIn = get_param([s '/Control_Action'], 'Position');
for d = {'Abs_Volt/1', 'IN1_High/1', 'IN2_High/1'}, delete_line(s, 'Control_Action/1', d{1}); end
add_block('simulink/User-Defined Functions/Fcn', [s '/DeadZone_Comp'], ...
    'Expr', 'u + V_dz*tanh(u/0.25)', 'Position', pIn + [60 -5 140 5]);
add_block('simulink/Discontinuities/Saturation', [s '/Comp_Sat'], ...
    'UpperLimit', 'V_max', 'LowerLimit', '-V_max', 'Position', pIn + [170 0 200 0]);
add_line(s, 'Control_Action/1', 'DeadZone_Comp/1', 'autorouting', 'on');
add_line(s, 'DeadZone_Comp/1', 'Comp_Sat/1', 'autorouting', 'on');
for d = {'Abs_Volt/1', 'IN1_High/1', 'IN2_High/1'}, add_line(s, 'Comp_Sat/1', d{1}, 'autorouting', 'on'); end

%% 4) enable flag
set_param([m '/Start'], 'Value', 'hw_enable');

%% 9, 10) Stateflow supervisor: stab_mode, th0_ref capture, latched Safe_Stop
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [C '/Chart']);
dTh0  = sfdata(ch, 'theta0',    'Input');
dRef  = sfdata(ch, 'th0_ref',   'Output');
dSm   = sfdata(ch, 'stab_mode', 'Input');      % from a Constant -> tunable from the dashboard
sfdata(ch, 'th0_limit', 'Parameter');
up   = find(ch, '-isa', 'Stateflow.State', 'Name', 'Swing_Up');
stab = find(ch, '-isa', 'Stateflow.State', 'Name', 'Stabilization');
stab.LabelString = sprintf('Stabilization\nentry:\nmode = stab_mode;\nth0_ref = theta0;');
up.LabelString   = sprintf('Swing_Up\nentry:\nmode = 4;');
safe = Stateflow.State(ch);
safe.Name = 'Safe_Stop';
safe.LabelString = sprintf('Safe_Stop\nentry:\nmode = 5;');
safe.Position = [up.Position(1) + 260, mean([up.Position(2) stab.Position(2)]), up.Position(3), up.Position(4)];
for st = [up, stab]
    tr = Stateflow.Transition(ch);
    tr.Source = st; tr.Destination = safe;
    tr.LabelString = '[abs(theta0) > th0_limit]';
    tr.ExecutionOrder = 1;                          % safety guard is checked first
end

pCh = get_param([C '/Chart'], 'Position');
add_block('simulink/Sources/Constant', [C '/Stab_Mode_Select'], 'Value', 'stab_mode', ...
    'Position', pCh + [-140 80 -100 60]);
add_line(C, 'Stab_Mode_Select/1', sprintf('Chart/%d', dSm.Port), 'autorouting', 'on');

%% 5) arm error relative to the captured arm angle -> x_err for all stabilizers
pD = get_param([C '/Demux'], 'Position');
add_block('simulink/Math Operations/Sum', [C '/arm_error'], 'Inputs', '+-', 'Position', pD + [90 -60 110 -60]);
add_block('simulink/Signal Routing/Mux', [C '/x_err'], 'Inputs', '4', 'Position', pD + [160 -60 165 0]);
add_line(C, 'Demux/1', 'arm_error/1', 'autorouting', 'on');
add_line(C, sprintf('Chart/%d', dRef.Port), 'arm_error/2', 'autorouting', 'on');
add_line(C, sprintf('Demux/1'), sprintf('Chart/%d', dTh0.Port), 'autorouting', 'on');
add_line(C, 'arm_error/1', 'x_err/1', 'autorouting', 'on');
add_line(C, 'Demux/2', 'x_err/2', 'autorouting', 'on');
add_line(C, 'Demux/3', 'x_err/3', 'autorouting', 'on');
add_line(C, 'Demux/4', 'x_err/4', 'autorouting', 'on');
delete_line(C, 'State_Vector_X/1', 'Gain/1');
delete_line(C, 'State_Vector_X/1', 'Gain1/1');
add_line(C, 'x_err/1', 'Gain/1',  'autorouting', 'on');     % LQR
add_line(C, 'x_err/1', 'Gain1/1', 'autorouting', 'on');     % pole placement

%% 7) pole placement with hardware gains
set_param([C '/Gain1'], 'Gain', '-K_pp_hw');

%% 6) PID = -K_pid * [x_err; integral of arm error], integral reset at each catch
delete_line(C, 'PID Controller/1', [sw '/4']);
delete_line(C, 'Sum/1', 'PID Controller/1');
delete_line(C, 'Constant/1', 'Sum/1');
delete_line(C, 'theta1_wrapped/1', 'Sum/2');
delete_block([C '/PID Controller']); delete_block([C '/Sum']); delete_block([C '/Constant']);
pG = get_param([C '/Gain1'], 'Position');
add_block('simulink/Logic and Bit Operations/Compare To Constant', [C '/in_stabilization'], ...
    'relop', '<=', 'const', '3', 'Position', pG + [-120 80 -70 90]);
add_block('simulink/Discrete/Discrete-Time Integrator', [C '/arm_error_integral'], ...
    'ExternalReset', 'rising', 'SampleTime', '-1', 'Position', pG + [-30 70 10 100]);
add_block('simulink/Signal Routing/Mux', [C '/x_pid'], 'Inputs', '2', 'Position', pG + [40 40 45 110]);
add_block('simulink/Math Operations/Gain', [C '/PID_state_feedback'], 'Gain', '-K_pid', ...
    'Multiplication', 'Matrix(K*u)', 'Position', pG + [80 60 140 90]);
add_line(C, 'Chart/1', 'in_stabilization/1', 'autorouting', 'on');
add_line(C, 'arm_error/1', 'arm_error_integral/1', 'autorouting', 'on');
add_line(C, 'in_stabilization/1', 'arm_error_integral/2', 'autorouting', 'on');
add_line(C, 'x_err/1', 'x_pid/1', 'autorouting', 'on');
add_line(C, 'arm_error_integral/1', 'x_pid/2', 'autorouting', 'on');
add_line(C, 'x_pid/1', 'PID_state_feedback/1', 'autorouting', 'on');
add_line(C, 'PID_state_feedback/1', [sw '/4'], 'autorouting', 'on');

%% 10) Safe_Stop -> mode 5 -> 0 V
set_param([C '/' sw], 'Inputs', '5');
pS = get_param([C '/' sw], 'Position');
add_block('simulink/Sources/Constant', [C '/Safe_Stop_0V'], 'Value', '0', 'Position', pS + [-80 120 -60 100]);
add_line(C, 'Safe_Stop_0V/1', [sw '/6'], 'autorouting', 'on');

%% 8) swing-up: voltage limit + arm centering
fn = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [C '/MATLAB Function']);
fn.Script = sprintf([ ...
 'function [theta1_w, u_swing] = swing_up(theta1, dtheta1, theta0, dtheta0, m1, g, l1, M22, k_swing, V_swing, k_arm_sw)\n' ...
 '%% Energy-based swing-up (hardware version)\n' ...
 '%% 1. wrap pendulum angle to [-pi, pi], 0 = upright\n' ...
 'theta1_w = atan2(sin(theta1), cos(theta1));\n' ...
 '%% 2. pendulum energy (0 at upright)\n' ...
 'E = 0.5*M22*dtheta1^2 + m1*g*l1*(cos(theta1_w) - 1);\n' ...
 '%% 3. pump energy, limited to V_swing, with arm centering (no arm damping!)\n' ...
 'u_swing = k_swing*(0 - E)*tanh((dtheta1*cos(theta1_w))/0.1);\n' ...
 'u_swing = min(max(u_swing, -V_swing), V_swing) - k_arm_sw(1)*theta0 - k_arm_sw(2)*dtheta0;\n' ...
 '%% 4. small kick if the pendulum hangs still\n' ...
 'if abs(dtheta1) < 0.175 && abs(theta1_w) > 2.8\n' ...
 '    u_swing = 5;\n' ...
 'end\n' ...
 'end\n']);
for nm = {'m1', 'g', 'l1', 'M22', 'k_swing', 'V_swing', 'k_arm_sw'}
    d = find(fn, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter';
end
pT0 = find(fn, '-isa', 'Stateflow.Data', 'Name', 'theta0');
pW0 = find(fn, '-isa', 'Stateflow.Data', 'Name', 'dtheta0');
add_line(C, 'Demux/1', sprintf('MATLAB Function/%d', pT0.Port), 'autorouting', 'on');
add_line(C, 'Demux/3', sprintf('MATLAB Function/%d', pW0.Port), 'autorouting', 'on');

try, Simulink.BlockDiagram.arrangeSystem(C); catch, end

%% 12) External mode (XCP over the USB serial link) + live dashboard
add_external_mode_dashboard(m, C);

save_system(m);
fprintf(['Saved %s.slx\n' ...
         '  -> measure V_dz and th1_offset, set them in params/furuta_params_analysis_final.m (section 8)\n' ...
         '  -> Hardware tab > Monitor & Tune: builds, flashes and connects the live dashboard (COM%s).\n'], ...
         dst, ext_com_port(m));
end

% -------------------------------------------------------------------------
function add_external_mode_dashboard(m, C)
% ---- External mode: XCP on Serial over the USB cable (Serial 0, 921600 baud)
cs = getActiveConfigSet(m);
set_param(cs, 'ExtMode', 'on');
set_param(cs, 'ExtModeStaticAlloc', 'off');             % unused by XCP (a harmless warning about it remains)
codertarget.data.setParameterValue(cs, 'ExtMode.Configuration', 'XCP on Serial');
set_param(cs, 'StopTime', 'inf');                       % run until Stop is pressed
set_param(cs, 'DefaultParameterBehavior', 'Tunable');   % gains / switches editable live
set_param(m, 'SimulationMode', 'external');

% ---- signals made observable (test points) for the dashboard
sig = @(blk, port) mk_sig([m '/' blk], port);
S.th0   = sig('Rad2Deg_0', 1);
S.th1   = sig('Rad2Deg_1', 1);
S.w0    = sig('motor_encoder/Theta0_Dot_LPF', 1);
S.w1    = sig('pendulum_encoder/Theta1_Dot_LPF', 1);
S.u     = sig('Final_Voltage_Sat', 1);                  % controller command
S.Vmot  = sig('motor_drive/Comp_Sat', 1);               % voltage actually applied
S.mode  = sig('Controller/Chart', 1);

% ---- dashboard, placed to the right of the existing diagram
pos =cellfun(@(b) get_param(b, 'Position'), find_system(m, 'SearchDepth', 1, 'Type', 'block'), 'UniformOutput', false);
pos = vertcat(pos{:}); x0 = max(pos(:,3)) + 120; y0 = min(pos(:,2));
area = @(c, r, w, h) [x0 + c, y0 + r, x0 + c + w, y0 + r + h];
L = 'simulink_hmi_blocks/';

add_dash([L 'Dashboard Scope'], [m '/Dash_Angles'], area(0, 0, 420, 200), {S.th0, S.th1}, ...
    'TimeSpan', '10', 'YLimits', [-250 250]);
add_dash([L 'Dashboard Scope'], [m '/Dash_Voltage'], area(0, 220, 420, 160), {S.u, S.Vmot}, ...
    'TimeSpan', '10', 'YLimits', [-11 11]);
add_dash([L 'Dashboard Scope'], [m '/Dash_Velocities'], area(0, 400, 420, 160), {S.w0, S.w1}, ...
    'TimeSpan', '10', 'YLimits', [-30 30]);
add_dash([L 'Gauge'], [m '/Gauge_theta1_deg'], area(450, 0, 160, 160), S.th1, 'Limits', [-180 180]);
add_dash([L 'Gauge'], [m '/Gauge_theta0_deg'], area(630, 0, 160, 160), S.th0, 'Limits', [-240 240]);
add_dash([L 'Display'], [m '/Hybrid_Mode'], area(450, 190, 160, 50), S.mode);
lamp = add_dash([L 'Lamp'], [m '/Mode_Lamp'], area(630, 180, 70, 70), S.mode);
try   % green = stabilizing (1-3), yellow = swing-up (4), red = Safe_Stop (5)
    set_param(lamp, 'States', {1, 2, 3, 4, 5});
    set_param(lamp, 'StateColors', struct('Value', {1,2,3,4,5}, 'Color', ...
        {[0 .8 0], [0 .8 0], [0 .8 0], [1 .8 0], [1 0 0]}));
catch
end
add_annotation(m, area(450, 255, 340, 40), ...
    'Mode: 1 LQR | 2 Pole placement | 3 PID | 4 Swing-up | 5 SAFE STOP (reset ESP32)');

sw = add_block([L 'Rocker Switch'], [m '/Motor_Enable'], 'Position', area(450, 310, 120, 80));
set_param(sw, 'States', struct('Value', {0, 1}, 'Label', {'OFF', 'ON'}));
set_param(sw, 'Binding', mk_var([m '/Start'], 'Value', 'hw_enable'));
rb = add_block([L 'Radio Button'], [m '/Stabilizer_Select'], 'Position', area(600, 310, 190, 110));
set_param(rb, 'ButtonGroupName', 'Stabilizer (applies at next catch)');
set_param(rb, 'States', struct('Value', {1, 2, 3}, 'Label', {'LQR', 'Pole placement', 'PID'}));
set_param(rb, 'Binding', mk_var([C '/Stab_Mode_Select'], 'Value', 'stab_mode'));
add_annotation(m, area(450, 440, 340, 60), sprintf(['LIVE DASHBOARD (External mode)\n' ...
    'Hardware tab > Monitor & Tune.  Motor_Enable OFF = software stop\n' ...
    '(only while the USB link is alive - keep a hardware e-stop too).']));
end

function s = mk_sig(blk, port)
ph = get_param(blk, 'PortHandles');
set_param(ph.Outport(port), 'TestPoint', 'on');
s = Simulink.HMI.SignalSpecification;
s.BlockPath = Simulink.BlockPath(blk);
s.OutputPortIndex = port;
end

function p = mk_var(blk, prm, name)
% Bind a dashboard control to the base-workspace VARIABLE used by a block
% parameter. (Binding the block parameter itself only works when it holds a
% literal number; Start and Stab_Mode_Select hold hw_enable / stab_mode.)
p = Simulink.HMI.ParamSourceInfo;
p.BlockPath = Simulink.BlockPath(blk);
p.ParamName = prm;
p.VarName = name;
p.WksType = 'base';
end

function h = add_dash(lib, name, pos, binding, varargin)
h = add_block(lib, name, 'Position', pos);
if ~iscell(binding), binding = {binding}; end
if numel(binding) == 1, set_param(h, 'Binding', binding{1}); else, set_param(h, 'Binding', binding); end
for k = 1:2:numel(varargin), set_param(h, varargin{k}, varargin{k+1}); end
end

function add_annotation(m, pos, txt)
a = Simulink.Annotation([m '/' txt]);
a.Position = pos;
end

function c = ext_com_port(m)
c = codertarget.data.getParameterValue(getActiveConfigSet(m), 'HostBoardConnection.ExternalMode_COMPort_specify');
end

% -------------------------------------------------------------------------
function d = sfdata(ch, name, scope)
d = find(ch, '-isa', 'Stateflow.Data', 'Name', name);
if isempty(d), d = Stateflow.Data(ch); d.Name = name; end
d.Scope = scope;
end

function add_vel_filter(sys, derivBlk, outBlk)
p = get_param([sys '/' derivBlk], 'Position');
delete_line(sys, [derivBlk '/1'], [outBlk '/1']);
name = [derivBlk '_LPF'];
add_block('simulink/Discrete/Discrete Filter', [sys '/' name], ...
    'Numerator', '[1-a_vel]', 'Denominator', '[1 -a_vel]', 'SampleTime', '-1', ...
    'Position', p + [70 0 110 0]);
add_line(sys, [derivBlk '/1'], [name '/1'], 'autorouting', 'on');
add_line(sys, [name '/1'], [outBlk '/1'], 'autorouting', 'on');
end
