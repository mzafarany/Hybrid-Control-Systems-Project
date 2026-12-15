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
sfdata(ch, 'stab_mode', 'Parameter');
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
save_system(m);
fprintf(['Saved %s.slx\n' ...
         '  -> measure V_dz and th1_offset, set them in params/furuta_params_analysis_final.m (section 8)\n' ...
         '  -> choose stab_mode (1 LQR, 2 PP, 3 PID), then Build, Deploy & Start on the ESP32.\n'], dst);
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
