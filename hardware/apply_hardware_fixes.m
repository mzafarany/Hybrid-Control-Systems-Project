function apply_hardware_fixes
% =========================================================================
% apply_hardware_fixes.m
% Builds hardware/Furuta_Pendulum_Control_fixed.slx from the original HIL
% model (the original is left untouched). Fixes, in order of impact
% (see docs/Hardware_vs_Simulation_Analysis.md and analysis/hardware_gap_study.m):
%   1. Motor dead-zone compensation        u' = u + V_dz*tanh(u/0.25)
%   2. Low-pass filtered encoder velocities (raw d/dt of a 5 ms encoder
%      gives 1.4 rad/s & 0.52 rad/s steps -> ~8 V of voltage noise via LQR)
%   3. Pendulum encoder zero trim          (Bias = pi - th1_offset)
%   4. Arm soft limit + enable flag         (motor off if |theta0| > th0_limit)
%   5. InitFcn reloads furuta_params_analysis_final before every build, so
%      the ESP32 never gets stale gains from another script in the workspace.
% Run setup_project.m first. Requires the Simulink Support Package for Arduino.
% =========================================================================
src = 'Furuta_Pendulum_Control';
dst = 'Furuta_Pendulum_Control_fixed';
here = fileparts(mfilename('fullpath'));
evalin('base', 'furuta_params_analysis_final;');

load_system(fullfile(here, [src '.slx']));
save_system(src, fullfile(here, [dst '.slx']));     % work on a copy
close_system(src, 0);
m = dst;

%% 5) always load the authoritative parameters before build / run
set_param(m, 'InitFcn', 'furuta_params_analysis_final;');

%% 2) filtered velocities:  Discrete Derivative -> 1st-order low-pass -> out
add_vel_filter([m '/motor_encoder'],    'Theta0_Dot', 'theta0_dot');
add_vel_filter([m '/pendulum_encoder'], 'Theta1_Dot', 'theta1_dot');

%% 3) pendulum zero trim
set_param([m '/State_Assembler/Bias'], 'Bias', 'pi - th1_offset');

%% 1) dead-zone compensation inside motor_drive (before Abs / direction logic)
s = [m '/motor_drive'];
pIn = get_param([s '/Control_Action'], 'Position');
for d = {'Abs_Volt/1', 'IN1_High/1', 'IN2_High/1'}
    delete_line(s, 'Control_Action/1', d{1});
end
add_block('simulink/User-Defined Functions/Fcn', [s '/DeadZone_Comp'], ...
    'Expr', 'u + V_dz*tanh(u/0.25)', 'Position', pIn + [60 -5 140 5]);
add_block('simulink/Discontinuities/Saturation', [s '/Comp_Sat'], ...
    'UpperLimit', 'V_max', 'LowerLimit', '-V_max', 'Position', pIn + [170 0 200 0]);
add_line(s, 'Control_Action/1', 'DeadZone_Comp/1', 'autorouting', 'on');
add_line(s, 'DeadZone_Comp/1', 'Comp_Sat/1',      'autorouting', 'on');
for d = {'Abs_Volt/1', 'IN1_High/1', 'IN2_High/1'}
    add_line(s, 'Comp_Sat/1', d{1}, 'autorouting', 'on');
end

%% 4) enable flag + arm soft limit:  Start = hw_enable * (|theta0| <= th0_limit)
set_param([m '/Start'], 'Value', 'hw_enable');
pS = get_param([m '/Start'], 'Position');
delete_line(m, 'Start/1', 'Controller/1');
add_block('simulink/Math Operations/Abs', [m '/abs_theta0'], 'Position', pS + [0 70 0 70]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [m '/Arm_Within_Limit'], ...
    'relop', '<=', 'const', 'th0_limit', 'Position', pS + [50 70 90 70]);
add_block('simulink/Signal Attributes/Data Type Conversion', [m '/Limit_to_double'], ...
    'OutDataTypeStr', 'double', 'Position', pS + [110 70 140 70]);
add_block('simulink/Math Operations/Product', [m '/Enable_Gate'], 'Position', pS + [170 20 190 40]);
add_line(m, 'motor_encoder/1', 'abs_theta0/1', 'autorouting', 'on');
add_line(m, 'abs_theta0/1', 'Arm_Within_Limit/1', 'autorouting', 'on');
add_line(m, 'Arm_Within_Limit/1', 'Limit_to_double/1', 'autorouting', 'on');
add_line(m, 'Start/1', 'Enable_Gate/1', 'autorouting', 'on');
add_line(m, 'Limit_to_double/1', 'Enable_Gate/2', 'autorouting', 'on');
add_line(m, 'Enable_Gate/1', 'Controller/1', 'autorouting', 'on');

save_system(m);
fprintf(['Saved %s.slx\n  -> set V_dz and th1_offset in params/furuta_params_analysis_final.m\n' ...
         '  -> then Build, Deploy & Start on the ESP32.\n'], dst);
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
