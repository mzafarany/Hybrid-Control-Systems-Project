function apply_tuning
% =========================================================================
% apply_tuning.m - builds Furuta_Pendulum_Control_tuned.slx from the WORKING
% model Furuta_Pendulum_Control_fixed.slx. The working model is only read,
% never saved. Changes (see docs/Tuning_From_Rig_Data.md):
%   1. Parameters come from params/furuta_params_tuned.m
%   2. Friction_Comp block: extra voltage to break the arm loose
%   3. Swing-up pushes in step with the pendulum (was: blind +/-100 deg sweep)
%   4. Catch window matched to the new swing-up; slower arm re-centering
%   5. Friction slider on the dashboard (fric_scale)
% =========================================================================
src = 'Furuta_Pendulum_Control_fixed'; m = 'Furuta_Pendulum_Control_tuned';
here = fileparts(mfilename('fullpath'));
evalin('base', 'furuta_params_tuned;');
for b = {src, m}, if bdIsLoaded(b{1})
    if strcmp(get_param(b{1}, 'Dirty'), 'on'), error('%s has unsaved changes - save or close it first.', b{1}); end
    close_system(b{1}, 0);
end, end
out = fullfile(here, [m '.slx']);
copyfile(fullfile(here, [src '.slx']), out, 'f'); fileattrib(out, '+w');
load_system(out); C = [m '/Controller'];

% 1) parameters
set_param(m, 'InitFcn', 'furuta_params_tuned;');

% 3) swing-up
fn = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [C '/MATLAB Function']);
fn.Script = strjoin({ ...
 'function [theta1_w, u_swing] = swing_up(theta1, dtheta1, theta0, dtheta0, V_sw_max, G_rig, E_sw_ref, k_sw_E, k_sw_arm) %#ok<INUSD>'
 '% Energy swing-up: push the arm in step with the pendulum'
 'theta1_w = atan2(sin(theta1), cos(theta1));          % 0 = upright'
 'c = cos(theta1_w);'
 'E = 0.5*dtheta1^2 + G_rig*(c - 1);                   % energy / J, 0 at upright'
 'u_swing = min(max(k_sw_E*(E_sw_ref - E), -V_sw_max), V_sw_max) * tanh(dtheta1*c/1.5);'
 'u_swing = u_swing - k_sw_arm*theta0;                 % keep the arm near the middle'
 'if abs(dtheta1) < 0.3 && abs(theta1_w) > 2.8         % hanging still: start moving'
 '    if theta0 > 1e-3, u_swing = -V_sw_max; else, u_swing = V_sw_max; end'
 'end'
 'end'}, newline);
for nm = {'V_sw_max', 'G_rig', 'E_sw_ref', 'k_sw_E', 'k_sw_arm'}
    d = find(fn, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter'; d.Tunable = true;
end

% 4) supervisor: catch window and slower return of the arm to 0
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [C '/Chart']);
st = find(ch, '-isa', 'Stateflow.State', 'Name', 'Stabilization');
replace_once(st, '0.996', '0.998');
hit = 0;
for t = find(ch, '-isa', 'Stateflow.Transition').'
    if contains(t.LabelString, 'abs(theta1_w) < 0.38')
        t.LabelString = '[abs(theta1_w) < 0.32 && abs(dtheta1) < 7.5 && abs(dtheta0) < 11]'; hit = hit + 1;
    end
end
assert(hit == 1, 'Catch transition not found - the working model has changed.');

% 2) friction compensation between the controller switch and the enable gate
g = [C '/Gate_And_Capture']; sw = get_param([C '/' sprintf('Multiport\nSwitch')], 'Handle');
pc = get_param(g, 'PortConnectivity'); k = find(arrayfun(@(p) isequal(p.SrcBlock, sw), pc), 1);
assert(~isempty(k), 'Gate_And_Capture is not fed by the Multiport Switch.');
gp = get_param(g, 'PortHandles'); sp = get_param(sw, 'PortHandles');
ln = get_param(gp.Inport(k), 'Line'); delete_line(C, sp.Outport(1), gp.Inport(k));
pos = get_param(g, 'Position');
f = [C '/Friction_Comp'];
add_block('simulink/User-Defined Functions/MATLAB Function', f, 'Position', pos + [-150 90 -80 130]);
fc = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', f);
fc.Script = strjoin({ ...
 'function v = friction_comp(u, dtheta0, mode, scale, V_fric_run, V_fric_brk, w_fric, u_fric)'
 '% Adds the voltage the gearbox needs: more when the arm is still, less when it moves'
 'v = u;'
 'if mode <= 4'
 '    Vf = V_fric_run + (V_fric_brk - V_fric_run)*exp(-abs(dtheta0)/w_fric);'
 '    v = u + scale*Vf*tanh(u/u_fric);'
 'end'
 'end'}, newline);
for nm = {'V_fric_run', 'V_fric_brk', 'w_fric', 'u_fric'}
    d = find(fc, '-isa', 'Stateflow.Data', 'Name', nm{1}); d.Scope = 'Parameter'; d.Tunable = true;
end
add_block('simulink/Sources/Constant', [C '/Friction_Scale'], 'Value', 'fric_scale', 'Position', pos + [-260 170 -240 160]);
fp = get_param(f, 'PortHandles');
add_line(C, sp.Outport(1), fp.Inport(1), 'autorouting', 'on');
add_line(C, 'Demux/3', 'Friction_Comp/2', 'autorouting', 'on');
add_line(C, 'Chart/1', 'Friction_Comp/3', 'autorouting', 'on');
add_line(C, 'Friction_Scale/1', 'Friction_Comp/4', 'autorouting', 'on');
add_line(C, fp.Outport(1), gp.Inport(k), 'autorouting', 'on');

% 5) dashboard slider
q = get_param([m '/Motor_Enable'], 'Position');
s = add_block('simulink_hmi_blocks/Slider', [m '/Friction_Slider'], 'Position', [q(1) q(4)+140 q(1)+340 q(4)+200]);
set_param(s, 'Limits', [0 1.5]);
b = Simulink.HMI.ParamSourceInfo; b.BlockPath = Simulink.BlockPath([C '/Friction_Scale']);
b.ParamName = 'Value'; b.VarName = 'fric_scale'; b.WksType = 'base';
set_param(s, 'Binding', b);

save_system(m); close_system(m, 0);
fprintf('Saved %s.slx (the working model was not changed).\n', m);
end

function replace_once(obj, a, b)
assert(contains(obj.LabelString, a), '"%s" not found - the working model has changed.', a);
obj.LabelString = strrep(obj.LabelString, a, b);
end
