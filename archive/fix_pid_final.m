function fix_pid_final
% Puts the working PID (mode 3) back into the FINAL Furuta_phase3.slx
% Run it from the folder that has Furuta_phase3.slx and furuta_params_analysis_final.m

mdl = 'Furuta_phase3';
sw  = sprintf('Multiport\nSwitch');

%% 0) K_pid in the final parameter file (only added once)
pf = 'furuta_params_analysis_final.m';
txt = fileread(pf);
if ~contains(txt, 'K_pid')
    fid = fopen(pf, 'a');
    fprintf(fid, '\n%%%% PID = state feedback on [arm error, theta1, dtheta0, dtheta1, integral of arm error]\n');
    fprintf(fid, 'Aa = [A, zeros(4,1); 1 0 0 0, 0];\n');
    fprintf(fid, 'Ba = [B; 0];\n');
    fprintf(fid, 'p_pid = [-8+6j, -8-6j, -20, -2.5+2j, -2.5-2j];\n');
    fprintf(fid, 'K_pid = place(Aa, Ba, p_pid);\n');
    fprintf(fid, 'Kp0 = K_pid(1); Kp1 = K_pid(2); Kd0 = K_pid(3); Kd1 = K_pid(4); Ki0 = K_pid(5);\n');
    fprintf(fid, 'disp(''PID gain K_pid = [Kp0 Kp1 Kd0 Kd1 Ki0] =''); disp(K_pid);\n');
    fclose(fid);
    disp('K_pid added to furuta_params_analysis_final.m');
end

%% 1) open the model and point its data file to THIS folder
load_system(mdl);
ws = get_param(mdl, 'ModelWorkspace');
ws.DataSource = 'MATLAB File';
ws.FileName = fullfile(pwd, 'CADFullAssembly_DataFile1.m');
ws.reload;
open_system(mdl);

if getSimulinkBlockHandle([mdl '/x_pid']) > 0
    disp('PID already fixed in this model - nothing to do.'); return
end

%% 2) remove the old PID branch (Constant 0 -> Sum -> PID Controller)
try, delete_line(mdl, 'Constant/1', 'Sum/1'); end
try, delete_line(mdl, 'Furuta_Plant/3', 'Sum/2'); end
try, delete_line(mdl, 'Sum/1', 'PID Controller/1'); end
try, delete_line(mdl, 'PID Controller/1', [sw '/4']); end
for b = {'Constant', 'Sum', 'PID Controller'}
    try, delete_block([mdl '/' b{1}]); end
end

%% 3) chart: remember the arm angle at the catch (th0_ref)
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/Chart']);
if isempty(find(ch, '-isa', 'Stateflow.Data', 'Name', 'theta0'))
    d1 = Stateflow.Data(ch); d1.Name = 'theta0';  d1.Scope = 'Input';
end
if isempty(find(ch, '-isa', 'Stateflow.Data', 'Name', 'th0_ref'))
    d2 = Stateflow.Data(ch); d2.Name = 'th0_ref'; d2.Scope = 'Output';
end
st = find(ch, '-isa', 'Stateflow.State', 'Name', 'Stabilization');
st.LabelString = sprintf('Stabilization\nentry:\nmode = 3;\nth0_ref = theta0;');

%% 4) new PID = one gain block on [arm error, theta1_w, dtheta0, dtheta1, integral]
p = get_param([mdl '/Gain1'], 'Position');   % K_pp gain -> place new blocks below it
x0 = p(1); y0 = p(4) + 60;
add_block('simulink/Math Operations/Sum', [mdl '/arm error'], 'Inputs', '+-', ...
    'Position', [x0-170 y0 x0-150 y0+20]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/entered Stabilization'], ...
    'relop', '==', 'const', '3', 'Position', [x0-170 y0+60 x0-110 y0+90]);
add_block('simulink/Continuous/Integrator', [mdl '/Integral of arm error'], 'ExternalReset', 'rising', ...
    'Position', [x0-90 y0+20 x0-50 y0+60]);
add_block('simulink/Signal Routing/Mux', [mdl '/x_pid'], 'Inputs', '5', ...
    'Position', [x0-20 y0-20 x0-15 y0+80]);
add_block('simulink/Math Operations/Gain', [mdl '/PID  V = -K_pid x'], 'Gain', '-K_pid', ...
    'Multiplication', 'Matrix(K*u)', 'Position', [x0+10 y0+10 x0+90 y0+50]);

add_line(mdl, 'Furuta_Plant/1', 'arm error/1', 'autorouting', 'on');     % theta0
add_line(mdl, 'Furuta_Plant/1', 'Chart/3', 'autorouting', 'on');         % theta0 into chart
add_line(mdl, 'Chart/2', 'arm error/2', 'autorouting', 'on');            % th0_ref
add_line(mdl, 'Chart/1', 'entered Stabilization/1', 'autorouting', 'on');
add_line(mdl, 'arm error/1', 'Integral of arm error/1', 'autorouting', 'on');
add_line(mdl, 'entered Stabilization/1', 'Integral of arm error/2', 'autorouting', 'on');
add_line(mdl, 'arm error/1', 'x_pid/1', 'autorouting', 'on');
add_line(mdl, 'MATLAB Function/1', 'x_pid/2', 'autorouting', 'on');      % theta1_w
add_line(mdl, 'Furuta_Plant/2', 'x_pid/3', 'autorouting', 'on');         % dtheta0
add_line(mdl, 'Furuta_Plant/4', 'x_pid/4', 'autorouting', 'on');         % dtheta1
add_line(mdl, 'Integral of arm error/1', 'x_pid/5', 'autorouting', 'on');
add_line(mdl, 'x_pid/1', 'PID  V = -K_pid x/1', 'autorouting', 'on');
add_line(mdl, 'PID  V = -K_pid x/1', [sw '/4'], 'autorouting', 'on');

save_system(mdl);
disp('PID fixed and model saved. Chart is now on mode = 3 (PID). Press Run.');
end
