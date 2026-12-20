% =========================================================================
% setup_project.m  -  RUN THIS FIRST every time you open MATLAB
%   1) puts every project folder on the MATLAB path (models find their
%      parameter files and the CAD STEP geometry from any folder)
%   2) loads the ONE authoritative parameter set (final hardware, voltage
%      input) into the base workspace, so the hardware model never picks up
%      stale gains left over from an older script.
% =========================================================================
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'params'), ...
        fullfile(root, 'simulation'), ...
        fullfile(root, 'hardware'), ...
        fullfile(root, 'analysis'), ...
        fullfile(root, 'dashboard'), ...
        fullfile(root, 'cad'), ...
        fullfile(root, 'cad', 'step'));

% Simulink build/cache files go to a scratch folder instead of cluttering the project
cacheDir = fullfile(root, 'work');
if ~exist(cacheDir, 'dir'), mkdir(cacheDir); end
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, 'createDir', true);

furuta_params_analysis_final;     % authoritative parameters + K_lqr, K_pp, K_pid
fprintf('\nProject ready. Parameters: params/furuta_params_analysis_final.m\n');
fprintf('  Simulation : simulation/Furuta_phase3.slx\n');
fprintf('  Hardware   : hardware/Furuta_Pendulum_Control_fixed.slx\n');
fprintf('  Dashboard  : FurutaDigitalTwinDashboard\n');
