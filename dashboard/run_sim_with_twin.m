%RUN_SIM_WITH_TWIN Open the Dashboard + 3D Digital Twin with Simulation (Furuta_phase3).
%   Waits in Ready state (180 deg hanging down) until you press Start.
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_project;
app = FurutaDigitalTwinDashboard('Simulation (Furuta_phase3)', false);
