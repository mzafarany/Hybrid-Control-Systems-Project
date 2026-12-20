%RUN_HARDWARE_TWIN Launch the Live ESP32 HIL Dashboard + 3D Digital Twin.
%   Before pressing Start:
%     1. Connect the ESP32 via USB (check COM port; default COM4).
%     2. Hold the pendulum still, hanging straight down.
%     3. Keep Motor Enable OFF until live angles appear and move in the right sign.
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_project;
app = FurutaDigitalTwinDashboard('Live Hardware (ESP32 HIL)');
