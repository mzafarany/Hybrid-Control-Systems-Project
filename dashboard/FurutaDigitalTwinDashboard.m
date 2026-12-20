classdef FurutaDigitalTwinDashboard < handle
%FURUTADIGITALTWINDASHBOARD Real-Time Dashboard & 3D Digital Twin for the
%Furuta Pendulum (MCT411 / MCT413s / MCT414).
%
%   Supports 4 operating modes:
%     1. Live Hardware (ESP32 HIL) - streams live from Furuta_Pendulum_Control_fixed.slx
%        during Hardware > Monitor & Tune (External Mode).
%     2. Simulation (Furuta_phase3) - streams live from Simscape Multibody model.
%     3. Desktop Twin (Realistic Plant) - instant discrete 2 ms nonlinear plant
%        with encoder quantization, LPF, dead zone, live controller switching,
%        Motor Enable, and Tap Disturbance injection.
%     4. Replay Hardware Log - plays back data/hw_run.mat (or any exported run).
%
%   Usage:
%     setup_project;
%     app = FurutaDigitalTwinDashboard;

    properties
        Fig
        Twin3D FurutaTwin3D
    end

    properties (Access = private)
        % Top bar controls
        SourceDrop
        StabGroup
        MotorSwitch
        StartBtn
        StopBtn
        DisturbBtn
        ExportBtn
        MinBtn
        MaxBtn
        CloseBtn
        ViewDrop
        SpeedDrop
        SimscapeChk
        ModeLamp
        ModeBadge
        StatusLabel

        % Telemetry axes & lines
        AxTh1
        AxTh0
        AxVolt
        AxVel
        LineTh1
        LineTh0
        LineU
        LineVmot
        LineW0
        LineW1

        % Live value readouts & metrics table
        ValTh0
        ValTh1
        ValW0
        ValW1
        ValU
        ValTime
        ValCatch
        MetricsTable

        % Runtime state
        LoopTimer
        IsRunning (1,1) logical = false
        SourceMode (1,1) string = "Desktop Twin (Realistic Plant)"
        StabMode (1,1) double = 1          % 1=LQR, 2=PP, 3=PID
        MotorEnabled (1,1) logical = true

        % Recorded buffer for current run
        BufT double = []
        BufTh0 double = []     % deg
        BufTh1 double = []     % wrapped deg
        BufW0 double = []      % rad/s
        BufW1 double = []      % rad/s
        BufU double = []       % V
        BufVmot double = []    % V
        BufMode double = []    % 1..6

        % Desktop twin plant state
        P struct
        DeskX double = [0; pi; 0; 0]
        DeskPrevTh double = [0; pi]
        DeskVf double = [0; 0]
        DeskPrevU (1,1) double = 0
        DeskIntErr (1,1) double = 0
        DeskState (1,1) double = 6   % 6=Idle, 4=SwingUp, 1..3=Stab, 5=SafeStop
        DeskTh0Ref (1,1) double = 0
        DeskT (1,1) double = 0
        DeskTick (1,1) double = 0

        % Replay & Sim playback state
        ReplayData struct
        ReplayIdx (1,1) double = 1
        PlaybackSpeed (1,1) double = 1.0
        SimPlayTime (1,1) double = 0
        SimPlayCursor (1,1) double = 1
        SimAllT double = []
        SimAllTh0 double = []
        SimAllTh1 double = []
        SimAllW0 double = []
        SimAllW1 double = []
        SimAllU double = []
        SimAllVmot double = []
        SimAllMode double = []
        SimRunFinished (1,1) logical = false
        SimHandOff (1,1) logical = false
        SimHandX double = [0; pi; 0; 0]
        SimHandTh0Ref (1,1) double = 0
        SimHandIntErr (1,1) double = 0
        SimHandState (1,1) double = 4
        SimHandT (1,1) double = 0
        IsMaximized (1,1) logical = false

        % Simulink / HIL state
        ActiveModel char = ''
        LastPlotDraw uint64
        LastMetricsDraw uint64
    end

    methods
        function obj = FurutaDigitalTwinDashboard(autoStartMode, autoStart)
            obj.loadParams();
            obj.buildUI();
            obj.LastPlotDraw = tic;
            obj.LastMetricsDraw = tic;

            if nargin >= 1 && ~isempty(autoStartMode)
                obj.SourceDrop.Value = char(autoStartMode);
                obj.onSourceChanged();
            end
            if nargin >= 2 && islogical(autoStart) && autoStart
                obj.startRun();
            end
        end

        function delete(obj)
            obj.stopRun();
            if ~isempty(obj.Fig) && isvalid(obj.Fig)
                delete(obj.Fig);
            end
        end
    end

    methods (Access = private)
        function loadParams(obj)
            evalin('base', 'furuta_params_analysis_final;');
            obj.P = struct();
            vars = {'g','k','Rm','Lm','Kt','Kb','Jm','Dm','N','V_max', ...
                    'm1','L0','L1','l1','M11','M22','M12','Lzz_SW', ...
                    'b0_eff','b1','K_lqr','K_pp','K_pid','k_swing', ...
                    'Ts_hw','fc_vel','a_vel','V_dz','V_dz_scale','V_dz_eps', ...
                    'th1_offset','th0_limit','V_swing','k_arm_sw', ...
                    'K_lqr_hw','K_pp_hw','K_pid_hw'};
            for i = 1:numel(vars)
                obj.P.(vars{i}) = evalin('base', vars{i});
            end
        end

        function buildUI(obj)
            scr = get(0, 'ScreenSize');
            figW = min(1380, max(1060, round(0.92 * scr(3))));
            figH = min(800,  max(640,  round(0.85 * scr(4))));
            figX = max(10, round((scr(3) - figW) / 2));
            figY = max(40, round((scr(4) - figH) / 2));

            obj.Fig = uifigure('Name', 'Furuta Pendulum — Digital Twin & Real-Time Dashboard', ...
                'Position', [figX figY figW figH], ...
                'Color', [0.08 0.09 0.12], ...
                'CloseRequestFcn', @(~,~) obj.onClose());

            rootGrid = uigridlayout(obj.Fig, [2, 1], ...
                'RowHeight', {76, '1x'}, 'Padding', [10 10 10 10], 'RowSpacing', 8, ...
                'BackgroundColor', [0.08 0.09 0.12]);

            % ==================== TOP CONTROL BAR ====================
            topPanel = uipanel(rootGrid, 'BackgroundColor', [0.13 0.15 0.20], ...
                'BorderType', 'line', 'HighlightColor', [0.25 0.30 0.40]);
            topGrid = uigridlayout(topPanel, [2, 9], ...
                'RowHeight', {24, 34}, ...
                'ColumnWidth', {215, 232, 96, 74, 74, 112, 96, '1x', 112}, ...
                'Padding', [8 6 8 6], 'ColumnSpacing', 6, 'RowSpacing', 2, ...
                'BackgroundColor', [0.13 0.15 0.20]);

            lblStyle = {'FontColor', [0.75 0.80 0.90], 'FontSize', 11, 'FontWeight', 'bold'};
            uilabel(topGrid, 'Text', 'Data Source (Sim / HIL / Replay)', lblStyle{:});
            uilabel(topGrid, 'Text', 'Stabilizer Controller', lblStyle{:});
            uilabel(topGrid, 'Text', 'Motor Enable', lblStyle{:});
            uilabel(topGrid, 'Text', '', lblStyle{:});
            uilabel(topGrid, 'Text', '', lblStyle{:});
            uilabel(topGrid, 'Text', 'Disturbance Test', lblStyle{:});
            uilabel(topGrid, 'Text', 'Report Data', lblStyle{:});
            uilabel(topGrid, 'Text', 'Hybrid Supervisory State', lblStyle{:});
            uilabel(topGrid, 'Text', 'Window', lblStyle{:}, 'HorizontalAlignment', 'center');

            obj.SourceDrop = uidropdown(topGrid, ...
                'Items', {'Desktop Twin (Realistic Plant)', ...
                          'Simulation (Furuta_phase3)', ...
                          'Live Hardware (ESP32 HIL)', ...
                          'Replay Hardware Log (data/hw_run.mat)'}, ...
                'Value', 'Desktop Twin (Realistic Plant)', ...
                'BackgroundColor', [0.18 0.21 0.28], 'FontColor', [1 1 1], ...
                'ValueChangedFcn', @(~,~) obj.onSourceChanged());

            obj.StabGroup = uibuttongroup(topGrid, 'BorderType', 'line', ...
                'BackgroundColor', [0.90 0.92 0.95], ...
                'SelectionChangedFcn', @(~,e) obj.onStabChanged(e));
            rbNames = {'LQR', 'Pole Place', 'PID'};
            rbX = [6, 68, 164];
            rbW = [58, 92, 58];
            for k = 1:3
                uiradiobutton(obj.StabGroup, 'Text', rbNames{k}, ...
                    'Position', [rbX(k), 5, rbW(k), 22], ...
                    'FontColor', [0.10 0.12 0.16], 'FontWeight', 'bold', ...
                    'UserData', k, 'Value', k == 1);
            end

            obj.MotorSwitch = uiswitch(topGrid, 'rocker', ...
                'Items', {'OFF', 'ON'}, 'ItemsData', [false true], 'Value', true, ...
                'Orientation', 'horizontal', 'FontColor', [0.95 0.95 1], ...
                'ValueChangedFcn', @(~,~) obj.onMotorSwitchChanged());

            obj.StartBtn = uibutton(topGrid, 'Text', 'Start', ...
                'BackgroundColor', [0.16 0.62 0.35], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) obj.startRun());

            obj.StopBtn = uibutton(topGrid, 'Text', 'Stop', ...
                'BackgroundColor', [0.75 0.22 0.22], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'Enable', 'off', 'ButtonPushedFcn', @(~,~) obj.stopRun());

            obj.DisturbBtn = uibutton(topGrid, 'Text', 'Tap Pendulum', ...
                'BackgroundColor', [0.80 0.52 0.12], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) obj.onDisturb());

            obj.ExportBtn = uibutton(topGrid, 'Text', 'Export Run', ...
                'BackgroundColor', [0.24 0.42 0.72], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) obj.onExport());

            statusBox = uigridlayout(topGrid, [1, 2], 'ColumnWidth', {24, '1x'}, ...
                'Padding', [0 0 0 0], 'ColumnSpacing', 6, 'BackgroundColor', [0.13 0.15 0.20]);
            obj.ModeLamp = uilamp(statusBox, 'Color', [0.55 0.60 0.68]);
            obj.ModeBadge = uilabel(statusBox, 'Text', 'IDLE (Mode 6)', ...
                'FontColor', [1 1 1], 'FontWeight', 'bold', 'FontSize', 12);

            winBox = uigridlayout(topGrid, [1, 3], 'ColumnWidth', {'1x', '1x', '1x'}, ...
                'Padding', [0 0 0 0], 'ColumnSpacing', 4, 'BackgroundColor', [0.13 0.15 0.20]);
            obj.MinBtn = uibutton(winBox, 'Text', '_', 'Tooltip', 'Minimize Window', ...
                'BackgroundColor', [0.22 0.26 0.34], 'FontColor', [1 1 1], 'FontWeight', 'bold', 'FontSize', 13, ...
                'ButtonPushedFcn', @(~,~) obj.onMinimize());
            obj.MaxBtn = uibutton(winBox, 'Text', 'Max', 'Tooltip', 'Maximize / Restore Window', ...
                'BackgroundColor', [0.22 0.26 0.34], 'FontColor', [1 1 1], 'FontWeight', 'bold', 'FontSize', 10, ...
                'ButtonPushedFcn', @(~,~) obj.onToggleMaximize());
            obj.CloseBtn = uibutton(winBox, 'Text', 'X', 'Tooltip', 'Close Dashboard', ...
                'BackgroundColor', [0.75 0.22 0.22], 'FontColor', [1 1 1], 'FontWeight', 'bold', 'FontSize', 12, ...
                'ButtonPushedFcn', @(~,~) obj.onClose());

            % ==================== MAIN BODY (2 COLUMNS) ====================
            bodyGrid = uigridlayout(rootGrid, [1, 2], ...
                'ColumnWidth', {'1.05x', '1.35x'}, 'Padding', [0 0 0 0], 'ColumnSpacing', 10, ...
                'BackgroundColor', [0.08 0.09 0.12]);

            % -------- LEFT COLUMN: 3D DIGITAL TWIN + LIVE READOUTS --------
            leftPanel = uipanel(bodyGrid, 'Title', '  3D Digital Twin (Synchronized Physical Geometry)', ...
                'BackgroundColor', [0.12 0.14 0.18], 'ForegroundColor', [0.90 0.94 1.0], ...
                'FontWeight', 'bold', 'FontSize', 12);
            leftGrid = uigridlayout(leftPanel, [3, 1], ...
                'RowHeight', {'1x', 32, 118}, 'Padding', [8 6 8 8], 'RowSpacing', 6, ...
                'BackgroundColor', [0.12 0.14 0.18]);

            ax3d = uiaxes(leftGrid);
            obj.Twin3D = FurutaTwin3D(ax3d, obj.P.L0, obj.P.L1);

            viewBar = uigridlayout(leftGrid, [1, 7], ...
                'ColumnWidth', {62, 114, 46, 78, 122, 76, '1x'}, 'Padding', [0 0 0 0], 'ColumnSpacing', 5, ...
                'BackgroundColor', [0.12 0.14 0.18]);
            uilabel(viewBar, 'Text', 'Camera:', 'FontColor', [0.8 0.85 0.95], 'FontWeight', 'bold');
            obj.ViewDrop = uidropdown(viewBar, ...
                'Items', {'Isometric 3D', 'Front (Pendulum th1)', 'Top (Arm th0)', 'Side'}, ...
                'ItemsData', {'iso', 'front', 'top', 'side'}, 'Value', 'iso', ...
                'BackgroundColor', [0.18 0.21 0.28], 'FontColor', [1 1 1], ...
                'ValueChangedFcn', @(~,~) obj.Twin3D.setViewPreset(obj.ViewDrop.Value));
            uilabel(viewBar, 'Text', 'Speed:', 'FontColor', [0.8 0.85 0.95], 'FontWeight', 'bold');
            obj.SpeedDrop = uidropdown(viewBar, ...
                'Items', {'0.5x Slow', '1x Real', '2x Fast'}, ...
                'ItemsData', [0.5, 1.0, 2.0], 'Value', 1.0, ...
                'BackgroundColor', [0.18 0.21 0.28], 'FontColor', [1 1 1], ...
                'ValueChangedFcn', @(~,~) obj.onSpeedChanged());
            obj.SimscapeChk = uicheckbox(viewBar, 'Text', 'Simscape 3D', 'Value', false, ...
                'FontColor', [0.85 0.92 1.0], 'FontWeight', 'bold');
            uibutton(viewBar, 'Text', 'Clear Trail', ...
                'BackgroundColor', [0.22 0.26 0.34], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) obj.Twin3D.resetTrail());
            obj.StatusLabel = uilabel(viewBar, 'Text', 'Ready (180 deg). Press Start.', ...
                'FontColor', [0.70 0.88 0.98], 'HorizontalAlignment', 'right');

            % Live numeric KPI strip
            kpiPanel = uipanel(leftGrid, 'Title', '  Live Sensor & Control Values', ...
                'BackgroundColor', [0.10 0.12 0.16], 'ForegroundColor', [0.85 0.90 0.98], 'FontWeight', 'bold');
            kpiGrid = uigridlayout(kpiPanel, [2, 4], 'Padding', [8 4 8 6], 'RowSpacing', 4, 'ColumnSpacing', 8, ...
                'BackgroundColor', [0.10 0.12 0.16]);
            obj.ValTh1   = obj.makeKpiCard(kpiGrid, 'Pendulum theta1', '0.00 deg', [0.35 0.85 1.0]);
            obj.ValTh0   = obj.makeKpiCard(kpiGrid, 'Arm theta0', '0.00 deg', [0.45 0.90 0.65]);
            obj.ValW1    = obj.makeKpiCard(kpiGrid, 'dtheta1 / dt', '0.00 rad/s', [0.95 0.78 0.35]);
            obj.ValW0    = obj.makeKpiCard(kpiGrid, 'dtheta0 / dt', '0.00 rad/s', [0.85 0.70 0.95]);
            obj.ValU     = obj.makeKpiCard(kpiGrid, 'Control Voltage u', '0.00 V', [1.0 0.50 0.45]);
            obj.ValTime  = obj.makeKpiCard(kpiGrid, 'Run Time', '0.00 s', [0.85 0.90 0.95]);
            obj.ValCatch = obj.makeKpiCard(kpiGrid, 'Catch Time', '-- s', [0.40 0.95 0.55]);
            obj.makeKpiCard(kpiGrid, 'Motor Rail', sprintf('+/-%.1f V', obj.P.V_max), [0.65 0.70 0.78]);

            % -------- RIGHT COLUMN: TELEMETRY PLOTS + BENCHMARK METRICS --------
            rightGrid = uigridlayout(bodyGrid, [2, 1], ...
                'RowHeight', {'1.35x', '0.85x'}, 'Padding', [0 0 0 0], 'RowSpacing', 8, ...
                'BackgroundColor', [0.08 0.09 0.12]);

            plotsPanel = uipanel(rightGrid, 'Title', '  Real-Time Telemetry Signals', ...
                'BackgroundColor', [0.12 0.14 0.18], 'ForegroundColor', [0.90 0.94 1.0], ...
                'FontWeight', 'bold', 'FontSize', 12);
            plotsGrid = uigridlayout(plotsPanel, [2, 2], 'Padding', [6 4 12 6], 'RowSpacing', 6, 'ColumnSpacing', 8, ...
                'BackgroundColor', [0.12 0.14 0.18]);

            obj.AxTh1  = obj.makeScopeAxes(plotsGrid, 'Pendulum Angle \theta_1 (deg, 0 = upright)', 'deg');
            yline(obj.AxTh1, 0, '--', 'Color', [0.35 0.90 0.50], 'LineWidth', 1, 'HandleVisibility', 'off');
            yline(obj.AxTh1,  2, ':', 'Color', [0.45 0.65 0.50], 'HandleVisibility', 'off');
            yline(obj.AxTh1, -2, ':', 'Color', [0.45 0.65 0.50], 'HandleVisibility', 'off');
            obj.LineTh1 = plot(obj.AxTh1, NaN, NaN, 'Color', [0.30 0.85 1.0], 'LineWidth', 1.6);

            obj.AxTh0  = obj.makeScopeAxes(plotsGrid, 'Arm Angle \theta_0 (deg)', 'deg');
            yline(obj.AxTh0,  rad2deg(obj.P.th0_limit), '--', 'Color', [0.95 0.30 0.30], 'HandleVisibility', 'off');
            yline(obj.AxTh0, -rad2deg(obj.P.th0_limit), '--', 'Color', [0.95 0.30 0.30], 'HandleVisibility', 'off');
            obj.LineTh0 = plot(obj.AxTh0, NaN, NaN, 'Color', [0.45 0.92 0.65], 'LineWidth', 1.6);

            obj.AxVolt = obj.makeScopeAxes(plotsGrid, 'Motor Voltage u vs Applied V_{mot} (V)', 'V');
            yline(obj.AxVolt,  obj.P.V_max, '--', 'Color', [0.90 0.35 0.35], 'HandleVisibility', 'off');
            yline(obj.AxVolt, -obj.P.V_max, '--', 'Color', [0.90 0.35 0.35], 'HandleVisibility', 'off');
            obj.LineU    = plot(obj.AxVolt, NaN, NaN, 'Color', [1.0 0.55 0.35], 'LineWidth', 1.4, 'DisplayName', 'u cmd');
            obj.LineVmot = plot(obj.AxVolt, NaN, NaN, 'Color', [0.95 0.85 0.30], 'LineWidth', 1.1, 'DisplayName', 'V_{mot}');
            legend(obj.AxVolt, 'TextColor', [0.85 0.90 0.95], 'Color', [0.10 0.12 0.16], 'Location', 'northeast');

            obj.AxVel  = obj.makeScopeAxes(plotsGrid, 'Angular Velocities (rad/s)', 'rad/s');
            obj.LineW0 = plot(obj.AxVel, NaN, NaN, 'Color', [0.82 0.65 0.98], 'LineWidth', 1.3, 'DisplayName', 'd\theta_0/dt');
            obj.LineW1 = plot(obj.AxVel, NaN, NaN, 'Color', [0.98 0.78 0.35], 'LineWidth', 1.4, 'DisplayName', 'd\theta_1/dt');
            legend(obj.AxVel, 'TextColor', [0.85 0.90 0.95], 'Color', [0.10 0.12 0.16], 'Location', 'northeast');

            % -------- PERFORMANCE BENCHMARKING TABLE --------
            metPanel = uipanel(rightGrid, 'Title', '  Performance Assessment & Benchmarking Metrics (Section 4.7)', ...
                'BackgroundColor', [0.12 0.14 0.18], 'ForegroundColor', [0.90 0.94 1.0], ...
                'FontWeight', 'bold', 'FontSize', 12);
            metGrid = uigridlayout(metPanel, [1, 1], 'Padding', [6 6 6 6], 'BackgroundColor', [0.12 0.14 0.18]);
            obj.MetricsTable = uitable(metGrid, ...
                'ColumnName', {'Metric', 'Value', 'Metric', 'Value'}, ...
                'ColumnWidth', {'3x', '2x', '3x', '2x'}, ...
                'RowName', {}, 'FontSize', 11, ...
                'Data', obj.formatMetricsTable(compute_control_metrics([], [], [], [], [])));
        end

        function valLbl = makeKpiCard(~, parent, titleTxt, initVal, accentCol)
            p = uipanel(parent, 'BackgroundColor', [0.14 0.16 0.22], 'BorderType', 'line', 'HighlightColor', [0.24 0.28 0.38]);
            g = uigridlayout(p, [2, 1], 'RowHeight', {15, '1x'}, 'Padding', [6 2 6 3], 'RowSpacing', 0, ...
                'BackgroundColor', [0.14 0.16 0.22]);
            uilabel(g, 'Text', titleTxt, 'FontColor', [0.70 0.75 0.85], 'FontSize', 10);
            valLbl = uilabel(g, 'Text', initVal, 'FontColor', accentCol, 'FontSize', 14, 'FontWeight', 'bold');
        end

        function ax = makeScopeAxes(~, parent, titleTxt, yLbl)
            ax = uiaxes(parent);
            hold(ax, 'on');
            grid(ax, 'on');
            ax.Color = [0.09 0.10 0.14];
            ax.XColor = [0.75 0.80 0.88];
            ax.YColor = [0.75 0.80 0.88];
            ax.GridColor = [0.35 0.40 0.48];
            ax.GridAlpha = 0.35;
            title(ax, titleTxt, 'Color', [0.92 0.95 1.0], 'FontSize', 10.5, 'FontWeight', 'bold');
            ylabel(ax, yLbl, 'Color', [0.80 0.85 0.92]);
            xlabel(ax, 'Time (s)', 'Color', [0.80 0.85 0.92]);
        end

        function onSourceChanged(obj)
            if obj.IsRunning, obj.stopRun(); end
            obj.SourceMode = string(obj.SourceDrop.Value);
            isDesk = (obj.SourceMode == "Desktop Twin (Realistic Plant)");
            isSim  = (obj.SourceMode == "Simulation (Furuta_phase3)");
            isHil  = (obj.SourceMode == "Live Hardware (ESP32 HIL)");
            obj.DisturbBtn.Enable = matlab.lang.OnOffSwitchState(isDesk || isSim);
            obj.MotorSwitch.Enable = matlab.lang.OnOffSwitchState(isDesk || isHil);
            if isHil
                obj.MotorSwitch.Value = false;
                obj.MotorEnabled = false;
                assignin('base', 'hw_enable', 0);
            end
            obj.StabGroup.Enable   = matlab.lang.OnOffSwitchState(isDesk || isHil || isSim);
            obj.SimscapeChk.Enable = matlab.lang.OnOffSwitchState(isSim);
            obj.Twin3D.update(0, pi, 6);
            obj.StatusLabel.Text = sprintf('Ready (%s). Press Start.', obj.SourceMode);
        end

        function onSpeedChanged(obj)
            obj.PlaybackSpeed = obj.SpeedDrop.Value;
        end

        function onMinimize(obj)
            if ~isempty(obj.Fig) && isvalid(obj.Fig)
                obj.Fig.WindowState = 'minimized';
            end
        end

        function onToggleMaximize(obj)
            if ~isempty(obj.Fig) && isvalid(obj.Fig)
                obj.IsMaximized = ~obj.IsMaximized;
                if obj.IsMaximized
                    obj.Fig.WindowState = 'maximized';
                    obj.MaxBtn.Text = 'Rest';
                else
                    obj.Fig.WindowState = 'normal';
                    obj.MaxBtn.Text = 'Max';
                end
            end
        end

        function onStabChanged(obj, event)
            obj.StabMode = event.NewValue.UserData;
            stabLabels = {'LQR (1)', 'Pole Placement (2)', 'PID (3)'};
            assignin('base', 'stab_mode', obj.StabMode);
            if obj.IsRunning && obj.SourceMode == "Live Hardware (ESP32 HIL)"
                try
                    set_param('Furuta_Pendulum_Control_fixed', 'SimulationCommand', 'update');
                    obj.StatusLabel.Text = sprintf('ESP32 switched live -> %s (no re-flash)', stabLabels{obj.StabMode});
                catch ME
                    obj.StatusLabel.Text = ['Live switch warning: ' ME.message];
                end
            elseif obj.IsRunning && obj.SourceMode == "Simulation (Furuta_phase3)" && ~isempty(obj.BufT)
                if ~obj.SimHandOff
                    obj.enterSimHandOff(0.0);
                end
                if obj.SimHandState <= 3
                    obj.SimHandState = obj.StabMode;
                end
                obj.StatusLabel.Text = sprintf('Sim switched live -> %s', stabLabels{obj.StabMode});
            elseif obj.IsRunning && obj.SourceMode == "Desktop Twin (Realistic Plant)"
                obj.StatusLabel.Text = sprintf('Desktop switched live -> %s', stabLabels{obj.StabMode});
            end
        end

        function onMotorSwitchChanged(obj)
            obj.MotorEnabled = logical(obj.MotorSwitch.Value);
            assignin('base', 'hw_enable', double(obj.MotorEnabled));
            if obj.IsRunning && obj.SourceMode == "Live Hardware (ESP32 HIL)"
                try
                    set_param('Furuta_Pendulum_Control_fixed', 'SimulationCommand', 'update');
                    obj.StatusLabel.Text = sprintf('ESP32 Motor Enable -> %s (live)', ternary(obj.MotorEnabled, 'ON', 'OFF'));
                catch ME
                    obj.StatusLabel.Text = ['Motor switch warning: ' ME.message];
                end
            end
        end

        function enterSimHandOff(obj, kickW1)
            obj.SimHandOff = true;
            obj.SimHandT = obj.BufT(end);
            obj.SimHandX = [deg2rad(obj.BufTh0(end)); deg2rad(obj.BufTh1(end)); obj.BufW0(end); obj.BufW1(end) + kickW1];
            obj.SimHandState = round(obj.BufMode(end));
            ic = find(obj.BufMode <= 3, 1, 'first');
            if ~isempty(ic)
                obj.SimHandTh0Ref = deg2rad(obj.BufTh0(ic));
            else
                obj.SimHandTh0Ref = deg2rad(obj.BufTh0(end));
            end
            obj.SimHandIntErr = 0;
            if ~isempty(obj.ActiveModel) && bdIsLoaded(obj.ActiveModel)
                try
                    if ~strcmp(get_param(obj.ActiveModel, 'SimulationStatus'), 'stopped')
                        set_param(obj.ActiveModel, 'SimulationCommand', 'stop');
                    end
                catch
                end
            end
        end

        function onDisturb(obj)
            if ~obj.IsRunning, return; end
            if obj.SourceMode == "Desktop Twin (Realistic Plant)"
                obj.DeskX(4) = obj.DeskX(4) + 2.0;   % repeatable +2.0 rad/s pendulum tap
                obj.StatusLabel.Text = sprintf('Tapped pendulum (+2.0 rad/s) at t = %.2f s', obj.DeskT);
            elseif obj.SourceMode == "Simulation (Furuta_phase3)" && ~isempty(obj.BufT)
                if ~obj.SimHandOff
                    obj.enterSimHandOff(2.0);
                else
                    obj.SimHandX(4) = obj.SimHandX(4) + 2.0;
                end
                obj.StatusLabel.Text = sprintf('Tapped pendulum (+2.0 rad/s) at t = %.2f s', obj.SimHandT);
            end
        end

        function startRun(obj)
            if obj.IsRunning, return; end
            obj.loadParams();
            obj.clearBuffers();
            obj.Twin3D.resetTrail();
            obj.SourceMode = string(obj.SourceDrop.Value);
            obj.IsRunning = true;
            obj.StartBtn.Enable = 'off';
            obj.StopBtn.Enable  = 'on';

            switch obj.SourceMode
                case "Desktop Twin (Realistic Plant)"
                    obj.initDesktopTwin();
                    period = 0.04;   % 25 Hz UI update
                case "Simulation (Furuta_phase3)"
                    ok = obj.initPhase3Sim();
                    if ~ok, obj.stopRun(); return; end
                    period = 0.04;   % 25 Hz paced playback from t = 0 (180 deg)
                case "Live Hardware (ESP32 HIL)"
                    ok = obj.initHardwareHIL();
                    if ~ok, obj.stopRun(); return; end
                    period = 0.065;  % ~15 Hz UI rate keeps USB/CPU light during HIL
                case "Replay Hardware Log (data/hw_run.mat)"
                    ok = obj.initReplay();
                    if ~ok, obj.stopRun(); return; end
                    period = 0.04;
            end

            obj.LastPlotDraw = tic;
            obj.LastMetricsDraw = tic;
            obj.LoopTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', period, ...
                'BusyMode', 'drop', 'TimerFcn', @(~,~) obj.onTick());
            start(obj.LoopTimer);
        end

        function stopRun(obj)
            if ~isempty(obj.LoopTimer) && isvalid(obj.LoopTimer)
                stop(obj.LoopTimer);
                delete(obj.LoopTimer);
            end
            obj.LoopTimer = [];

            if ~isempty(obj.ActiveModel)
                try
                    if bdIsLoaded(obj.ActiveModel)
                        st = get_param(obj.ActiveModel, 'SimulationStatus');
                        if obj.SourceMode == "Live Hardware (ESP32 HIL)"
                            assignin('base', 'hw_enable', 0);
                            if ~strcmp(st, 'stopped')
                                try set_param(obj.ActiveModel, 'SimulationCommand', 'update'); catch, end
                            end
                            if ~isempty(obj.MotorSwitch) && isvalid(obj.MotorSwitch)
                                obj.MotorSwitch.Value = false;
                                obj.MotorEnabled = false;
                            end
                        elseif ~strcmp(st, 'stopped') && obj.SourceMode == "Simulation (Furuta_phase3)"
                            set_param(obj.ActiveModel, 'SimulationCommand', 'stop');
                        end
                    end
                catch
                end
                obj.ActiveModel = '';
            end

            obj.IsRunning = false;
            if ~isempty(obj.Fig) && isvalid(obj.Fig)
                obj.StartBtn.Enable = 'on';
                obj.StopBtn.Enable  = 'off';
                obj.refreshPlotsAndMetrics(true);
            end
        end

        function onClose(obj)
            obj.stopRun();
            if bdIsLoaded('Furuta_phase3')
                try
                    if strcmp(get_param('Furuta_phase3', 'SimulationStatus'), 'stopped')
                        close_system('Furuta_phase3', 0);
                    end
                catch
                end
            end
            delete(obj.Fig);
        end

        function clearBuffers(obj)
            obj.BufT = []; obj.BufTh0 = []; obj.BufTh1 = [];
            obj.BufW0 = []; obj.BufW1 = [];
            obj.BufU = []; obj.BufVmot = []; obj.BufMode = [];
            obj.SimAllT = []; obj.SimAllTh0 = []; obj.SimAllTh1 = [];
            obj.SimAllW0 = []; obj.SimAllW1 = [];
            obj.SimAllU = []; obj.SimAllVmot = []; obj.SimAllMode = [];
            obj.SimPlayTime = 0; obj.SimPlayCursor = 1; obj.SimRunFinished = false;
            obj.SimHandOff = false;
            if ~isempty(obj.LineTh1) && isvalid(obj.LineTh1)
                set(obj.LineTh1,  'XData', NaN, 'YData', NaN);
                set(obj.LineTh0,  'XData', NaN, 'YData', NaN);
                set(obj.LineU,    'XData', NaN, 'YData', NaN);
                set(obj.LineVmot, 'XData', NaN, 'YData', NaN);
                set(obj.LineW0,   'XData', NaN, 'YData', NaN);
                set(obj.LineW1,   'XData', NaN, 'YData', NaN);
            end
        end

        % ==================== MODE 1: DESKTOP TWIN ====================
        function initDesktopTwin(obj)
            obj.DeskX      = [0; pi; 0; 0];
            obj.DeskPrevTh = [0; pi];
            obj.DeskVf     = [0; 0];
            obj.DeskPrevU  = 0;
            obj.DeskIntErr = 0;
            obj.DeskState  = ternary(obj.MotorEnabled, 4, 6);
            obj.DeskTh0Ref = 0;
            obj.DeskT      = 0;
            obj.DeskTick   = 0;
            xlim(obj.AxTh1, [0 12]); xlim(obj.AxTh0, [0 12]);
            xlim(obj.AxVolt, [0 12]); xlim(obj.AxVel, [0 12]);
            obj.Twin3D.update(0, pi, obj.DeskState);
            obj.StatusLabel.Text = 'Desktop Twin: starting at 180 deg (bottom) -> Swing-Up...';
        end

        function stepDesktopTwin(obj)
            p = obj.P;
            Ts = p.Ts_hw;
            nSteps = max(1, round(20 * obj.PlaybackSpeed));   % 20 * 2 ms = 40 ms @ 1x speed
            cnt0 = 4*224; cnt1 = 4*600;
            P_vec = [p.M11, p.M22, p.M12, p.M22 - p.Lzz_SW*p.k, p.m1*p.g*p.l1, ...
                     p.b0_eff, p.b1, p.Kt/p.Rm, p.V_dz, 2e-4];

            for k = 1:nSteps
                % Quantized encoders + 1st-order LPF d/dt (mirrors ESP32 firmware)
                th_m = [round(obj.DeskX(1)*cnt0/(2*pi)) * 2*pi/cnt0;
                        round(obj.DeskX(2)*cnt1/(2*pi)) * 2*pi/cnt1];
                wr = (th_m - obj.DeskPrevTh) / Ts;
                obj.DeskPrevTh = th_m;
                obj.DeskVf = p.a_vel * obj.DeskVf + (1 - p.a_vel) * wr;
                th1_w = atan2(sin(th_m(2)), cos(th_m(2)));

                % Stateflow supervisory transitions (matches Furuta_Pendulum_Control_fixed)
                en = double(obj.MotorEnabled);
                if obj.DeskState == 6
                    if en > 0.5, obj.DeskState = 4; end
                elseif obj.DeskState == 5
                    if en <= 0.5 && abs(th_m(1)) < 0.9 * p.th0_limit
                        obj.DeskState = 6;
                    end
                elseif obj.DeskState == 4
                    if abs(th_m(1)) > p.th0_limit
                        obj.DeskState = 5;
                    elseif en <= 0.5
                        obj.DeskState = 6;
                    elseif abs(th1_w) < 0.38 && abs(obj.DeskVf(2)) < 5.0 && abs(obj.DeskVf(1)) < 8.0
                        obj.DeskState  = obj.StabMode;
                        obj.DeskTh0Ref = th_m(1);
                        obj.DeskIntErr = 0;
                    end
                else % Stabilizing (1, 2, 3)
                    if abs(th_m(1)) > p.th0_limit
                        obj.DeskState = 5;
                    elseif en <= 0.5
                        obj.DeskState = 6;
                    elseif abs(th1_w) > 0.45
                        obj.DeskState = 4;
                    else
                        obj.DeskState  = obj.StabMode;
                        obj.DeskTh0Ref = 0.996 * obj.DeskTh0Ref;
                    end
                end

                % Control law
                x_err = [th_m(1) - obj.DeskTh0Ref; th1_w; obj.DeskVf(1); obj.DeskVf(2)];
                switch obj.DeskState
                    case 1
                        u_cmd = -p.K_lqr_hw * x_err;
                    case 2
                        u_cmd = -p.K_pp_hw * x_err;
                    case 3
                        obj.DeskIntErr = min(max(obj.DeskIntErr + x_err(1)*Ts, -1.5), 1.5);
                        u_cmd = -p.K_pid_hw * [x_err; obj.DeskIntErr];
                    case 4
                        E = 0.5*p.M22*obj.DeskVf(2)^2 + p.m1*p.g*p.l1*(cos(th1_w) - 1);
                        u_cmd = p.k_swing * (0 - E) * tanh((obj.DeskVf(2)*cos(th1_w))/0.1);
                        u_cmd = min(max(u_cmd, -p.V_swing), p.V_swing) - p.k_arm_sw(1)*th_m(1) - p.k_arm_sw(2)*obj.DeskVf(1);
                        if abs(obj.DeskVf(2)) < 0.175 && abs(th1_w) > 2.8
                            u_cmd = 5;
                        end
                    otherwise
                        u_cmd = 0;
                end
                u_cmd = min(max(u_cmd, -p.V_max), p.V_max);
                v_app = u_cmd + (p.V_dz_scale * p.V_dz) * tanh(u_cmd / p.V_dz_eps);
                v_app = min(max(v_app, -p.V_max), p.V_max);

                % Integrate nonlinear ODE with 1-step actuator delay (4 RK4 substeps)
                u_plant = obj.DeskPrevU;
                obj.DeskPrevU = v_app;
                dt = Ts / 4;
                x = obj.DeskX;
                for s = 1:4
                    k1 = plantODE(x, u_plant, P_vec);
                    k2 = plantODE(x + 0.5*dt*k1, u_plant, P_vec);
                    k3 = plantODE(x + 0.5*dt*k2, u_plant, P_vec);
                    k4 = plantODE(x + dt*k3, u_plant, P_vec);
                    x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
                end
                obj.DeskX = x;
                obj.DeskT = obj.DeskT + Ts;
                obj.DeskTick = obj.DeskTick + 1;

                % Downsample buffer at 100 Hz (every 5 ticks) for crisp plots
                if mod(obj.DeskTick, 5) == 1
                    obj.appendSample(obj.DeskT, rad2deg(th_m(1)), rad2deg(th1_w), ...
                        obj.DeskVf(1), obj.DeskVf(2), u_cmd, v_app, obj.DeskState);
                end
            end
        end

        % ==================== MODE 2: FURUTA_PHASE3 SIM ====================
        function ok = initPhase3Sim(obj)
            ok = false;
            try
                m = 'Furuta_phase3';
                Simulink.sdi.clear;
                if obj.SimscapeChk.Value
                    open_system('simulation/Furuta_phase3.slx');
                    try set_param(m, 'SimMechanicsOpenEditorOnUpdate', 'on'); catch, end
                else
                    load_system('simulation/Furuta_phase3.slx');
                    try set_param(m, 'SimMechanicsOpenEditorOnUpdate', 'off'); catch, end
                end
                set_param(m, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'StopTime', '10');

                % Set selected stabilizer in Stateflow Stabilization state
                ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [m '/Chart']);
                stab = find(ch, '-isa', 'Stateflow.State', 'Name', 'Stabilization');
                stab.LabelString = sprintf('Stabilization\nentry:\nmode = %d;\nth0_ref = theta0;', obj.StabMode);

                % Mark key signals for live SDI streaming
                Simulink.sdi.markSignalForStreaming([m '/Furuta_Plant'], 1, 'on'); % theta0 (rad)
                Simulink.sdi.markSignalForStreaming([m '/Furuta_Plant'], 2, 'on'); % dtheta0
                Simulink.sdi.markSignalForStreaming([m '/Furuta_Plant'], 3, 'on'); % theta1 (rad)
                Simulink.sdi.markSignalForStreaming([m '/Furuta_Plant'], 4, 'on'); % dtheta1
                Simulink.sdi.markSignalForStreaming([m '/Saturation'], 1, 'on');   % u (V)
                Simulink.sdi.markSignalForStreaming([m '/Chart'], 1, 'on');        % mode

                obj.SimPlayTime = 0;
                obj.SimPlayCursor = 1;
                obj.SimRunFinished = false;
                obj.SimHandOff = false;
                xlim(obj.AxTh1, [0 12]); xlim(obj.AxTh0, [0 12]);
                xlim(obj.AxVolt, [0 12]); xlim(obj.AxVel, [0 12]);
                obj.Twin3D.update(0, pi, 4);   % start visually hanging down at 180 deg

                set_param(m, 'SimulationCommand', 'start');
                obj.ActiveModel = m;
                obj.StatusLabel.Text = 'Simulating Furuta_phase3 (starts at 180 deg bottom)...';
                ok = true;
            catch ME
                obj.StatusLabel.Text = ['Sim Error: ' ME.message];
            end
        end

        function stepPhase3Playback(obj)
            try
                if obj.SimHandOff
                    obj.stepPhase3Interactive();
                    return;
                end
                m = 'Furuta_phase3';
                st = get_param(m, 'SimulationStatus');

                % Pull latest SDI run samples once or while running
                if ~obj.SimRunFinished
                    r = Simulink.sdi.getCurrentSimulationRun(m);
                    if isempty(r)
                        ids = Simulink.sdi.getAllRunIDs;
                        if ~isempty(ids), r = Simulink.sdi.getRun(ids(end)); end
                    end
                    if ~isempty(r) && r.SignalCount >= 4
                        sigs = obj.extractSDISignals(r);
                        if isfield(sigs, 'th0') && isfield(sigs, 'th1') && ~isempty(sigs.th0.Time)
                            t_raw = sigs.th0.Time(:);
                            t_grid = (0:0.01:t_raw(end)).';
                            if numel(t_grid) > numel(obj.SimAllT)
                                th0d = rad2deg(double(sigs.th0.Data(:)));
                                th1r = double(sigs.th1.Data(:));
                                th1d = rad2deg(atan2(sin(th1r), cos(th1r)));
                                obj.SimAllT    = t_grid;
                                obj.SimAllTh0  = interp1(t_raw, th0d, t_grid, 'linear', 'extrap');
                                obj.SimAllTh1  = interp1(sigs.th1.Time(:), th1d, t_grid, 'nearest', 'extrap');
                                obj.SimAllW0   = interpField(sigs, 'w0', t_grid, 0);
                                obj.SimAllW1   = interpField(sigs, 'w1', t_grid, 0);
                                obj.SimAllU    = interpField(sigs, 'u', t_grid, 0);
                                obj.SimAllVmot = obj.SimAllU;
                                obj.SimAllMode = interpField(sigs, 'mode', t_grid, 4);
                            end
                            if strcmp(st, 'stopped')
                                obj.SimRunFinished = true;
                            end
                        end
                    end
                end

                if isempty(obj.SimAllT)
                    obj.StatusLabel.Text = sprintf('Furuta_phase3 (%s): compiling...', st);
                    return;
                end

                % Advance playback clock cleanly from t = 0.00 s at selected speed
                obj.SimPlayTime = obj.SimPlayTime + 0.04 * obj.PlaybackSpeed;
                while obj.SimPlayCursor <= numel(obj.SimAllT) && obj.SimAllT(obj.SimPlayCursor) <= obj.SimPlayTime
                    j = obj.SimPlayCursor;
                    obj.appendSample(obj.SimAllT(j), obj.SimAllTh0(j), obj.SimAllTh1(j), ...
                        obj.SimAllW0(j), obj.SimAllW1(j), obj.SimAllU(j), ...
                        obj.SimAllVmot(j), obj.SimAllMode(j));
                    obj.SimPlayCursor = j + 1;
                end

                if ~isempty(obj.BufT)
                    obj.StatusLabel.Text = sprintf('Sim + Twin [%.2fx] | t = %.2f / %.2f s', ...
                        obj.PlaybackSpeed, obj.BufT(end), obj.SimAllT(end));
                end

                if obj.SimRunFinished && obj.SimPlayCursor > numel(obj.SimAllT)
                    % Automatically enter live interactive hold so user can still Tap Pendulum!
                    obj.SimHandOff = true;
                    obj.SimHandT = obj.BufT(end);
                    obj.SimHandX = [deg2rad(obj.BufTh0(end)); deg2rad(obj.BufTh1(end)); obj.BufW0(end); obj.BufW1(end)];
                    obj.SimHandState = round(obj.BufMode(end));
                    ic = find(obj.BufMode <= 3, 1, 'first');
                    if ~isempty(ic)
                        obj.SimHandTh0Ref = deg2rad(obj.BufTh0(ic));
                    else
                        obj.SimHandTh0Ref = deg2rad(obj.BufTh0(end));
                    end
                    obj.SimHandIntErr = 0;
                    obj.StatusLabel.Text = 'Balanced! Click "Tap Pendulum" to test disturbance or Stop.';
                end
            catch
            end
        end

        function stepPhase3Interactive(obj)
            p = obj.P;
            dt = 0.001;
            nSteps = max(1, round(40 * obj.PlaybackSpeed));   % 40 ms @ 1x speed
            P_vec = [p.M11, p.M22, p.M12, p.M22 - p.Lzz_SW*p.k, p.m1*p.g*p.l1, ...
                     p.b0_eff, p.b1, p.Kt/p.Rm, 0, 0];
            x = obj.SimHandX;
            for s = 1:nSteps
                th1_w = atan2(sin(x(2)), cos(x(2)));
                if obj.SimHandState == 4
                    if abs(th1_w) < 0.25 && abs(x(4)) < 3.0
                        obj.SimHandState = obj.StabMode;
                        obj.SimHandTh0Ref = x(1);
                        obj.SimHandIntErr = 0;
                    end
                else
                    if abs(th1_w) > 0.45
                        obj.SimHandState = 4;
                    else
                        obj.SimHandState = obj.StabMode;
                    end
                end

                x_err = [x(1) - obj.SimHandTh0Ref; th1_w; x(3); x(4)];
                switch obj.SimHandState
                    case 1
                        u = -p.K_lqr * x_err;
                    case 2
                        u = -p.K_pp * x_err;
                    case 3
                        obj.SimHandIntErr = obj.SimHandIntErr + x_err(1) * dt;
                        u = -p.K_pid * [x_err; obj.SimHandIntErr];
                    otherwise
                        E = 0.5*p.M22*x(4)^2 + p.m1*p.g*p.l1*(cos(th1_w) - 1);
                        u = p.k_swing * (0 - E) * tanh((x(4)*cos(th1_w))/0.1);
                        if abs(x(4)) < 0.05 && abs(th1_w) > 2.8, u = 5; end
                end
                u = min(max(u, -p.V_max), p.V_max);

                k1 = plantODE(x, u, P_vec);
                k2 = plantODE(x + 0.5*dt*k1, u, P_vec);
                k3 = plantODE(x + 0.5*dt*k2, u, P_vec);
                k4 = plantODE(x + dt*k3, u, P_vec);
                x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
                obj.SimHandT = obj.SimHandT + dt;

                if mod(s, 10) == 1
                    obj.appendSample(obj.SimHandT, rad2deg(x(1)), rad2deg(atan2(sin(x(2)), cos(x(2)))), ...
                        x(3), x(4), u, u, obj.SimHandState);
                end
            end
            obj.SimHandX = x;
            obj.StatusLabel.Text = sprintf('Interactive Sim [%.2fx] | t = %.2f s (Tap anytime)', ...
                obj.PlaybackSpeed, obj.SimHandT);
        end

        function sigs = extractSDISignals(~, r)
            sigs = struct();
            for k = 1:r.SignalCount
                s = r.getSignalByIndex(k);
                bp = char(s.BlockPath);
                pt = s.PortIndex;
                v  = s.Values;
                if isempty(v.Time), continue; end
                if contains(bp, 'Rad2Deg_0') || (contains(bp, 'Furuta_Plant') && pt == 1)
                    sigs.th0 = v;
                elseif contains(bp, 'Rad2Deg_1') || (contains(bp, 'Furuta_Plant') && pt == 3)
                    sigs.th1 = v;
                elseif contains(bp, 'Theta0_Dot_LPF') || (contains(bp, 'Furuta_Plant') && pt == 2)
                    sigs.w0 = v;
                elseif contains(bp, 'Theta1_Dot_LPF') || (contains(bp, 'Furuta_Plant') && pt == 4)
                    sigs.w1 = v;
                elseif contains(bp, 'Final_Voltage_Sat') || contains(bp, 'Saturation')
                    sigs.u = v;
                elseif contains(bp, 'Comp_Sat')
                    sigs.vmot = v;
                elseif contains(bp, 'Chart')
                    sigs.mode = v;
                end
            end
        end

        function stepFromSDI(obj, modelName, anglesInRad)
            try
                st = get_param(modelName, 'SimulationStatus');
                r = Simulink.sdi.getCurrentSimulationRun(modelName);
                if isempty(r)
                    ids = Simulink.sdi.getAllRunIDs;
                    if ~isempty(ids), r = Simulink.sdi.getRun(ids(end)); end
                end
                if isempty(r) || r.SignalCount == 0
                    obj.StatusLabel.Text = sprintf('%s (%s): waiting for stream...', modelName, st);
                    return;
                end

                sigs = obj.extractSDISignals(r);

                if ~isfield(sigs, 'th0') || ~isfield(sigs, 'th1'), return; end
                [t0_u, i0_u] = unique(double(sigs.th0.Time(:)), 'last');
                if isempty(t0_u), return; end

                % Keep only last 20 s (max ~1000 pts) while streaming live so XCP/UI stays light
                if numel(t0_u) > 1000 && t0_u(end) > 20
                    keep = find(t0_u >= t0_u(end) - 20);
                else
                    keep = 1:numel(t0_u);
                end
                step = max(1, floor(numel(keep) / 1000));
                idx = keep(1:step:numel(keep));
                t_sub = t0_u(idx);

                th0d = double(sigs.th0.Data(i0_u));
                if anglesInRad
                    th0d = rad2deg(th0d);
                end

                obj.BufT    = t_sub;
                obj.BufTh0  = th0d(idx);
                obj.BufTh1  = interpAngleField(sigs, 'th1', t_sub, anglesInRad);
                obj.BufW0   = interpField(sigs, 'w0', t_sub, 0);
                obj.BufW1   = interpField(sigs, 'w1', t_sub, 0);
                obj.BufU    = interpField(sigs, 'u', t_sub, 0);
                obj.BufVmot = interpField(sigs, 'vmot', t_sub, obj.BufU);
                obj.BufMode = interpField(sigs, 'mode', t_sub, 4);

                obj.StatusLabel.Text = sprintf('%s [%s] | t = %.2f s', modelName, st, t_sub(end));

                if strcmp(st, 'stopped') && ~isempty(obj.BufT)
                    obj.stopRun();
                end
            catch
            end
        end

        % ==================== MODE 3: LIVE HARDWARE (ESP32 HIL) ====================
        function ok = initHardwareHIL(obj)
            ok = false;
            try
                m = 'Furuta_Pendulum_Control_fixed';
                if ~bdIsLoaded(m)
                    load_system(['hardware/' m '.slx']);
                end
                assignin('base', 'hw_enable', double(obj.MotorEnabled));
                assignin('base', 'stab_mode', obj.StabMode);

                % Ensure the 7 compiled TestPoint signals stream into SDI
                pts = { [m '/Rad2Deg_0'], 1;
                        [m '/Rad2Deg_1'], 1;
                        [m '/motor_encoder/Theta0_Dot_LPF'], 1;
                        [m '/pendulum_encoder/Theta1_Dot_LPF'], 1;
                        [m '/Final_Voltage_Sat'], 1;
                        [m '/motor_drive/Comp_Sat'], 1;
                        [m '/Controller/Chart'], 1 };
                for i = 1:size(pts, 1)
                    try Simulink.sdi.markSignalForStreaming(pts{i,1}, pts{i,2}, 'on'); catch, end
                end

                st = get_param(m, 'SimulationStatus');
                if strcmp(st, 'stopped')
                    % Instant pre-flight check so we never waste 2 min building if ESP32 is unplugged
                    cs = getActiveConfigSet(m);
                    comNum = char(codertarget.data.getParameterValue(cs, 'HostBoardConnection.ExternalMode_COMPort_specify'));
                    expectedPort = ['COM' comNum];
                    % Instant registry check (avoids MATLAB serialportlist hanging on Bluetooth COM3/COM4)
                    [rStat, rOut] = system('reg query HKLM\HARDWARE\DEVICEMAP\SERIALCOMM');
                    if rStat == 0
                        toks = regexp(rOut, 'COM\d+', 'match');
                        if ~any(strcmpi(toks, expectedPort))
                            msg = sprintf('%s not found! Plug ESP32 USB in (found: %s)', ...
                                expectedPort, strjoin(unique(toks), ', '));
                            obj.StatusLabel.Text = msg;
                            warning('FurutaDashboard:NoPort', '%s', msg);
                            return;
                        end
                    end
                    Simulink.sdi.clear;
                    obj.StatusLabel.Text = sprintf('Deploying & connecting on %s (hold BOOT if Upload stalls)...', expectedPort);
                    drawnow;
                    set_param(m, 'SimulationCommand', 'start');
                else
                    obj.StatusLabel.Text = sprintf('Attached to live ESP32 HIL (%s)!', st);
                end
                obj.ActiveModel = m;
                if ~isempty(obj.Fig) && isvalid(obj.Fig), figure(obj.Fig); end
                ok = true;
            catch ME
                obj.StatusLabel.Text = ['HIL Error: ' ME.message];
            end
        end

        % ==================== MODE 4: REPLAY HARDWARE LOG ====================
        function ok = initReplay(obj)
            ok = false;
            try
                S = load('data/hw_run.mat');
                ds = S.data;
                sigs = struct();
                for i = 1:ds.numElements
                    el = ds.getElement(i);
                    if ~isprop(el, 'BlockPath'), continue; end
                    bp = char(el.BlockPath.getBlock(1));
                    v = el.Values;
                    if contains(bp, 'Rad2Deg_0'), sigs.th0 = v;
                    elseif contains(bp, 'Rad2Deg_1'), sigs.th1 = v;
                    elseif contains(bp, 'Theta0_Dot_LPF'), sigs.w0 = v;
                    elseif contains(bp, 'Theta1_Dot_LPF'), sigs.w1 = v;
                    elseif contains(bp, 'Final_Voltage_Sat'), sigs.u = v;
                    elseif contains(bp, 'Comp_Sat'), sigs.vmot = v;
                    elseif contains(bp, 'Chart'), sigs.mode = v;
                    end
                end
                t = sigs.th0.Time(:);
                t_grid = (t(1):0.02:t(end)).';
                obj.ReplayData = struct();
                obj.ReplayData.t    = t_grid;
                obj.ReplayData.th0  = interp1(t, double(sigs.th0.Data(:)), t_grid, 'linear', 'extrap');
                th1_raw = interp1(sigs.th1.Time(:), double(sigs.th1.Data(:)), t_grid, 'linear', 'extrap');
                obj.ReplayData.th1  = rad2deg(atan2(sin(deg2rad(th1_raw)), cos(deg2rad(th1_raw))));
                obj.ReplayData.w0   = interp1(sigs.w0.Time(:), double(sigs.w0.Data(:)), t_grid, 'linear', 'extrap');
                obj.ReplayData.w1   = interp1(sigs.w1.Time(:), double(sigs.w1.Data(:)), t_grid, 'linear', 'extrap');
                obj.ReplayData.u    = interp1(sigs.u.Time(:), double(sigs.u.Data(:)), t_grid, 'linear', 'extrap');
                obj.ReplayData.vmot = interp1(sigs.vmot.Time(:), double(sigs.vmot.Data(:)), t_grid, 'linear', 'extrap');
                obj.ReplayData.mode = interp1(sigs.mode.Time(:), double(sigs.mode.Data(:)), t_grid, 'nearest', 'extrap');
                obj.ReplayIdx = 1;
                obj.StatusLabel.Text = sprintf('Replaying real hardware log (data/hw_run.mat, %.1f s)...', t_grid(end));
                ok = true;
            catch ME
                obj.StatusLabel.Text = ['Replay Error: ' ME.message];
            end
        end

        function stepReplay(obj)
            k = obj.ReplayIdx;
            if k > numel(obj.ReplayData.t)
                obj.StatusLabel.Text = 'Hardware log replay finished.';
                obj.stopRun();
                return;
            end
            nStep = max(1, round(2 * obj.PlaybackSpeed));
            kEnd = min(k + nStep - 1, numel(obj.ReplayData.t));
            for j = k:kEnd
                obj.appendSample(obj.ReplayData.t(j), obj.ReplayData.th0(j), obj.ReplayData.th1(j), ...
                    obj.ReplayData.w0(j), obj.ReplayData.w1(j), obj.ReplayData.u(j), ...
                    obj.ReplayData.vmot(j), obj.ReplayData.mode(j));
            end
            obj.ReplayIdx = kEnd + 1;
        end

        % ==================== MAIN UI TIMER LOOP ====================
        function onTick(obj)
            if ~obj.IsRunning || isempty(obj.Fig) || ~isvalid(obj.Fig)
                return;
            end

            switch obj.SourceMode
                case "Desktop Twin (Realistic Plant)"
                    obj.stepDesktopTwin();
                case "Simulation (Furuta_phase3)"
                    obj.stepPhase3Playback();
                case "Live Hardware (ESP32 HIL)"
                    obj.stepFromSDI('Furuta_Pendulum_Control_fixed', false);
                case "Replay Hardware Log (data/hw_run.mat)"
                    obj.stepReplay();
            end

            if isempty(obj.BufT), return; end

            % Update 3D Digital Twin & live KPI numbers every frame
            th0_rad = deg2rad(obj.BufTh0(end));
            th1_rad = deg2rad(obj.BufTh1(end));
            md = obj.BufMode(end);
            obj.Twin3D.update(th0_rad, th1_rad, md);

            obj.ValTh1.Text  = sprintf('%+.2f deg', obj.BufTh1(end));
            obj.ValTh0.Text  = sprintf('%+.2f deg', obj.BufTh0(end));
            obj.ValW1.Text   = sprintf('%+.2f rad/s', obj.BufW1(end));
            obj.ValW0.Text   = sprintf('%+.2f rad/s', obj.BufW0(end));
            obj.ValU.Text    = sprintf('%+.2f V', obj.BufU(end));
            obj.ValTime.Text = sprintf('%.2f s', obj.BufT(end));

            [lCol, lTxt] = modeLampStyle(md);
            obj.ModeLamp.Color = lCol;
            obj.ModeBadge.Text = lTxt;

            % Throttle heavy plot/table redraws to ~10 Hz / ~2 Hz for light CPU usage
            if toc(obj.LastPlotDraw) > 0.10
                obj.refreshPlotsAndMetrics(false);
                obj.LastPlotDraw = tic;
            end
            if toc(obj.LastMetricsDraw) > 0.50
                obj.refreshPlotsAndMetrics(true);
                obj.LastMetricsDraw = tic;
            end
            drawnow limitrate;
        end

        function appendSample(obj, t, th0, th1, w0, w1, u, vmot, md)
            obj.BufT(end+1,1)    = t;
            obj.BufTh0(end+1,1)  = th0;
            obj.BufTh1(end+1,1)  = th1;
            obj.BufW0(end+1,1)   = w0;
            obj.BufW1(end+1,1)   = w1;
            obj.BufU(end+1,1)    = u;
            obj.BufVmot(end+1,1) = vmot;
            obj.BufMode(end+1,1) = md;
        end

        function refreshPlotsAndMetrics(obj, includeMetrics)
            if isempty(obj.BufT), return; end
            t = obj.BufT;
            set(obj.LineTh1,  'XData', t, 'YData', obj.BufTh1);
            set(obj.LineTh0,  'XData', t, 'YData', obj.BufTh0);
            set(obj.LineU,    'XData', t, 'YData', obj.BufU);
            set(obj.LineVmot, 'XData', t, 'YData', obj.BufVmot);
            set(obj.LineW0,   'XData', t, 'YData', obj.BufW0);
            set(obj.LineW1,   'XData', t, 'YData', obj.BufW1);

            % Rolling 12 s window while running, full trace when stopped
            if obj.IsRunning
                if t(end) > 12
                    xl = [t(end)-12, t(end)+0.2];
                    xlim(obj.AxTh1, xl); xlim(obj.AxTh0, xl);
                    xlim(obj.AxVolt, xl); xlim(obj.AxVel, xl);
                end
            else
                xl = [0, max(5, t(end))];
                xlim(obj.AxTh1, xl); xlim(obj.AxTh0, xl);
                xlim(obj.AxVolt, xl); xlim(obj.AxVel, xl);
            end

            if includeMetrics
                M = compute_control_metrics(obj.BufT, obj.BufTh0, obj.BufTh1, obj.BufU, obj.BufMode, obj.P.V_max);
                if ~isnan(M.t_catch)
                    obj.ValCatch.Text = sprintf('%.2f s', M.t_catch);
                else
                    obj.ValCatch.Text = '-- s';
                end
                obj.MetricsTable.Data = obj.formatMetricsTable(M);
            end
        end

        function T = formatMetricsTable(~, M)
            fmt = @(v, u) ternary(isnan(v), '--', sprintf('%.3f %s', v, u));
            balTxt = ternary(M.balanced, 'YES (Balanced)', 'NO');
            rmsSatTxt = ternary(isnan(M.rms_u_V), '--', sprintf('%.2f V (%.1f%%)', M.rms_u_V, M.pct_sat));
            T = { ...
                'Active Mode',                 M.active_mode,                'Balanced @ End',        balTxt; ...
                'Catch Time (t_catch)',        fmt(M.t_catch, 's'),          'Settling Time (2 deg)', fmt(M.ts_2deg, 's'); ...
                'Settling Time (5 deg)',       fmt(M.ts_5deg, 's'),          'Rise Time (90->10%)',   fmt(M.tr_deg, 's'); ...
                'Peak Overshoot |th1|',        fmt(M.peak_th1_after, 'deg'), 'Peak Time (after catch)',fmt(M.tp_after_catch, 's'); ...
                'Steady-State Error (th1)',    fmt(M.ess_th1_deg, 'deg'),    'RMS Wobble (th1)',      fmt(M.rms_th1_deg, 'deg'); ...
                'Max Arm Travel |th0|',        fmt(M.max_abs_th0_deg, 'deg'),'IAE (|th1|)',           fmt(M.IAE_deg_s, 'deg*s'); ...
                'ISE (th1^2)',                 fmt(M.ISE_deg2_s, 'deg2*s'),  'ITAE (t*|th1|)',        fmt(M.ITAE_deg_s2, 'deg*s2'); ...
                'Peak Control |u|',            fmt(M.peak_u_V, 'V'),         'RMS Voltage / % Sat',   rmsSatTxt ...
            };
        end

        function onExport(obj)
            if isempty(obj.BufT)
                obj.StatusLabel.Text = 'Nothing to export yet — run first.';
                return;
            end
            outDir = fullfile(fileparts(mfilename('fullpath')), '..', 'work');
            if ~exist(outDir, 'dir'), mkdir(outDir); end
            stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            matFile = fullfile(outDir, ['dashboard_run_' stamp '.mat']);
            csvFile = fullfile(outDir, ['dashboard_run_' stamp '.csv']);

            metrics = compute_control_metrics(obj.BufT, obj.BufTh0, obj.BufTh1, obj.BufU, obj.BufMode, obj.P.V_max); %#ok<NASGU>
            runData = table(obj.BufT, obj.BufTh0, obj.BufTh1, obj.BufW0, obj.BufW1, obj.BufU, obj.BufVmot, obj.BufMode, ...
                'VariableNames', {'t_s', 'theta0_deg', 'theta1_deg', 'dtheta0_rad_s', 'dtheta1_rad_s', 'u_cmd_V', 'V_mot_V', 'mode'});
            writetable(runData, csvFile);
            save(matFile, 'runData', 'metrics');
            obj.StatusLabel.Text = ['Exported to work/dashboard_run_' stamp '.csv'];
        end
    end
end

function dx = plantODE(x, V, P)
s = sin(x(2)); c = cos(x(2));
M = [P(1) + P(4)*s^2, -P(3)*c; -P(3)*c, P(2)];
tf0 = P(8)*P(9)*tanh(x(3)/0.02);
tf1 = P(10)*tanh(x(4)/0.02);
r = [P(8)*V - P(6)*x(3) - tf0 - P(3)*s*x(4)^2 - 2*P(4)*s*c*x(3)*x(4);
     -P(7)*x(4) - tf1 + P(4)*s*c*x(3)^2 + P(5)*s];
dx = [x(3); x(4); M \ r];
end

function val = interpField(sigs, fieldName, t_sub, defaultVal)
if isfield(sigs, fieldName) && ~isempty(sigs.(fieldName).Time)
    [tu, iu] = unique(double(sigs.(fieldName).Time(:)), 'last');
    d = double(sigs.(fieldName).Data(:));
    d = d(iu);
    if numel(tu) == 1
        val = repmat(d(1), size(t_sub));
    else
        val = interp1(tu, d, t_sub, 'nearest', 'extrap');
    end
else
    if numel(defaultVal) == 1
        val = repmat(defaultVal, size(t_sub));
    else
        val = defaultVal;
    end
end
end

function val = interpAngleField(sigs, fieldName, t_sub, anglesInRad)
[tu, iu] = unique(double(sigs.(fieldName).Time(:)), 'last');
d = double(sigs.(fieldName).Data(:));
d = d(iu);
if anglesInRad
    d = rad2deg(atan2(sin(d), cos(d)));
else
    d = rad2deg(atan2(sin(deg2rad(d)), cos(deg2rad(d))));
end
if numel(tu) == 1
    val = repmat(d(1), size(t_sub));
else
    val = interp1(tu, d, t_sub, 'nearest', 'extrap');
end
end

function [col, txt] = modeLampStyle(mode)
switch round(mode)
    case 1, col = [0.15 0.85 0.40]; txt = 'LQR STABILIZING (1)';
    case 2, col = [0.20 0.80 0.65]; txt = 'POLE PLACEMENT (2)';
    case 3, col = [0.25 0.85 0.25]; txt = 'PID STABILIZING (3)';
    case 4, col = [0.98 0.72 0.15]; txt = 'SWING-UP (4)';
    case 5, col = [0.95 0.22 0.22]; txt = 'SAFE STOP (5)';
    otherwise, col = [0.55 0.62 0.72]; txt = 'IDLE (6)';
end
end

function o = ternary(c, a, b)
if c, o = a; else, o = b; end
end
