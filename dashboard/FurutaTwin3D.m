classdef FurutaTwin3D < handle
%FURUTATWIN3D Real-time 3D Digital Twin renderer for the Furuta Pendulum.
%   Renders the base, GA25-370 motor housing, rotating horizontal arm
%   (theta0), pendulum encoder hub, and pendulum link (theta1, 0 = upright)
%   inside any MATLAB axes or UIAxes using hgtransform for fast updates.

    properties
        Axes
        L0_mm (1,1) double = 48.35   % Arm length (mm)
        L1_mm (1,1) double = 70.0    % Pendulum length (mm)
    end

    properties (Access = private)
        ArmTf
        PendTf
        PendPatch
        TipMarker
        TipTrail
        StatusRing
        HudText
        TrailX double = []
        TrailY double = []
        TrailZ double = []
        MaxTrail (1,1) double = 60
    end

    methods
        function obj = FurutaTwin3D(ax, L0_m, L1_m)
            if nargin < 1 || isempty(ax)
                fig = uifigure('Name', 'Furuta Pendulum 3D Digital Twin', 'Position', [100 100 640 540]);
                ax = uiaxes(fig, 'Position', [10 10 620 520]);
            end
            obj.Axes = ax;
            if nargin >= 2 && ~isempty(L0_m), obj.L0_mm = L0_m * 1000; end
            if nargin >= 3 && ~isempty(L1_m), obj.L1_mm = L1_m * 1000; end

            obj.buildScene();
            obj.update(0, pi, 6);
        end

        function update(obj, theta0_rad, theta1_rad, mode)
            if nargin < 4 || isempty(mode), mode = 6; end
            if ~isvalid(obj.Axes), return; end

            obj.ArmTf.Matrix  = makehgtform('zrotate', theta0_rad);
            obj.PendTf.Matrix = makehgtform('translate', [obj.L0_mm, 0, 0]) * ...
                                makehgtform('xrotate', theta1_rad);

            % Mode color coding:
            % 1-3 = Stabilizing (green), 4 = Swing-Up (amber), 5 = Safe_Stop (red), 6 = Idle (slate)
            [col, modeName] = obj.modeAppearance(mode);
            obj.StatusRing.Color = col;
            obj.PendPatch.FaceColor = col;

            % Tip world coordinates for 3D motion trail
            pTip = obj.ArmTf.Matrix * obj.PendTf.Matrix * [0; 0; obj.L1_mm; 1];
            obj.TipMarker.XData = pTip(1);
            obj.TipMarker.YData = pTip(2);
            obj.TipMarker.ZData = pTip(3);

            obj.TrailX(end+1) = pTip(1);
            obj.TrailY(end+1) = pTip(2);
            obj.TrailZ(end+1) = pTip(3);
            if numel(obj.TrailX) > obj.MaxTrail
                obj.TrailX = obj.TrailX(end-obj.MaxTrail+1:end);
                obj.TrailY = obj.TrailY(end-obj.MaxTrail+1:end);
                obj.TrailZ = obj.TrailZ(end-obj.MaxTrail+1:end);
            end
            obj.TipTrail.XData = obj.TrailX;
            obj.TipTrail.YData = obj.TrailY;
            obj.TipTrail.ZData = obj.TrailZ;

            th1w = rad2deg(atan2(sin(theta1_rad), cos(theta1_rad)));
            th0d = rad2deg(theta0_rad);
            obj.HudText.String = sprintf('%s  |  \\theta_0 = %+.1f^\\circ  |  \\theta_1 = %+.1f^\\circ', ...
                modeName, th0d, th1w);
        end

        function resetTrail(obj)
            obj.TrailX = [];
            obj.TrailY = [];
            obj.TrailZ = [];
            if isvalid(obj.TipTrail)
                obj.TipTrail.XData = NaN;
                obj.TipTrail.YData = NaN;
                obj.TipTrail.ZData = NaN;
            end
        end

        function setViewPreset(obj, preset)
            if ~isvalid(obj.Axes), return; end
            switch lower(preset)
                case 'iso'
                    view(obj.Axes, 38, 22);
                case 'top'
                    view(obj.Axes, 0, 90);
                case 'front'
                    view(obj.Axes, 0, 0);
                case 'side'
                    view(obj.Axes, 90, 0);
            end
        end
    end

    methods (Access = private)
        function buildScene(obj)
            ax = obj.Axes;
            cla(ax);
            hold(ax, 'on');
            grid(ax, 'on');
            axis(ax, 'equal');

            R_lim = obj.L0_mm + obj.L1_mm + 25;
            xlim(ax, [-R_lim, R_lim]);
            ylim(ax, [-R_lim, R_lim]);
            zlim(ax, [-obj.L1_mm - 35, obj.L1_mm + 35]);

            xlabel(ax, 'X (mm)');
            ylabel(ax, 'Y (mm)');
            zlabel(ax, 'Z (mm)');
            ax.Color = [0.09 0.11 0.15];
            ax.XColor = [0.75 0.78 0.85];
            ax.YColor = [0.75 0.78 0.85];
            ax.ZColor = [0.75 0.78 0.85];
            ax.GridColor = [0.35 0.40 0.50];
            ax.GridAlpha = 0.35;

            % Ground reference plane & status ring around base
            th = linspace(0, 2*pi, 96);
            rBase = 24;
            fill3(ax, rBase*cos(th), rBase*sin(th), -42*ones(size(th)), [0.22 0.25 0.30], ...
                'EdgeColor', [0.45 0.50 0.58], 'FaceAlpha', 0.9);
            obj.StatusRing = plot3(ax, (rBase+6)*cos(th), (rBase+6)*sin(th), -41*ones(size(th)), ...
                'LineWidth', 3.0, 'Color', [0.55 0.60 0.68]);

            % Fixed motor column (GA25-370 cylinder from Z=-42 to Z=-6)
            obj.drawCylinder(ax, [0 0 -42], [0 0 -6], 12.5, [0.32 0.36 0.42]);
            % Motor shaft (Z=-6 to Z=0)
            obj.drawCylinder(ax, [0 0 -6], [0 0 0], 4.0, [0.78 0.70 0.35]);

            % Rotating arm group (rotates by theta0 around Z)
            obj.ArmTf = hgtransform('Parent', ax);
            % Hub collar
            obj.drawCylinder(obj.ArmTf, [0 0 -5], [0 0 5], 9.0, [0.72 0.75 0.80]);
            % Horizontal arm beam from [0,0,0] to [L0_mm,0,0]
            obj.drawBox(obj.ArmTf, [0, obj.L0_mm], [-5, 5], [-4, 4], [0.25 0.55 0.85]);
            % Pendulum encoder housing at arm tip
            obj.drawCylinder(obj.ArmTf, [obj.L0_mm - 10, 0, 0], [obj.L0_mm + 4, 0, 0], 9.5, [0.18 0.22 0.28]);

            % Rotating pendulum group (at arm tip, rotates by theta1 around local X)
            obj.PendTf = hgtransform('Parent', obj.ArmTf);
            % Upright reference axis line (dashed)
            plot3([obj.L0_mm obj.L0_mm], [0 0], [0 obj.L1_mm + 12], ...
                '--', 'Parent', obj.ArmTf, 'Color', [0.40 0.85 0.55], 'LineWidth', 1.2);
            % Pendulum link from [0,0,0] to [0,0,L1_mm]
            obj.PendPatch = obj.drawBox(obj.PendTf, [-2.5, 2.5], [-2.5, 2.5], [0, obj.L1_mm], [0.95 0.65 0.15]);
            % Pivot cap
            obj.drawCylinder(obj.PendTf, [-4 0 0], [4 0 0], 4.5, [0.85 0.85 0.90]);

            % Pendulum tip marker & motion trail in world coordinates
            obj.TipTrail = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.35 0.85 1.0 0.65], 'LineWidth', 1.5);
            obj.TipMarker = plot3(ax, obj.L0_mm, 0, -obj.L1_mm, 'o', ...
                'MarkerSize', 8, 'MarkerFaceColor', [1 1 1], 'MarkerEdgeColor', [0.2 0.8 1.0], 'LineWidth', 1.5);

            % Subtle HUD title inside axes
            obj.HudText = title(ax, 'IDLE', 'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');

            camlight(ax, 'headlight');
            lighting(ax, 'gouraud');
            view(ax, 38, 22);
        end

        function p = drawBox(~, parent, xr, yr, zr, color)
            v = [xr(1) yr(1) zr(1); xr(2) yr(1) zr(1); xr(2) yr(2) zr(1); xr(1) yr(2) zr(1); ...
                 xr(1) yr(1) zr(2); xr(2) yr(1) zr(2); xr(2) yr(2) zr(2); xr(1) yr(2) zr(2)];
            f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
            p = patch('Parent', parent, 'Vertices', v, 'Faces', f, ...
                'FaceColor', color, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
        end

        function drawCylinder(~, parent, p1, p2, r, color)
            dir = p2 - p1;
            len = norm(dir);
            if len < 1e-9, return; end
            [xc, yc, zc] = cylinder(r, 24);
            zc = zc * len;
            % Align Z-axis with dir
            zAxis = [0 0 1];
            u = dir / len;
            rotAx = cross(zAxis, u);
            if norm(rotAx) < 1e-9
                if dot(zAxis, u) < 0
                    R = makehgtform('xrotate', pi);
                else
                    R = eye(4);
                end
            else
                ang = acos(max(-1, min(1, dot(zAxis, u))));
                R = makehgtform('axisrotate', rotAx / norm(rotAx), ang);
            end
            T = makehgtform('translate', p1) * R;
            pts1 = T * [xc(1,:); yc(1,:); zc(1,:); ones(1, size(xc,2))];
            pts2 = T * [xc(2,:); yc(2,:); zc(2,:); ones(1, size(xc,2))];
            surf([pts1(1,:); pts2(1,:)], [pts1(2,:); pts2(2,:)], [pts1(3,:); pts2(3,:)], ...
                'Parent', parent, 'FaceColor', color, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
            patch(pts1(1,:), pts1(2,:), pts1(3,:), color, 'Parent', parent, 'EdgeColor', 'none');
            patch(pts2(1,:), pts2(2,:), pts2(3,:), color, 'Parent', parent, 'EdgeColor', 'none');
        end

        function [col, name] = modeAppearance(~, mode)
            switch round(mode)
                case 1, col = [0.15 0.85 0.40]; name = 'STABILIZING (LQR)';
                case 2, col = [0.20 0.80 0.65]; name = 'STABILIZING (POLE PLACEMENT)';
                case 3, col = [0.25 0.85 0.25]; name = 'STABILIZING (PID)';
                case 4, col = [0.98 0.72 0.15]; name = 'SWING-UP (ENERGY PUMP)';
                case 5, col = [0.95 0.22 0.22]; name = 'SAFE STOP (ARM LIMIT)';
                otherwise, col = [0.55 0.62 0.72]; name = 'IDLE (MOTOR OFF)';
            end
        end
    end
end
