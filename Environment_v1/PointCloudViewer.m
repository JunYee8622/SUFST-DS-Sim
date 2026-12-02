classdef PointCloudViewer < matlab.System
    % POINTCLOUDVIEWER  LiDAR view: what the sensor sees, seen from above.
    %
    % Inputs
    %   ptCloud  [M x N x 3]  point cloud from the LiDAR Post-Processing block
    %                         (sensor frame: x forward, y left, z up)
    %   cones    [K x 4]      detections from the Perception block, rows
    %                         [x y z class]; NaN rows are ignored
    %
    % The default view is TOP-DOWN with the car at the origin looking up the screen
    % (forward = up, left = left), so the cone layout is easy to read. Grey dots are
    % ground returns, red dots are returns standing above the ground (cones and other
    % objects), and each detected cone is a ring: blue = left, yellow = right,
    % orange = other. Grid lines every 5 m, rings at 10 / 20 / 30 m.
    %
    % This window shows the LiDAR data and the detections only. The score, the true
    % cones and the missed / false detections are in the Camera View 3D window.
    %
    % Set TopDown = false for the old oblique 3-D view. Drag with the mouse to rotate
    % either view. Plain MATLAB graphics only - no toolbox needed.

    properties (Nontunable)
        XLim        = [-5 40]    % view limits in the sensor frame [m] (x = forward)
        YLim        = [-20 20]   %                                       (y = left)
        ZLim        = [-1.5 1.5]
        GroundTol   = 0.04       % points higher than this above the ground are "objects" [m]
        ThinGround  = 4          % draw every n-th ground point (speed)
        TopDown     = true       % true = bird's-eye view, false = oblique 3-D view
        DrawEvery   = 1          % redraw only every n-th scan (1 = every scan, about 5-15 ms per draw).
                                 % Raise it if the run is too slow; the score is not affected
        Ts          = 0.1        % [s] scan period (one update per LiDAR scan)
    end

    properties (Access = private)
        Fig
        Ax
        hGround
        hObj
        hLeft
        hRight
        hOther
        hTitle
        Count = 0
    end

    methods (Access = protected)
        function setupImpl(obj)
            if smooth_viewer('enabled')                   % drawn by the second MATLAB instead
                obj.Fig = [];
                return;
            end
            obj.Fig = figure('Name', 'LiDAR view - what the sensor sees (top-down)', ...
                'NumberTitle', 'off', 'Position', [100 80 820 820]);
            try theme(obj.Fig, 'light'); catch, set(obj.Fig, 'Color', 'w'); end
            ax = axes('Parent', obj.Fig, 'Position', [0.08 0.07 0.90 0.86]);
            obj.Ax = ax;
            hold(ax, 'on'); box(ax, 'on');
            ax.XGrid = 'on';  ax.YGrid = 'on';  ax.ZGrid = 'off';
            ax.GridAlpha = 0.25;
            ax.XMinorGrid = 'off';  ax.YMinorGrid = 'off';
            ax.XTick = -20:5:60;  ax.YTick = -30:5:30;

            % distance rings 10 / 20 / 30 m around the sensor
            a = linspace(-pi, pi, 120);
            for r = [10 20 30]
                plot3(ax, r * cos(a), r * sin(a), zeros(size(a)), '-', 'Color', [0.80 0.82 0.86], 'LineWidth', 1, ...
                    'HandleVisibility', 'off');
                text(ax, r, 0, 0, sprintf(' %d m', r), 'Color', [0.45 0.48 0.55], 'FontSize', 9, ...
                    'HandleVisibility', 'off');
            end

            obj.hGround = plot3(ax, nan, nan, nan, '.', 'Color', [0.72 0.72 0.72], 'MarkerSize', 4);
            obj.hObj    = plot3(ax, nan, nan, nan, '.', 'Color', [0.85 0 0],       'MarkerSize', 14);
            obj.hLeft   = plot3(ax, nan, nan, nan, 'o', 'MarkerSize', 18, 'LineWidth', 2.5, 'Color', [0 0.45 0.9]);
            obj.hRight  = plot3(ax, nan, nan, nan, 'o', 'MarkerSize', 18, 'LineWidth', 2.5, 'Color', [0.9 0.7 0]);
            obj.hOther  = plot3(ax, nan, nan, nan, 'o', 'MarkerSize', 18, 'LineWidth', 2.5, 'Color', [1 0.45 0]);
            plot3(ax, 0, 0, 0, 'kp', 'MarkerSize', 16, 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');   % the sensor

            obj.applyView();
            xlabel(ax, 'x forward [m]'); ylabel(ax, 'y left [m]');
            obj.hTitle = title(ax, 'waiting for first scan', 'Interpreter', 'none');
            lg = legend(ax, [obj.hGround obj.hObj obj.hLeft obj.hRight obj.hOther], ...
                {'ground', 'objects above ground', 'detected: left', 'detected: right', 'detected: other'}, ...
                'Location', 'northeast', 'FontSize', 9);
            lg.AutoUpdate = 'off';
            obj.Count = 0;
        end

        function stepImpl(obj, ptCloud, cones)
            if isempty(obj.Fig) || ~isvalid(obj.Fig)      % window was closed
                return;
            end
            obj.Count = obj.Count + 1;
            if mod(obj.Count, 10) == 1
                obj.applyLimits();     % MATLAB can rescale the axes; put the zoom back
            end
            if obj.DrawEvery > 1 && mod(obj.Count - 1, obj.DrawEvery) ~= 0
                return;                % skip this scan's drawing
            end
            perfTimer('start', 'lidarview');

            xyz = reshape(ptCloud, [], 3);
            xyz = xyz(all(isfinite(xyz), 2) & any(xyz ~= 0, 2), :);
            nObj = 0;
            if ~isempty(xyz)
                zg  = PointCloudViewer.groundZ(xyz(:, 3));
                isObj = xyz(:, 3) > zg + obj.GroundTol;
                g = xyz(~isObj, :);
                g = g(1:obj.ThinGround:end, :);
                o = xyz(isObj, :);
                nObj = size(o, 1);
                set(obj.hGround, 'XData', g(:,1), 'YData', g(:,2), 'ZData', g(:,3));
                set(obj.hObj,    'XData', o(:,1), 'YData', o(:,2), 'ZData', o(:,3));
            end

            ok = all(isfinite(cones(:, 1:3)), 2);
            c  = cones(ok, :);
            PointCloudViewer.setPts(obj.hLeft,  c(c(:,4) == 0, :));
            PointCloudViewer.setPts(obj.hRight, c(c(:,4) == 1, :));
            PointCloudViewer.setPts(obj.hOther, c(c(:,4) ~= 0 & c(:,4) ~= 1, :));

            set(obj.hTitle, 'String', sprintf( ...
                'LiDAR view   |   scan %d   |   %d points, %d above ground   |   %d cones detected', ...
                obj.Count, size(xyz, 1), nObj, size(c, 1)));
            drawnow limitrate;
            perfTimer('stop', 'lidarview');
        end

        function releaseImpl(~)
            % leave the figure open so the last scan can be inspected
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts);
        end

        function num = getNumInputsImpl(~),  num = 2; end
        function num = getNumOutputsImpl(~), num = 0; end
        function [n1, n2] = getInputNamesImpl(~)
            n1 = 'ptCloud'; n2 = 'cones';
        end
        function flag = supportsMultipleInstanceImpl(~)
            flag = false;
        end
    end

    methods (Access = private)
        function applyLimits(obj)
            ax = obj.Ax;
            if isempty(ax) || ~isvalid(ax), return; end
            ax.PlotBoxAspectRatioMode = 'auto';
            ax.DataAspectRatio = [1 1 1];
            ax.XLim = obj.XLim;  ax.YLim = obj.YLim;  ax.ZLim = obj.ZLim;
        end

        function applyView(obj)
            ax = obj.Ax;
            obj.applyLimits();
            if obj.TopDown
                view(ax, 2);                     % looking straight down ...
                ax.CameraUpVector = [1 0 0];     % ... with forward (x) up the screen, so left (y) is on the left
                ax.YDir = 'normal';
            else
                view(ax, -75, 28);
            end
        end
    end

    methods (Static, Access = private)
        function setPts(h, c)
            if isempty(c)
                set(h, 'XData', nan, 'YData', nan, 'ZData', nan);
            else
                set(h, 'XData', c(:,1), 'YData', c(:,2), 'ZData', c(:,3));
            end
        end

        function zg = groundZ(z)
            % Ground = the most common height (the ground is most of the scan)
            bin = 0.02;
            edges = floor(min(z)/bin)*bin : bin : ceil(max(z)/bin)*bin + bin;
            if numel(edges) < 2, zg = median(z); return; end
            n = histcounts(z, edges);
            [~, k] = max(n);
            zg = (edges(k) + edges(k+1)) / 2;
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('PointCloudViewer', ...
                'Title', 'Point Cloud Viewer', ...
                'Text', 'LiDAR view: the point cloud and the detected cones, seen from above.');
        end
    end
end
