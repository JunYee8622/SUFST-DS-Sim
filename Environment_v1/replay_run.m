function replay_run(file, varargin)
% REPLAY_RUN  Smooth replay (and optional video) of a finished simulation run.
%
% The live figures can only change when a LiDAR scan arrives: 10 per simulated second, and
% fewer per real second because the run is slower than real time. So they look like a
% slideshow. This replays the recorded run at a steady frame rate instead: the camera glides
% with the car between scans, and the point cloud refreshes each time a scan arrives, as on
% the real sensor. Everything is drawn in world coordinates, so the cones stay put.
%
%   replay_run                                  newest results/replay_*.mat, in a window
%   replay_run(file)
%   replay_run(file, 'video', 'run.mp4')        write a video instead of playing live
%   replay_run(file, 'fps', 30, 'rate', 0.5)    rate = simulated seconds per real second (0.5 = slow motion)
%
% Other options: 'snapshots' (simulated times [s] to save as PNG), 'snapDir'.
% Every run saves results/replay_<track>_<speed>mps_<time>.mat when it ends.
%
% What you see: grey dots = ground, red dots = returns above the ground, triangles = the
% track's cones (blue left, yellow right, orange), filled markers on a post = detected cones,
% green ring = true cone found, red ring = visible cone missed, magenta diamond = false detection.

ip = inputParser;
addParameter(ip, 'fps', 30);
addParameter(ip, 'rate', 1);
addParameter(ip, 'video', '');
addParameter(ip, 'snapshots', []);
addParameter(ip, 'snapDir', '');
parse(ip, varargin{:});
o = ip.Results;

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(file)
    d = dir(fullfile(here, 'results', 'replay_*.mat'));
    if isempty(d), error('replay_run:none', 'No results/replay_*.mat yet: run the simulation first.'); end
    [~, k] = max([d.datenum]);  file = fullfile(d(k).folder, d(k).name);
end
if isempty(o.snapDir), o.snapDir = fullfile(here, 'results'); end
S = load(file);  D = S.replayData;  H = D.header;  scans = D.scans;
n = numel(scans);
if n < 2, error('replay_run:short', 'The run has fewer than 2 scans.'); end
fprintf('replay_run: %s, %d scans\n', file, n);

%% everything in world coordinates, ground at z = 0
P = zeros(n, 3);  tScan = zeros(n, 1);
W = cell(n, 1);
for i = 1:n
    s = scans{i};  P(i, :) = s.sensor;  tScan(i) = s.t;
    c = cos(s.sensor(3));  sn = sin(s.sensor(3));
    p = double(s.pts);
    w.gnd = [toWorld(p(~s.isObj, 1:2), s.sensor, c, sn), p(~s.isObj, 3) - s.zg];
    w.obj = [toWorld(p(s.isObj, 1:2),  s.sensor, c, sn), p(s.isObj, 3)  - s.zg];
    w.det = toWorld(s.dets(:, 1:2), s.sensor, c, sn);  w.cls = s.dets(:, 4);
    w.tru = toWorld(s.truth(:, 1:2), s.sensor, c, sn); w.state = s.truth(:, 4);
    w.fp  = toWorld(s.fp(:, 1:2), s.sensor, c, sn);
    w.stats = s.stats;
    W{i} = w;
end
yaw = unwrap(P(:, 3));
Ts = median(diff(tScan));

%% window
fig = figure('Name', 'Replay of the run', 'NumberTitle', 'off', 'Color', [0.09 0.10 0.12], ...
    'Position', [80 80 1280 720]);
ax = axes('Parent', fig, 'Position', [0 0 1 1], 'Visible', 'off');
hold(ax, 'on');
ax.Projection = 'perspective';  ax.DataAspectRatio = [1 1 1];
allXY = [H.cones; P(:, 1:2)];
ax.XLim = [min(allXY(:, 1)) - 40, max(allXY(:, 1)) + 40];
ax.YLim = [min(allXY(:, 2)) - 40, max(allXY(:, 2)) + 40];
ax.ZLim = [-3 8];
vfov = 2 * atand(tand(30) * 720 / 1280);
try disableDefaultInteractivity(ax); catch, end
try ax.Toolbar.Visible = 'off'; catch, end

cc = [0.15 0.45 1; 1 0.85 0.05; 1 0.45 0.05];                    % blue, yellow, orange
for k = 0:2                                                     % every cone of the track, always shown
    m = H.cls == k;
    plot3(ax, H.cones(m, 1), H.cones(m, 2), zeros(nnz(m), 1), '^', 'MarkerSize', 7, ...
        'MarkerFaceColor', 0.55 * cc(k + 1, :), 'MarkerEdgeColor', 'none');
end
if ~isempty(H.dist)
    plot3(ax, H.dist(:, 1), H.dist(:, 2), zeros(size(H.dist, 1), 1), 's', 'MarkerSize', 7, ...
        'MarkerFaceColor', [0.45 0.45 0.45], 'MarkerEdgeColor', 'none');
end
h.gnd  = plot3(ax, nan, nan, nan, '.', 'Color', [0.55 0.58 0.62], 'MarkerSize', 3);
h.obj  = plot3(ax, nan, nan, nan, '.', 'Color', [1 0.15 0.15], 'MarkerSize', 9);
for k = 1:3
    h.det(k) = plot3(ax, nan, nan, nan, '^', 'MarkerSize', 11, 'MarkerFaceColor', cc(k, :), 'MarkerEdgeColor', 'w');
end
h.post = plot3(ax, nan, nan, nan, '-', 'Color', [0.8 0.8 0.85], 'LineWidth', 1);
h.ok   = plot3(ax, nan, nan, nan, '-', 'Color', [0.25 0.95 0.35], 'LineWidth', 2);
h.miss = plot3(ax, nan, nan, nan, '-', 'Color', [1 0.15 0.15], 'LineWidth', 3);
h.fp   = plot3(ax, nan, nan, nan, 'd', 'MarkerSize', 11, 'MarkerFaceColor', [1 0.2 0.85], 'MarkerEdgeColor', 'w');
h.hud  = text(ax, 0.012, 0.985, '', 'Units', 'normalized', 'VerticalAlignment', 'top', 'Clipping', 'off', ...
    'Color', 'w', 'FontName', 'Consolas', 'FontSize', 12, 'Margin', 6, 'BackgroundColor', [0.03 0.04 0.05], ...
    'Interpreter', 'none', 'HitTest', 'off');
text(ax, 0.012, 0.012, ['triangles = track cones   |   marker on a post = detected   |   green ring = found   |   ' ...
    'red ring = MISSED   |   magenta diamond = false detection   |   red dots = returns above ground'], ...
    'Units', 'normalized', 'Color', [0.75 0.78 0.85], 'FontSize', 9, 'Interpreter', 'none', 'Clipping', 'off');

%% play
dt = o.rate / o.fps;                                % simulated seconds per frame
times = tScan(1) : dt : tScan(end);
nFrames = numel(times);
vw = [];
if ~isempty(o.video)
    vw = VideoWriter(o.video, 'MPEG-4');  vw.FrameRate = o.fps;  open(vw);
end
shown = 0;  drawn = 0;  snapDone = false(size(o.snapshots));  frameMs = [];
drawScan(h, W{1}, cc, tScan(1), 1, n);  shown = 1;           % warm-up: the first draw of a new window is slow
set(ax, 'CameraPosition', [P(1, 1) - 7, P(1, 2), 2.4], 'CameraTarget', [P(1, 1) + 15, P(1, 2), -0.4], ...
    'CameraUpVector', [0 0 1], 'CameraViewAngle', vfov);
drawnow;
clk = tic;  f = 0;
while true
    tFrame = tic;
    f = f + 1;
    if isempty(vw)                                  % live: follow the clock, skip frames if drawing is slow
        tt = tScan(1) + toc(clk) * o.rate;
        if tt >= tScan(end), break; end
    else                                            % video: every frame, in order
        if f > nFrames, break; end
        tt = times(f);
    end
    i = min(floor((tt - tScan(1)) / Ts + 1e-9) + 1, n - 1);
    if i ~= shown                                   % a new scan has arrived
        drawScan(h, W{i}, cc, tt, i, n);
        shown = i;
    end
    a = min(max((tt - tScan(i)) / Ts, 0), 1);       % the camera glides with the car between scans
    px = P(i, 1) + a * (P(i + 1, 1) - P(i, 1));
    py = P(i, 2) + a * (P(i + 1, 2) - P(i, 2));
    ya = yaw(i) + a * (yaw(i + 1) - yaw(i));
    c = cos(ya);  sn = sin(ya);
    set(ax, 'CameraPosition', [px - 7 * c, py - 7 * sn, 2.4], ...
            'CameraTarget',   [px + 15 * c, py + 15 * sn, -0.4], ...
            'CameraUpVector', [0 0 1], 'CameraViewAngle', vfov);
    if ~isempty(vw)
        drawnow;  writeVideo(vw, getframe(fig));
    else
        drawnow nocallbacks;                        % draw every frame (limitrate would cap it at 20 per second)
        frameMs(end + 1) = 1e3 * toc(tFrame); %#ok<AGROW>
        pause(max(0, 1 / o.fps - toc(tFrame)));     % never faster than the chosen frame rate
    end
    drawn = drawn + 1;
    for q = find(~snapDone & o.snapshots <= tt)
        drawnow;  exportgraphics(fig, fullfile(o.snapDir, sprintf('replay_snapshot_%05.1fs.png', o.snapshots(q))));
        snapDone(q) = true;
    end
    if ~ishandle(fig), break; end
end
wall = toc(clk);
if ~isempty(vw)
    close(vw);  fprintf('video written: %s (%d frames, %g fps, %.1f s of run)\n', o.video, drawn, o.fps, times(end) - times(1));
else
    fprintf('played %.1f s of run in %.1f s: %d frames drawn = %.1f fps (asked for up to %g); a frame takes %.0f ms (median), %.0f ms (slowest)\n', ...
        tScan(end) - tScan(1), wall, drawn, drawn / wall, o.fps, median(frameMs), max(frameMs));
end
end


function xyw = toWorld(xy, sensor, c, sn)
% sensor-frame [x y] -> world [x y]; sensor = [world x, world y, yaw]
if isempty(xy), xyw = zeros(0, 2); return; end
xyw = [sensor(1) + c * xy(:, 1) - sn * xy(:, 2), sensor(2) + sn * xy(:, 1) + c * xy(:, 2)];
end


function drawScan(h, w, cc, tt, i, n)
set(h.gnd, 'XData', w.gnd(:, 1), 'YData', w.gnd(:, 2), 'ZData', w.gnd(:, 3));
set(h.obj, 'XData', w.obj(:, 1), 'YData', w.obj(:, 2), 'ZData', w.obj(:, 3));
for k = 0:2                                         % detections: a marker on a post
    m = w.cls == k;  if k == 2, m = w.cls >= 2; end
    set(h.det(k + 1), 'XData', w.det(m, 1), 'YData', w.det(m, 2), 'ZData', 0.9 * ones(nnz(m), 1));
end
set(h.post, 'XData', postLines(w.det(:, 1), w.det(:, 2), 0, 0.9), 'YData', postLines(w.det(:, 2), w.det(:, 2), 0, 0), ...
    'ZData', postLines([], [], 0, 0.9, size(w.det, 1)));
[x, y] = ringLines(w.tru(w.state == 1, :), 0.3);   set(h.ok,   'XData', x, 'YData', y, 'ZData', 0.02 * ones(size(x)));
[x, y] = ringLines(w.tru(w.state == 0, :), 0.35);  set(h.miss, 'XData', x, 'YData', y, 'ZData', 0.02 * ones(size(x)));
set(h.fp, 'XData', w.fp(:, 1), 'YData', w.fp(:, 2), 'ZData', 0.9 * ones(size(w.fp, 1), 1));
st = w.stats;
if st(2) > 0, rec = sprintf('%3.0f %%', 100 * st(3) / st(2)); else, rec = '  - '; end
set(h.hud, 'String', { ...
    sprintf('scan %d of %d   (%.1f s)', i, n, tt), ...
    sprintf('DETECTED %3d', size(w.det, 1)), ...
    sprintf('FOUND    %3d of %d   recall %s', st(3), st(2), rec), ...
    sprintf('MISSED   %3d   FALSE DETECTIONS %d', st(5), st(4))});
end


function [x, y] = ringLines(xy, r)
% circles of radius r around each row of xy, as one NaN-separated line
if isempty(xy), x = nan; y = nan; return; end
a = linspace(0, 2 * pi, 24);
x = [];  y = [];
for k = 1:size(xy, 1)
    x = [x, xy(k, 1) + r * cos(a), nan]; %#ok<AGROW>
    y = [y, xy(k, 2) + r * sin(a), nan]; %#ok<AGROW>
end
end


function v = postLines(a, ~, z0, z1, varargin)
% vertical post under each detection marker: coordinates for plot3 (x, y or z series)
if nargin >= 5                                        % z series
    k = varargin{1};
    v = reshape([z0 * ones(1, k); z1 * ones(1, k); nan(1, k)], 1, []);
    if isempty(v), v = nan; end
    return;
end
v = reshape([a(:)'; a(:)'; nan(1, numel(a))], 1, []);
if isempty(v), v = nan; end
end
