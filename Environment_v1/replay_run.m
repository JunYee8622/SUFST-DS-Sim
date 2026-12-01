function replay_run(file, varargin)
% REPLAY_RUN  Smooth view of a simulation run: replay a finished one, or follow one that is going.
%
% The figures inside the simulation can only change when a LiDAR scan arrives (10 per simulated
% second, and fewer per real second because the run is slower than real time), and MATLAB is busy
% computing the next step in between, so they look like a slideshow. This player draws at a steady
% frame rate instead: the camera glides with the car between scans, and the point cloud refreshes
% each time a scan arrives, as on the real sensor. Everything is drawn in world coordinates, so the
% cones stay put.
%
%   replay_run                                  newest finished run (results/replay_*.mat), in a window
%   replay_run(file)                            a given recording
%   replay_run([], 'video', 'run.mp4')          write a video instead of playing live
%   replay_run([], 'rate', 0.5)                 slow motion (simulated seconds per real second)
%   replay_run([], 'live', true)                FOLLOW A RUN THAT IS GOING: open a second MATLAB window, type
%                                               this, then press Run in the first. It plays about 'delay'
%                                               seconds (default 0.6) behind the simulation.
%
% Other options: 'fps' (30), 'snapshots' (simulated times [s] to save as PNG), 'snapDir'.
% Every run saves results/replay_<track>_<speed>mps_<time>.mat when it ends.
%
% What you see: grey dots = ground, red dots = returns above the ground, triangles = the track's
% cones (blue left, yellow right, orange), marker on a post = detected cone, green ring = true cone
% found, red ring = visible cone missed, magenta diamond = false detection.

ip = inputParser;
addParameter(ip, 'fps', 30);
addParameter(ip, 'rate', 1);
addParameter(ip, 'video', '');
addParameter(ip, 'snapshots', []);
addParameter(ip, 'snapDir', '');
addParameter(ip, 'live', false);
addParameter(ip, 'delay', 0.6);
parse(ip, varargin{:});
o = ip.Results;
live = o.live;

here = fileparts(mfilename('fullpath'));
liveDir = fullfile(tempdir, 'sufst_live');
if isempty(o.snapDir), o.snapDir = fullfile(here, 'results'); end

P = zeros(0, 3);  tScan = zeros(0, 1);  W = {};  nL = 0;  done = true;  runId = 0;
if live
    fprintf('replay_run: waiting for a run to start (press Run in the simulation)...\n');
    H = [];
    while isempty(H)
        try
            if isfile(fullfile(liveDir, 'header.mat')) && ~isfile(fullfile(liveDir, 'done.mat'))
                hh = load(fullfile(liveDir, 'header.mat'), 'H');  H = hh.H;
            end
        catch, H = [];
        end
        if isempty(H), pause(0.3); end
    end
    runId = H.runId;  done = false;
    fprintf('replay_run: following the run (about %.1f s behind it)\n', o.delay);
else
    if nargin < 1 || isempty(file)
        d = dir(fullfile(here, 'results', 'replay_*.mat'));
        if isempty(d), error('replay_run:none', 'No results/replay_*.mat yet: run the simulation first.'); end
        [~, k] = max([d.datenum]);  file = fullfile(d(k).folder, d(k).name);
    end
    S = load(file);  D = S.replayData;  H = D.header;
    n = numel(D.scans);
    if n < 2, error('replay_run:short', 'The run has fewer than 2 scans.'); end
    fprintf('replay_run: %s, %d scans\n', file, n);
    for i = 1:n
        [W{i}, P(i, :), tScan(i, 1)] = worldScan(D.scans{i}); %#ok<AGROW>
    end
    nL = n;
end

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
h.hud  = text(ax, 0.012, 0.985, 'waiting for the first scans...', 'Units', 'normalized', 'VerticalAlignment', 'top', ...
    'Clipping', 'off', 'Color', 'w', 'FontName', 'Consolas', 'FontSize', 12, 'Margin', 6, ...
    'BackgroundColor', [0.03 0.04 0.05], 'Interpreter', 'none', 'HitTest', 'off');
text(ax, 0.012, 0.012, ['triangles = track cones   |   marker on a post = detected   |   green ring = found   |   ' ...
    'red ring = MISSED   |   magenta diamond = false detection   |   red dots = returns above ground'], ...
    'Units', 'normalized', 'Color', [0.75 0.78 0.85], 'FontSize', 9, 'Interpreter', 'none', 'Clipping', 'off');
drawnow;                                            % the first draw of a new window is slow: do it now

%% play
Ts = 0.1;  if nL >= 2, Ts = median(diff(tScan)); end
nFrames = 0;  times = [];
vw = [];
if ~live
    times = tScan(1) : o.rate / o.fps : tScan(end);
    nFrames = numel(times);
    if ~isempty(o.video)
        vw = VideoWriter(o.video, 'MPEG-4');  vw.FrameRate = o.fps;  open(vw);
    end
end
shown = 0;  drawn = 0;  f = 0;  tt = [];  yaw = [];  stalls = 0;
snapDone = false(size(o.snapshots));  frameMs = [];  gapMs = [];  buf = [];
if nL >= 1                                          % warm-up draw of the first scan
    drawScan(h, W{1}, cc, tScan(1), 1, nL);  shown = 1;  drawnow;
end
clk = tic;  tPrev = tic;  tLastFrame = tic;
while ishandle(fig)
    tFrame = tic;
    f = f + 1;
    if live
        if mod(f, 3) == 1 || nL < 3                 % look for new scans about every third frame
            nOld = nL;
            [W, P, tScan, nL, done, newRun] = pollLive(liveDir, W, P, tScan, nL, runId);
            if newRun                               % the simulation was started again: start over
                close(fig);  replay_run([], varargin{:});  return;
            end
            if nL > nOld, yaw = unwrap(P(:, 3)); end
        end
        if isempty(tt)                              % wait until a little is buffered, then start
            if nL >= 3 && tScan(nL) - tScan(1) >= o.delay
                tt = tScan(nL) - o.delay;  tPrev = tic;  Ts = median(diff(tScan));  clk = tic;
            else
                if done && nL < 3, break; end
                pause(0.03);  continue;
            end
        else
            dtw = toc(tPrev);  tPrev = tic;
            buffer = tScan(nL) - tt;                % behind the simulation: slow down; too close: wait
            r = min(max(1 + 2 * (buffer - o.delay), 0.15), 2);
            tNext = tt + dtw * r;
            if tNext > tScan(nL) - 1e-3, stalls = stalls + 1; end
            tt = min(tNext, tScan(nL) - 1e-3);
            buf(end + 1) = tScan(nL) - tt; %#ok<AGROW>
            if done && tt >= tScan(nL) - 2e-3, break; end
        end
    elseif isempty(vw)                              % replay: follow the clock, skip frames if drawing is slow
        tt = tScan(1) + toc(clk) * o.rate;
        if tt >= tScan(end), break; end
    else                                            % video: every frame, in order
        if f > nFrames, break; end
        tt = times(f);
    end
    i = min(floor((tt - tScan(1)) / Ts + 1e-9) + 1, nL - 1);
    if i ~= shown                                   % a new scan has arrived
        drawScan(h, W{i}, cc, tt, i, nL);
        shown = i;
    end
    a = min(max((tt - tScan(i)) / Ts, 0), 1);       % the camera glides with the car between scans
    if isempty(yaw), yaw = unwrap(P(:, 3)); end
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
    gapMs(end + 1) = 1e3 * toc(tLastFrame);  tLastFrame = tic; %#ok<AGROW>
    drawn = drawn + 1;
    for q = find(~snapDone & o.snapshots <= tt)
        drawnow;  exportgraphics(fig, fullfile(o.snapDir, sprintf('replay_snapshot_%05.1fs.png', o.snapshots(q))));
        snapDone(q) = true;
    end
end
wall = toc(clk);
if ~isempty(vw)
    close(vw);  fprintf('video written: %s (%d frames, %g fps, %.1f s of run)\n', o.video, drawn, o.fps, times(end) - times(1));
elseif live
    g = gapMs(2:end);
    fprintf(['followed %d scans: %d frames in %.1f s = %.1f fps | time between frames: median %.0f ms, 95%% %.0f ms, ' ...
        'longest %.0f ms | %d frames waited for the simulation, buffer %.2f s on average\n'], ...
        nL, drawn, wall, drawn / wall, median(g), prctile(g, 95), max(g), stalls, mean(buf));
else
    fprintf('played %.1f s of run in %.1f s: %d frames drawn = %.1f fps (asked for up to %g); a frame takes %.0f ms (median), %.0f ms (slowest)\n', ...
        tScan(end) - tScan(1), wall, drawn, drawn / wall, o.fps, median(frameMs), max(frameMs));
end
end


function [w, sensor, t] = worldScan(s)
% One recorded scan -> world coordinates, ground at z = 0
sensor = s.sensor;  t = s.t;
c = cos(sensor(3));  sn = sin(sensor(3));
p = double(s.pts);
w.gnd = [toWorld(p(~s.isObj, 1:2), sensor, c, sn), p(~s.isObj, 3) - s.zg];
w.obj = [toWorld(p(s.isObj, 1:2),  sensor, c, sn), p(s.isObj, 3)  - s.zg];
w.det = toWorld(s.dets(:, 1:2), sensor, c, sn);   w.cls = s.dets(:, 4);
w.tru = toWorld(s.truth(:, 1:2), sensor, c, sn);  w.state = s.truth(:, 4);
w.fp  = toWorld(s.fp(:, 1:2), sensor, c, sn);
w.stats = s.stats;
end


function [W, P, tScan, nL, done, newRun] = pollLive(liveDir, W, P, tScan, nL, runId)
% Pick up the scans the simulation has written since the last look
newRun = false;
done = isfile(fullfile(liveDir, 'done.mat'));       % read before listing, so the listing is complete if done
try
    hh = load(fullfile(liveDir, 'header.mat'), 'H');
    if hh.H.runId ~= runId, newRun = true; return; end
catch
end
d = dir(fullfile(liveDir, 'scan_*.mat'));
for k = nL + 1 : numel(d)
    try
        S = load(fullfile(d(k).folder, d(k).name), 's');
    catch
        break;
    end
    [w, sensor, t] = worldScan(S.s);
    nL = nL + 1;  W{nL} = w;  P(nL, :) = sensor;  tScan(nL, 1) = t; %#ok<AGROW>
end
end


function xyw = toWorld(xy, sensor, c, sn)
% sensor-frame [x y] -> world [x y]; sensor = [world x, world y, yaw]
if isempty(xy), xyw = zeros(0, 2); return; end
xyw = [sensor(1) + c * xy(:, 1) - sn * xy(:, 2), sensor(2) + sn * xy(:, 1) + c * xy(:, 2)];
end


function drawScan(h, w, cc, tt, i, n) %#ok<INUSL>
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
    sprintf('scan %d   (%.1f s)', i, tt), ...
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
