function [stillOpen, runId] = replay_run(file, varargin)
% REPLAY_RUN  Smooth camera view + point cloud view: replay a finished run, or follow one that is going.
%
% A point cloud can only change when a LiDAR scan arrives (10 per simulated second, fewer per real
% second when the run is slower than real time). This player draws at a steady frame rate in
% between: the camera and the top-down view glide with the car, and the cloud refreshes each time a
% scan arrives, as on the real sensor. Everything is drawn in world coordinates, so the cones stay put.
% When following a slow run it plays at the speed the simulation produces scans: smooth slow
% motion instead of stop and go.
%
%   replay_run                                  newest finished run (results/replay_*.mat), in a window
%   replay_run(file)                            a given recording
%   replay_run([], 'video', 'run.mp4')          write a video instead of playing live
%   replay_run([], 'rate', 0.5)                 slow motion (simulated seconds per real second)
%   replay_run([], 'live', true)                follow a run that is going, from a SECOND MATLAB
%                                               (smooth_viewer starts that by itself)
%
% Other options: 'fps' (30), 'delay' (live: simulated seconds kept behind the newest scan, 0.3),
% 'snapshots' (simulated times [s] to save as PNG), 'snapDir', 'after' (live: skip the run with
% this id). Every run saves results/replay_<track>_<speed>mps_<time>.mat when it ends.
%
% Left, camera view: grey = ground, coloured dots = returns on a detected cone, red dots = other
% returns above ground, cone model = detection, green ring = true cone found, red ring + pin =
% visible cone missed, magenta pin = false detection, dim triangles = every cone of the track.
% Right, point cloud from above (car pointing up): ground, objects, detections as circles.

ip = inputParser;
addParameter(ip, 'fps', 30);
addParameter(ip, 'rate', 1);
addParameter(ip, 'video', '');
addParameter(ip, 'snapshots', []);
addParameter(ip, 'snapDir', '');
addParameter(ip, 'live', false);
addParameter(ip, 'delay', 0.3);
addParameter(ip, 'after', 0);
parse(ip, varargin{:});
o = ip.Results;
live = o.live;
stillOpen = true;  runId = o.after;

here = fileparts(mfilename('fullpath'));
liveDir = smooth_viewer('folder');
if isempty(o.snapDir), o.snapDir = fullfile(here, 'results'); end
old = findall(groot, 'Type', 'figure', 'Tag', 'sufst_replay');

P = zeros(0, 3);  tScan = zeros(0, 1);  W = {};  nL = 0;  done = true;
if live
    fprintf('replay_run: waiting for a run to start (press Run in the simulation)...\n');
    H = [];
    while isempty(H)
        heartbeat(liveDir);
        try
            if isfile(fullfile(liveDir, 'header.mat')) && ~isfile(fullfile(liveDir, 'done.mat'))
                hh = load(fullfile(liveDir, 'header.mat'), 'H');
                if hh.H.runId ~= o.after, H = hh.H; end
            end
        catch, H = [];
        end
        if isempty(H)
            if ~isempty(old) && ~any(ishandle(old)), stillOpen = false; return; end   % window closed
            pause(0.3);
        end
    end
    runId = H.runId;  done = false;
    fprintf('replay_run: following the run\n');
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

%% window: camera view on the left, point cloud from above on the right
delete(old(ishandle(old)));
fig = figure('Name', 'Camera view and point cloud view', 'NumberTitle', 'off', 'Tag', 'sufst_replay', ...
    'Color', [0.09 0.10 0.12], 'Position', [40 80 1500 720], 'MenuBar', 'none', 'ToolBar', 'none');
pCam = uipanel(fig, 'Position', [0 0 0.64 1], 'BorderType', 'none', 'BackgroundColor', [0.09 0.10 0.12]);
pTop = uipanel(fig, 'Position', [0.642 0 0.358 1], 'BorderType', 'none', 'BackgroundColor', [0.09 0.10 0.12]);
cc = [0.10 0.35 1.00; 1.00 0.85 0.05; 1.00 0.45 0.00; 0.80 0.80 0.80];   % blue, yellow, orange, unknown
allXY = [H.cones; P(:, 1:2)];
lim = [min(allXY, [], 1) - 60; max(allXY, [], 1) + 60];
cam = makeScene(pCam, H, cc, lim, 'perspective');
top = makeScene(pTop, H, cc, lim, 'orthographic');
[cam.coneV, cam.coneF, cam.coneCode] = CameraViewer3D.coneModel();
cam.cones = patch(cam.ax, 'Faces', zeros(0, 4), 'Vertices', zeros(0, 3), 'FaceVertexCData', zeros(0, 3), ...
    'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'none');
for k = 1:4
    top.det(k) = plot3(top.ax, nan, nan, nan, 'o', 'MarkerSize', 13, 'LineWidth', 2, 'Color', cc(k, :));
end
top.car   = plot3(top.ax, nan, nan, nan, '^', 'MarkerSize', 13, 'MarkerFaceColor', [0.2 0.9 0.3], 'MarkerEdgeColor', 'w');
top.rings = plot3(top.ax, nan, nan, nan, '-', 'Color', [0.35 0.38 0.45]);
cam.hud = text(cam.ax, 0.012, 0.985, 'waiting for the first scans...', 'Units', 'normalized', ...
    'VerticalAlignment', 'top', 'Clipping', 'off', 'Color', 'w', 'FontName', 'Consolas', 'FontSize', 12, ...
    'Margin', 6, 'BackgroundColor', [0.03 0.04 0.05], 'Interpreter', 'none');
text(cam.ax, 0.012, 0.015, 'cone = detected | green ring = found | red ring + pin = MISSED | magenta pin = false detection', ...
    'Units', 'normalized', 'Color', [0.75 0.78 0.85], 'FontSize', 9, 'Interpreter', 'none', 'Clipping', 'off');
text(top.ax, 0.02, 0.985, 'POINT CLOUD from above, car pointing up, rings 10 / 20 / 30 m', 'Units', 'normalized', ...
    'VerticalAlignment', 'top', 'Color', 'w', 'FontSize', 10, 'Interpreter', 'none', 'Clipping', 'off');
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
speed = 0.5;  rate = 0.5;  arrivals = zeros(0, 2);   % live: how fast the simulation makes scans
clk = tic;  tPrev = tic;  tLastFrame = tic;  tBeat = tic;
while ishandle(fig)
    tFrame = tic;
    f = f + 1;
    if live
        if toc(tBeat) > 1, heartbeat(liveDir);  tBeat = tic; end
        if mod(f, 3) == 1 || nL < 3                 % look for new scans about every third frame
            nOld = nL;
            [W, P, tScan, nL, done, newRun] = pollLive(liveDir, W, P, tScan, nL, runId);
            if newRun                               % the simulation was started again: start over
                runId = o.after;  return;
            end
            if nL > nOld
                yaw = unwrap(P(:, 3));
                arrivals(end + 1, :) = [toc(clk), tScan(nL)]; %#ok<AGROW>
                arrivals = arrivals(arrivals(:, 1) > arrivals(end, 1) - 4, :);   % last 4 s
                span = arrivals(end, 1) - arrivals(1, 1);
                if span > 1.5, speed = (arrivals(end, 2) - arrivals(1, 2)) / span; end
            end
        end
        if isempty(tt)                              % wait until a little is buffered, then start
            if nL >= 4
                Ts = median(diff(tScan));
                tt = max(tScan(1), tScan(nL) - o.delay);  tPrev = tic;
            else
                if done, break; end
                pause(0.03);  continue;
            end
        else
            dtw = toc(tPrev);  tPrev = tic;
            % where the simulation probably is by now, so the buffer does not jump with each arrival
            est = tScan(nL);
            if ~done, est = est + min(speed * (toc(clk) - arrivals(end, 1)), Ts); end
            want = speed * min(max(1 + 1.2 * (est - tt - o.delay - Ts / 2), 0.3), 1.8);
            if done, want = max(speed, 0.3); end
            rate = rate + (want - rate) * min(dtw / 0.5, 1);   % change speed gently
            tNext = tt + dtw * min(rate, 2);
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
    i = min(max(find(tScan(1:nL) <= tt + 1e-9, 1, 'last'), 1), nL - 1);
    if i ~= shown                                   % a new scan has arrived
        drawScan(cam, top, W{i}, cc, tt, i);
        shown = i;
    end
    a = min(max((tt - tScan(i)) / (tScan(i + 1) - tScan(i)), 0), 1);   % glide between scans
    if isempty(yaw), yaw = unwrap(P(:, 3)); end
    px = P(i, 1) + a * (P(i + 1, 1) - P(i, 1));     % the LiDAR
    py = P(i, 2) + a * (P(i + 1, 2) - P(i, 2));
    ya = yaw(i) + a * (yaw(i + 1) - yaw(i));
    moveCameras(cam, top, px, py, ya, W{i}.lidarX);
    if ~isempty(vw)
        drawnow;  writeVideo(vw, getframe(fig));
    else
        drawnow;                                    % draw every frame
        frameMs(end + 1) = 1e3 * toc(tFrame); %#ok<AGROW>
        pause(max(0, 1 / o.fps - toc(tFrame)));     % never faster than the chosen frame rate
    end
    gapMs(end + 1) = 1e3 * toc(tLastFrame);  tLastFrame = tic; %#ok<AGROW>
    drawn = drawn + 1;
    for q = find(~snapDone & o.snapshots <= tt)
        drawnow;  exportapp(fig, fullfile(o.snapDir, sprintf('replay_snapshot_%05.1fs.png', o.snapshots(q))));
        snapDone(q) = true;
    end
end
wall = toc(clk);
stillOpen = ishandle(fig);
if ~isempty(vw)
    close(vw);  fprintf('video written: %s (%d frames, %g fps, %.1f s of run)\n', o.video, drawn, o.fps, times(end) - times(1));
elseif live && numel(gapMs) > 2
    g = sort(gapMs(3:end));
    fprintf(['followed %d scans: %d frames in %.1f s = %.1f fps | time between frames: median %.0f ms, 95%% %.0f ms, ' ...
        'longest %.0f ms | %d frames waited for the simulation, %.2f s behind on average, simulation at %.2f x real time\n'], ...
        nL, drawn, wall, drawn / wall, median(g), g(ceil(0.95 * numel(g))), g(end), stalls, mean(buf), speed);
elseif ~live && ~isempty(frameMs)
    fprintf('played %.1f s of run in %.1f s: %d frames drawn = %.1f fps (asked for up to %g); a frame takes %.0f ms (median), %.0f ms (slowest)\n', ...
        tScan(end) - tScan(1), wall, drawn, drawn / wall, o.fps, median(frameMs), max(frameMs));
end
if nargout == 0, clear stillOpen runId; end
end


function heartbeat(folder)
% tells the simulation that a viewer is running
try
    if ~exist(folder, 'dir'), mkdir(folder); end
    fid = fopen(fullfile(folder, 'viewer.alive'), 'w');
    fprintf(fid, '%.8f\n', now); %#ok<TNOW1>
    fclose(fid);
catch
end
end


function v = makeScene(parent, H, cc, lim, projection)
% one view: axes with the whole track and empty plots for what changes
v.ax = axes('Parent', parent, 'Position', [0 0 1 1], 'Visible', 'off');
hold(v.ax, 'on');
v.ax.Projection = projection;  v.ax.DataAspectRatio = [1 1 1];
v.ax.XLim = lim(:, 1)';  v.ax.YLim = lim(:, 2)';  v.ax.ZLim = [-3 8];
v.ax.Clipping = 'off';
try v.ax.Interactions = []; catch, end            % no toolbar or mouse tools: they are
try v.ax.Toolbar = []; catch, end                 % re-evaluated at every camera move
[gx, gy] = grid5(lim);
plot3(v.ax, gx, gy, -0.01 * ones(size(gx)), '-', 'Color', [0.17 0.19 0.23]);
for k = 0:2                                                     % every cone of the track, dim
    m = H.cls == k;
    plot3(v.ax, H.cones(m, 1), H.cones(m, 2), zeros(nnz(m), 1), '^', 'MarkerSize', 4, ...
        'MarkerFaceColor', 0.5 * cc(k + 1, :), 'MarkerEdgeColor', 'none');
end
if ~isempty(H.dist)
    plot3(v.ax, H.dist(:, 1), H.dist(:, 2), zeros(size(H.dist, 1), 1), 's', 'MarkerSize', 6, ...
        'MarkerFaceColor', [0.45 0.45 0.45], 'MarkerEdgeColor', 'none');
end
v.gnd = plot3(v.ax, nan, nan, nan, '.', 'Color', [0.55 0.58 0.62], 'MarkerSize', 3);
v.obj = plot3(v.ax, nan, nan, nan, '.', 'Color', [1 0.15 0.15], 'MarkerSize', 9);
for k = 1:4
    v.tint(k) = plot3(v.ax, nan, nan, nan, '.', 'Color', cc(k, :), 'MarkerSize', 11);
end
v.unseen = plot3(v.ax, nan, nan, nan, ':', 'Color', [0.5 0.5 0.55]);
v.ok     = plot3(v.ax, nan, nan, nan, '-', 'Color', [0.25 0.95 0.35], 'LineWidth', 1.5);
v.miss   = plot3(v.ax, nan, nan, nan, '-', 'Color', [1 0.15 0.15], 'LineWidth', 2.5);
v.fp     = plot3(v.ax, nan, nan, nan, '-', 'Color', [1 0.2 0.85], 'LineWidth', 2.5);
v.fpTop  = plot3(v.ax, nan, nan, nan, 'd', 'MarkerSize', 8, 'MarkerFaceColor', [1 0.2 0.85], 'MarkerEdgeColor', 'none');
end


function [x, y] = grid5(lim)
% 5 m grid over the whole scene, as one NaN-separated line
xs = 5 * floor(lim(1, 1) / 5) : 5 : lim(2, 1);  ys = 5 * floor(lim(1, 2) / 5) : 5 : lim(2, 2);
x = [reshape([xs; xs; nan(size(xs))], 1, []), reshape([repmat(lim(:, 1), 1, numel(ys)); nan(size(ys))], 1, [])];
y = [reshape([repmat(lim(:, 2), 1, numel(xs)); nan(size(xs))], 1, []), reshape([ys; ys; nan(size(ys))], 1, [])];
end


function moveCameras(cam, top, px, py, ya, lidarX)
c = cos(ya);  s = sin(ya);
% chase camera, as in CameraViewer3D: 6 m behind the car point, 2 m up, looking 15 deg down
back = 6 + lidarX;
cp = [px - back * c, py - back * s, 2];
set(cam.ax, 'CameraPosition', cp, 'CameraTarget', cp + 10 * [cosd(15) * c, cosd(15) * s, -sind(15)], ...
    'CameraUpVector', [0 0 1], 'CameraViewAngle', 2 * atand(tand(30) * 9 / 16));
% from above: car pointing up the screen, more road ahead than behind
mid = [px + 12 * c, py + 12 * s];
set(top.ax, 'CameraPosition', [mid 200], 'CameraTarget', [mid 0], 'CameraUpVector', [c s 0], ...
    'CameraViewAngle', 2 * atand(24 / 200));
set(top.car, 'XData', px, 'YData', py, 'ZData', 0.5);
a = linspace(0, 2 * pi, 90);
r = [10; 20; 30];
x = [px + r .* cos(a), nan(3, 1)]';  y = [py + r .* sin(a), nan(3, 1)]';
set(top.rings, 'XData', x(:), 'YData', y(:), 'ZData', zeros(numel(x), 1));
end


function [w, sensor, t] = worldScan(s)
% One recorded scan -> world coordinates, ground at z = 0
sensor = s.sensor;  t = s.t;
c = cos(sensor(3));  sn = sin(sensor(3));
p = double(s.pts);
w.gnd = [toWorld(p(~s.isObj, 1:2), sensor, c, sn), p(~s.isObj, 3) - s.zg];
w.obj = [toWorld(p(s.isObj, 1:2),  sensor, c, sn), p(s.isObj, 3)  - s.zg];
w.det = toWorld(s.dets(:, 1:2), sensor, c, sn);
w.cls = s.dets(:, 4);  w.cls(~ismember(w.cls, [0 1 2])) = 3;
w.owner = 4 * ones(size(w.obj, 1), 1);                     % returns tinted by the cone that claims them
if ~isempty(w.det) && ~isempty(w.obj)
    dd = (w.obj(:, 1) - w.det(:, 1)').^2 + (w.obj(:, 2) - w.det(:, 2)').^2;
    [mn, j] = min(dd, [], 2);
    w.owner(mn < 0.35^2) = w.cls(j(mn < 0.35^2));
end
w.tru = toWorld(s.truth(:, 1:2), sensor, c, sn);  w.state = s.truth(:, 4);
w.fp  = toWorld(s.fp(:, 1:2), sensor, c, sn);
w.stats = s.stats;
w.lidarX = s.stats(6);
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


function drawScan(cam, top, w, cc, tt, i)
miss = w.tru(w.state == 0, :);
for v = {cam, top}                                  % what both views show
    s = v{1};
    setPts(s.gnd, w.gnd);
    setPts(s.obj, w.obj(w.owner == 4, :));
    for k = 0:3, setPts(s.tint(k + 1), w.obj(w.owner == k, :)); end
    setPts(s.ok,     rings(w.tru(w.state == 1, :), 0.30));
    setPts(s.unseen, rings(w.tru(w.state == 2, :), 0.30));
    setPts(s.miss,   [rings(miss, 0.35); pins(miss, 0.7)]);
    setPts(s.fp,     pins(w.fp, 0.7));
    setPts(s.fpTop,  [w.fp, 0.7 * ones(size(w.fp, 1), 1)]);
end
% camera view: detections as cone models
n = size(w.det, 1);
if n > 0
    nv = size(cam.coneV, 1);  nf = size(cam.coneF, 1);
    V = repmat(cam.coneV, n, 1) + repelem([w.det, zeros(n, 1)], nv, 1);
    F = repmat(cam.coneF, n, 1) + repelem((0:n - 1)' * nv, nf, 1);
    C = cc(repelem(w.cls, nf) + 1, :);
    code = repmat(cam.coneCode, n, 1);
    C(code == 1, :) = 1;
    C(code == 2, :) = repmat([0.12 0.12 0.12], nnz(code == 2), 1);
    set(cam.cones, 'Faces', F, 'Vertices', V, 'FaceVertexCData', C);
else
    set(cam.cones, 'Faces', zeros(0, 4), 'Vertices', zeros(0, 3), 'FaceVertexCData', zeros(0, 3));
end
% from above: detections as circles
for k = 0:3
    m = w.cls == k;
    setPts(top.det(k + 1), [w.det(m, :), 0.4 * ones(nnz(m), 1)]);
end
st = w.stats;
if st(2) > 0, rec = sprintf('%3.0f %%', 100 * st(3) / st(2)); else, rec = '  - '; end
set(cam.hud, 'String', { ...
    sprintf('scan %d   (%.1f s)', i, tt), ...
    sprintf('DETECTED %3d', n), ...
    sprintf('FOUND    %3d of %d   recall %s', st(3), st(2), rec), ...
    sprintf('MISSED   %3d   FALSE DETECTIONS %d', st(5), st(4))});
end


function setPts(h, p)
if isempty(p), p = nan(1, 3); end
set(h, 'XData', p(:, 1), 'YData', p(:, 2), 'ZData', p(:, 3));
end


function p = rings(xy, r)
% circles of radius r on the ground around each row of xy, as one NaN-separated line
if isempty(xy), p = zeros(0, 3); return; end
a = linspace(0, 2 * pi, 25)';
n = size(xy, 1);
X = [xy(:, 1)' + r * cos(a); nan(1, n)];
Y = [xy(:, 2)' + r * sin(a); nan(1, n)];
Z = [0.02 * ones(25, n); nan(1, n)];
p = [X(:) Y(:) Z(:)];
end


function p = pins(xy, h)
% vertical lines of height h
if isempty(xy), p = zeros(0, 3); return; end
n = size(xy, 1);
X = [xy(:, 1)'; xy(:, 1)'; nan(1, n)];
Y = [xy(:, 2)'; xy(:, 2)'; nan(1, n)];
Z = [zeros(1, n); h * ones(1, n); nan(1, n)];
p = [X(:) Y(:) Z(:)];
end
