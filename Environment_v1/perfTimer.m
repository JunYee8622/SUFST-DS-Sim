function perfTimer(action, name)
% PERFTIMER  Tiny stopwatch the blocks use to report where the time goes in a run.
%
%   perfTimer('reset')          forget everything (called when a run starts)
%   perfTimer('start', name)    start timing the part called name
%   perfTimer('stop',  name)    stop it and add the time to its total
%   perfTimer('tick',  'scan')  call once per scan: times the whole scan, from one call to the next
%   perfTimer('report')         print the table (called when a run ends)
%
% The 'scan' time is everything: the Unreal LiDAR, Simulink itself and all our blocks.
% The other rows are only our own MATLAB blocks. What is left over, "Unreal + Simulink",
% is the time spent outside our blocks.
persistent S
if isempty(S), S = struct(); end

switch action
    case 'reset'
        S = struct();

    case 'start'
        S = ensure(S, name);
        S.(name).t = tic;

    case 'stop'
        S = ensure(S, name);
        if ~isempty(S.(name).t)
            S = addSample(S, name, toc(S.(name).t));
            S.(name).t = [];
        end

    case 'tick'
        S = ensure(S, name);
        if ~isempty(S.(name).t)
            S = addSample(S, name, toc(S.(name).t));
        end
        S.(name).t = tic;

    case 'report'
        report(S);
end
end

function S = addSample(S, name, dt)
% The first sample of each part includes one-off start-up cost (first figure draw,
% Python warm-up), so it is kept out of the averages.
if S.(name).first < 0
    S.(name).first = dt;
else
    S.(name).acc = S.(name).acc + dt;
    S.(name).n   = S.(name).n + 1;
end
end

function S = ensure(S, name)
if ~isfield(S, name)
    S.(name) = struct('t', [], 'acc', 0, 'n', 0, 'first', -1);
end
end

function report(S)
labels = {'post',      'LiDAR post-processing'
          'python',    'Perception (Python) block, in total'
          'detect',    '   ... of which the detect() call'
          'score',     'Perception Score'
          'lidarview', 'LiDAR view (figure)'
          'camview',   'Camera view / detection view (figure)'};
if ~isfield(S, 'scan') || S.scan.n < 2
    return;
end
perScan = 1e3 * S.scan.acc / S.scan.n;          % ms of wall time per scan
fprintf('\n===== Where the time goes (average per scan, %d scans; the first, with start-up, left out) =====\n', S.scan.n);
fprintf('  %-42s %8.1f ms   (the simulation advances 100 ms per scan)\n', 'WHOLE SCAN, wall clock', perScan);
ours = 0;
for k = 1:size(labels, 1)
    f = labels{k, 1};
    if ~isfield(S, f) || S.(f).n == 0, continue; end
    ms = 1e3 * S.(f).acc / S.(f).n;
    fprintf('  %-42s %8.1f ms   %3.0f %% of the scan\n', labels{k, 2}, ms, 100 * ms / perScan);
    if ~strcmp(f, 'detect'), ours = ours + ms; end   % detect() is already inside python
end
fprintf('  %-42s %8.1f ms   %3.0f %% of the scan\n', 'Unreal + Simulink (everything else)', ...
    max(perScan - ours, 0), 100 * max(perScan - ours, 0) / perScan);
fprintf('  Speed: %.2f x real time (1 = as fast as the real car, 0.1 = ten times slower)\n\n', 100 / perScan);
end
