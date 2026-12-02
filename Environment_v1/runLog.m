function out = runLog(action, arg)
% RUNLOG  Keeps the data of every scan of a run, so replay_run.m can play it back smoothly.
%
%   runLog('reset')            start a new run
%   runLog('header', h)        data that does not change during a run (true cones, ...)
%   runLog('add', scanStruct)  one scan (called by the Perception Score block)
%   runLog('done')             the run has ended
%   d = runLog('get')          d.header, d.scans (cell array)
%
% Besides keeping everything in memory, each scan is also written to a temporary folder
% (<tempdir>/sufst_live, outside OneDrive) so that a second MATLAB window running
% replay_run([], 'live', true) can follow the run while it is going. If writing there ever
% fails, streaming is switched off and the run carries on.
persistent L H started liveDir streamOK
if isempty(started)                  % not isempty(L): an empty list is normal
    L = {};  H = struct();  started = true;  streamOK = true;
    liveDir = smooth_viewer('folder');
end
out = [];
switch action
    case 'reset'
        L = {};  H = struct();  streamOK = true;
        if streamOK
            try
                if ~exist(liveDir, 'dir'), mkdir(liveDir); end
                delete(fullfile(liveDir, '*.mat'));
            catch, streamOK = false;
            end
        end
    case 'header'
        H = arg;  H.runId = now;
        if streamOK
            try save(fullfile(liveDir, 'header.mat'), 'H', '-v6'); catch, streamOK = false; end
        end
    case 'add'
        L{end + 1} = arg;
        if streamOK
            try                      % write under a temporary name, then rename: the reader never sees half a file
                s = arg; %#ok<NASGU>
                tmp = fullfile(liveDir, 'tmp.mat');
                save(tmp, 's', '-v6');
                movefile(tmp, fullfile(liveDir, sprintf('scan_%05d.mat', numel(L))), 'f');
            catch, streamOK = false;
            end
        end
    case 'done'
        if streamOK
            try d = 1; save(fullfile(liveDir, 'done.mat'), 'd', '-v6'); catch, end %#ok<NASGU>
        end
    case 'get'
        out = struct('header', H, 'scans', {L});
end
end
