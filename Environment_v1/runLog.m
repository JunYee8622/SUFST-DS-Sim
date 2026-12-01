function out = runLog(action, arg)
% RUNLOG  Keeps the data of every scan of a run, so replay_run.m can play it back smoothly.
%
%   runLog('reset')            start a new run
%   runLog('header', h)        data that does not change during a run (true cones, ...)
%   runLog('add', scanStruct)  one scan (called by the Perception Score block)
%   d = runLog('get')          d.header, d.scans (cell array)
persistent L H started
if isempty(started), L = {}; H = struct(); started = true; end   % not isempty(L): an empty list is normal
out = [];
switch action
    case 'reset',  L = {};  H = struct();
    case 'header', H = arg;
    case 'add',    L{end + 1} = arg;
    case 'get',    out = struct('header', H, 'scans', {L});
end
end
