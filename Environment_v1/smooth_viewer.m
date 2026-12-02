function out = smooth_viewer(action)
% SMOOTH_VIEWER  The smooth Camera view + point cloud view, drawn by a second MATLAB process.
%
% Figures drawn by the MATLAB that runs the simulation can only change between two simulation
% steps, and drawing them slows the simulation. With  smoothViewer = true  (sim_params.m) the two
% views are drawn by a separate process instead (smooth_view.py; a second MATLAB if there is no
% Python with OpenCV): it starts by itself when you press Run, stays open for the next runs, and
% animates at a steady frame rate. Close its window to end it. The two in-model figure blocks then
% stay closed.
%
%   smooth_viewer              open it now, by hand
%   smooth_viewer('enabled')   true if sim_params asks for it
%   smooth_viewer('ensure')    start it if it is not running, and wait until it is ready
%   smooth_viewer('serve')     (what the second MATLAB runs) follow run after run
%   smooth_viewer('folder')    folder through which the simulation hands over its scans
if nargin < 1, action = 'ensure'; end
out = [];
switch action
    case 'folder'
        out = getenv('SUFST_LIVE');
        if isempty(out), out = fullfile(tempdir, 'sufst_live'); end

    case 'enabled'
        out = evalin('base', 'exist(''smoothViewer'', ''var'')') == 1 && ...
              logical(evalin('base', 'smoothViewer'));

    case 'ensure'
        folder = smooth_viewer('folder');
        if ~exist(folder, 'dir'), mkdir(folder); end
        if alive(folder), return; end
        here = fileparts(mfilename('fullpath'));
        log  = fullfile(folder, 'viewer.log');
        py = viewerPython();
        if ~isempty(py)                                   % the light Python viewer (smooth_view.py)
            extra = getenv('SUFST_VIEWER_ARGS');          % for automatic tests
            cmd = sprintf('start "" /B "%s" "%s" "%s" --log "%s" %s', py, ...
                fullfile(here, 'smooth_view.py'), folder, log, extra);
            fprintf('smooth_viewer: opening the live view window...\n');
            limit = 20;
        else                                              % fall back to a second MATLAB
            cmd = sprintf('"%s" -nosplash -nodesktop -minimize -sd "%s" -logfile "%s" -r "smooth_viewer(''serve'')" &', ...
                fullfile(matlabroot, 'bin', 'matlab'), here, log);
            fprintf(['smooth_viewer: no Python with OpenCV and SciPy found (pip install opencv-python scipy ' ...
                'gives a smoother view).\n  Starting the viewer in a second MATLAB instead, about 30 s...\n']);
            limit = 120;
        end
        system(cmd);
        t = tic;
        while ~alive(folder) && toc(t) < limit
            pause(0.2);
        end
        if ~alive(folder)
            warning('smooth_viewer:notStarted', ['The viewer did not start; the run carries on. See %s, ' ...
                'or open a second MATLAB and type:  smooth_viewer(''serve'')'], log);
        end

    case 'serve'
        once = ~isempty(getenv('SUFST_VIEWER_ONCE'));      % for automatic tests
        last = 0;
        while true
            [open, last] = replay_run([], 'live', true, 'after', last);
            if ~open || once, break; end
        end
        if exist(fullfile(smooth_viewer('folder'), 'viewer.alive'), 'file')
            delete(fullfile(smooth_viewer('folder'), 'viewer.alive'));
        end
        exit;

    otherwise
        error('smooth_viewer: unknown action "%s"', action);
end
end

function py = viewerPython()
% a python.exe that can run smooth_view.py: SUFST_PYTHON, else MATLAB's pyenv; '' if neither can
py = '';
candidates = {getenv('SUFST_PYTHON')};
try
    pe = pyenv;
    candidates{end + 1} = char(pe.Executable);
catch
end
for k = 1:numel(candidates)
    c = strrep(candidates{k}, 'pythonw.exe', 'python.exe');
    if isempty(c) || ~isfile(c), continue; end
    status = system(sprintf('"%s" -c "import cv2, scipy, numpy"', c));
    if status == 0
        py = c;
        w = fullfile(fileparts(c), 'pythonw.exe');       % no console window
        if isfile(w), py = w; end
        return;
    end
end
end

function yes = alive(folder)
% the viewer rewrites this file about once a second while it runs
d = dir(fullfile(folder, 'viewer.alive'));
yes = ~isempty(d) && (now - d(1).datenum) * 86400 < 5; %#ok<TNOW1>
end
