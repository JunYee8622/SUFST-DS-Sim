classdef PerceptionPython < matlab.System
    % PERCEPTIONPYTHON  Simulink block that runs the perception team's Python file.
    %
    % Once per LiDAR scan the block calls   detect(points, intensity, ring, timestamp, ego)
    % in the chosen .py file and turns the result into outputs:
    %
    %   nCones   number of cones detected
    %   nLeft    ... of which on the left  (class 0, blue)
    %   nRight   ... of which on the right (class 1, yellow)
    %   nOther   ... anything else (orange, unknown)
    %   cones    [MaxCones x 4] rows [x y z class] in the SENSOR frame
    %            (x forward, y left, z up); unused rows are NaN
    %
    % See perception/perception.py for the exact input/return format. The
    % .py file is re-imported at every simulation start, so edit, save, press
    % Run - no need to restart MATLAB.
    %
    % Needs a Python install that MATLAB can see (pyenv) with numpy.
    % Runs in Interpreted execution mode (no code generation).

    properties (Nontunable)
        PythonFile   = 'perception/perception.py'  % path to the .py file
        PythonExecutable = ''                      % python.exe to use (3.9-3.12 with numpy); empty = SUFST_PYTHON or MATLAB's pyenv
        FunctionName = 'detect'                    % function the block calls
        MaxCones     = 150                         % size of the cones output
        Ts           = 0.1                         % scan period [s]
    end

    properties (Access = private)
        Fcn       % python function handle
        NArgs     % how many arguments the python function takes (1..5)
        DumpLeft = 0   % scans still to save (from the SUFST_DUMP_SCANS environment variable)
        Seen = 0       % scans seen so far
    end

    methods (Access = protected)
        %% ---------------------------------------------------------- setup
        function setupImpl(obj)
            % Optional: save real scans for offline testing. In the Command Window, before
            % running:  setenv('SUFST_DUMP_SCANS', '6')  -> every 5th scan is saved to
            % results/scan_dump/scan_NNN.mat (6 files). Unset it (setenv(..., '0')) to stop.
            n = str2double(getenv('SUFST_DUMP_SCANS'));
            if isnan(n), n = 0; end
            trigger = fullfile(fileparts(mfilename('fullpath')), 'results', 'DUMP_SCANS');
            if n == 0 && isfile(trigger)          % or: an empty file results/DUMP_SCANS = save 6 scans, once
                n = 6;
                delete(trigger);
            end
            obj.DumpLeft = n;  obj.Seen = 0;
            file = PerceptionPython.resolveFile(obj.PythonFile);
            [folder, modName] = fileparts(file);

            pe = pyenv;
            % Which Python? The block setting, else the SUFST_PYTHON environment variable,
            % else whatever MATLAB's pyenv already points at.
            wanted = char(obj.PythonExecutable);
            if isempty(wanted), wanted = getenv('SUFST_PYTHON'); end
            if pe.Status == "NotLoaded"
                % numpy's Intel OpenMP/MKL (libiomp5md.dll, e.g. from ArcGIS
                % Pro's Python) clashes with MATLAB's own copy and abort()s
                % MATLAB inside dgemm. Allow both runtimes to coexist. Must be
                % set BEFORE Python is first loaded in this MATLAB session.
                setenv('KMP_DUPLICATE_LIB_OK', 'TRUE');
                if ~isempty(wanted)
                    if ~isfile(wanted)
                        error('PerceptionPython:noPython', ...
                            'Python executable not found: %s (PythonExecutable setting or SUFST_PYTHON)', wanted);
                    end
                    % allowed because Python is not loaded yet
                    pe = pyenv('Version', wanted);
                end
                % MATLAB can only pass arrays to Python 3.9-3.12 (libmwbuffer).
                v = sscanf(char(pe.Version), '%d.%d');
                if numel(v) < 2 || v(1) ~= 3 || v(2) < 9 || v(2) > 12
                    error('PerceptionPython:pythonVersion', ...
                        ['MATLAB is using Python "%s" (%s), which cannot exchange ' ...
                         'arrays with MATLAB. Use Python 3.9-3.12 with numpy: set the block''s ' ...
                         'PythonExecutable, or the SUFST_PYTHON environment variable, or run ' ...
                         'pyenv(''Version'', ''<path to python.exe>'') and restart MATLAB.'], ...
                        char(pe.Version), char(pe.Executable));
                end
            else
                if ~strcmp(getenv('KMP_DUPLICATE_LIB_OK'), 'TRUE')
                    warning('PerceptionPython:pythonAlreadyLoaded', ...
                        ['Python was loaded before KMP_DUPLICATE_LIB_OK was set; ' ...
                         'MATLAB may crash in numpy. Restart MATLAB and run again.']);
                end
                if ~isempty(wanted) && ~strcmpi(wanted, char(pe.Executable))
                    warning('PerceptionPython:pythonAlreadyLoaded', ...
                        'Python is already loaded from %s; ignoring %s. Restart MATLAB to switch.', ...
                        char(pe.Executable), wanted);
                end
            end
            if pe.Status == "NotLoaded"
                fprintf('PerceptionPython: starting Python %s (%s)\n', ...
                    pe.Version, pe.Executable);
            end
            if count(py.sys.path, folder) == 0
                insert(py.sys.path, int32(0), folder);   % for the file's own imports
            end
            % Load the file by its exact path (fresh every run, so edits are
            % picked up). import_module(modName) can instead return a stale or
            % shadowing module of the same name (e.g. the "perception" folder
            % seen as a namespace package) that has no detect().
            py.importlib.invalidate_caches();
            spec = py.importlib.util.spec_from_file_location(modName, file);
            mod  = py.importlib.util.module_from_spec(spec);
            spec.loader.exec_module(mod);
            if ~logical(py.hasattr(mod, obj.FunctionName))
                error('PerceptionPython:noFunction', ...
                    'Function "%s" not found in %s', obj.FunctionName, file);
            end
            obj.Fcn = py.getattr(mod, obj.FunctionName);

            nParams = double(py.len(py.inspect.signature(obj.Fcn).parameters));
            obj.NArgs = min(max(nParams, 1), 5);
            fprintf('PerceptionPython: %s.%s loaded (%d argument(s))\n', ...
                modName, obj.FunctionName, obj.NArgs);
        end

        %% ----------------------------------------------------------- step
        function [nCones, nLeft, nRight, nOther, cones] = stepImpl(obj, ptCloud, refl, pointTime, ego)
            perfTimer('start', 'python');                    % run-time report, see perfTimer.m
            [nRows, nCols, ~] = size(ptCloud);
            xyz = reshape(ptCloud, nRows * nCols, 3);
            ok  = all(isfinite(xyz), 2) & any(xyz ~= 0, 2);   % drop "no return"

            obj.Seen = obj.Seen + 1;
            if obj.DumpLeft > 0 && mod(obj.Seen, 5) == 0     % save this scan (see setupImpl)
                obj.DumpLeft = obj.DumpLeft - 1;
                dumpDir = fullfile(fileparts(mfilename('fullpath')), 'results', 'scan_dump');
                if ~exist(dumpDir, 'dir'), mkdir(dumpDir); end
                reflAll = reshape(refl, [], 1);   timeAll = reshape(pointTime, [], 1);
                dumpXYZ = xyz(ok, :);  dumpRefl = reflAll(ok);  dumpT = timeAll(ok);  dumpEgo = double(ego(:)); %#ok<NASGU>
                save(fullfile(dumpDir, sprintf('scan_%03d.mat', obj.Seen)), ...
                    'dumpXYZ', 'dumpRefl', 'dumpT', 'dumpEgo', '-v7');
            end

            pts = single(xyz(ok, :)');                       % 3 x n  (= n x 3 row-major)
            args = {PerceptionPython.toNumpy(pts, 'float32', [nnz(ok) 3])};
            if obj.NArgs >= 2
                inten = single(reshape(refl, nRows * nCols, 1));
                args{2} = PerceptionPython.toNumpy(inten(ok), 'float32', nnz(ok));
            end
            if obj.NArgs >= 3
                ringAll = repmat(int32(0:nRows-1)', 1, nCols);   % row index = channel
                ringAll = reshape(ringAll, nRows * nCols, 1);
                args{3} = PerceptionPython.toNumpy(ringAll(ok), 'int32', nnz(ok));
            end
            if obj.NArgs >= 4
                tAll = single(reshape(pointTime, nRows * nCols, 1));
                args{4} = PerceptionPython.toNumpy(tAll(ok), 'float32', nnz(ok));
            end
            if obj.NArgs >= 5
                args{5} = PerceptionPython.toNumpy(double(ego(:)), 'float64', 3);
            end

            perfTimer('start', 'detect');
            res = obj.Fcn(args{:});
            perfTimer('stop', 'detect');

            if isa(res, 'py.NoneType')                        % detect() returned None
                det = zeros(0, 4);
            else
                det = double(py.numpy.asarray(res, pyargs('dtype', 'float64')));
            end
            if isempty(det)
                det = zeros(0, 4);
            elseif isvector(det)
                det = reshape(det, 1, []);
            end
            if size(det, 2) == 3                              % no class given: use the side
                det(:, 4) = double(det(:, 2) < 0);            % y > 0 -> 0 (left), y < 0 -> 1 (right)
            elseif size(det, 2) < 3
                error('PerceptionPython:badOutput', ...
                    'detect() must return rows of [x y z] or [x y z class]');
            end
            det = det(:, 1:4);

            n = size(det, 1);
            nCones = double(n);
            nLeft  = double(nnz(det(:, 4) == 0));
            nRight = double(nnz(det(:, 4) == 1));
            nOther = nCones - nLeft - nRight;

            cones = nan(obj.MaxCones, 4);
            m = min(n, obj.MaxCones);
            cones(1:m, :) = det(1:m, :);
            perfTimer('stop', 'python');
        end

        function releaseImpl(obj)
            obj.Fcn = [];
        end

        %% ------------------------------------------------- port / sizes
        function num = getNumInputsImpl(~),  num = 4; end
        function num = getNumOutputsImpl(~), num = 5; end

        function [n1, n2, n3, n4, n5] = getOutputNamesImpl(~)
            n1 = 'nCones'; n2 = 'nLeft'; n3 = 'nRight'; n4 = 'nOther'; n5 = 'cones';
        end
        function [n1, n2, n3, n4] = getInputNamesImpl(~)
            n1 = 'ptCloud'; n2 = 'reflectivity'; n3 = 'pointTime'; n4 = 'ego';
        end

        function [s1, s2, s3, s4, s5] = getOutputSizeImpl(obj)
            s1 = [1 1]; s2 = [1 1]; s3 = [1 1]; s4 = [1 1];
            s5 = [obj.MaxCones 4];
        end
        function [t1, t2, t3, t4, t5] = getOutputDataTypeImpl(~)
            t1 = 'double'; t2 = 'double'; t3 = 'double'; t4 = 'double'; t5 = 'double';
        end
        function [c1, c2, c3, c4, c5] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false; c5 = false;
        end
        function [f1, f2, f3, f4, f5] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true; f5 = true;
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts);
        end

        function flag = supportsMultipleInstanceImpl(~)
            flag = false;                   % one Python session, one detector
        end
    end

    methods (Static, Access = private)
        function file = resolveFile(name)
            % Absolute path, else relative to the current folder, else to the project root
            name = char(name);
            cands = {name, fullfile(pwd, name)};
            try, cands{end+1} = fullfile(currentProject().RootFolder, name); catch, end
            file = '';
            for k = 1:numel(cands)
                if isfile(cands{k})
                    [~, info] = fileattrib(cands{k});     % full path
                    file = info.Name;
                    return;
                end
            end
            error('PerceptionPython:noFile', 'Python file not found: %s', name);
        end

        function arr = toNumpy(x, dtype, shape)
            % MATLAB array -> numpy array (shape given in row-major order)
            buf = py.bytes(typecast(x(:), 'uint8'));
            arr = py.numpy.frombuffer(buf, pyargs('dtype', dtype));
            arr = arr.reshape(py.tuple(num2cell(int32(shape))));
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('PerceptionPython', ...
                'Title', 'Perception (Python)', ...
                'Text', ['Runs detect(points, intensity, ring, timestamp, ego) from your .py file on every ' ...
                         'LiDAR scan. Path is relative to the project folder, or absolute.']);
        end
    end
end
