function cfg = pandar40p_config(varargin)
% PANDAR40P_CONFIG  Settings of the Hesai Pandar40P sensor model (pandar40p_scan.m).
%
%   cfg = pandar40p_config                    factory-like settings
%   cfg = pandar40p_config('returnMode','dual', 'divH', 2e-3)
%
% "MANUAL" values are copied from the Pandar40P User Manual, 402-en-250410.
% "ASSUMPTION" values are NOT in the manual. Replace them with measurements from the
% real unit before treating the intensity or the point counts as predictions.

%% Settings you may change
cfg.returnMode   = 'strongest';   % 'strongest' | 'last' | 'dual' (last + strongest)          MANUAL 4.2.2
cfg.reflMapping  = 'linear';      % 'linear' (field = reflectivity %) | 'nonlinear'           MANUAL App. D
cfg.maxRange     = 80;            % [m] simulation limit (sensor: 200 m)
cfg.minRange     = 0.3;           % [m]                                                        MANUAL 1.4
cfg.scanStartAz  = 180;           % where a sweep starts [deg, 0 = front, +90 = left]          ASSUMPTION (driver setting)
cfg.sensorPos    = [1.2 0 0.40];  % [x fwd, y left] from the car pose point, z above ground    ASSUMPTION, set from CAD
cfg.seed         = 1;             % random seed (same seed = same noise, so runs repeat)
cfg.azFov        = [-180 180];    % [deg, 0 = front, +90 = left] only firings in this range return points.
                                  % The car's body is not modelled: narrow this to what your mount can see
                                  % (e.g. [-110 110] for a nose mount).

%% Channel table, ring 1 = top beam                                                            MANUAL App. A
cfg.elev = [15 11 8 5 3 2 5/3 4/3 1 2/3 1/3 0 -1/3 -2/3 -1 -4/3 -5/3 -2 -7/3 -8/3 ...
            -3 -10/3 -11/3 -4 -13/3 -14/3 -5 -16/3 -17/3 -6 -7 -8 -9 -10 -11 -12 -13 -14 -19 -25];
% horizontal angle offset of each channel [deg, Hesai sense: clockwise from above is positive]
cfg.azOffset = [repmat(-1.042, 1, 6), 3.125, -5.208, repmat([-1.042 3.125 -5.208], 1, 7), repmat(-1.042, 1, 11)];
% instrumented range [m]
cfg.instRange = [repmat(130, 1, 4), repmat(230, 1, 20), repmat(130, 1, 16)];
% ranging capability: reflectivity [fraction] at which the channel still ranges 200 m
cfg.capRefl  = [repmat(0.20, 1, 8), repmat(0.10, 1, 10), repmat(0.20, 1, 22)];
cfg.capRange = 200;
% optional angle correction file of the real unit (CSV: Laser id,Elevation,Azimuth)            MANUAL 3.1.4
cfg.angleFile = '';

%% Firing time of each channel relative to the end of its block [us]                           MANUAL App. B
cfg.fireOffset = [-42.22 -28.47 -16.04 -3.62 -45.49 -31.74 -47.46 -54.67 -20.62 -33.71 ...
                  -40.91 -8.19 -20.62 -27.16 -50.73 -8.19 -14.74 -36.98 -45.49 -52.70 ...
                  -23.89 -31.74 -38.95 -11.47 -18.65 -25.19 -48.76 -6.23 -12.77 -35.01 ...
                  -21.92 -9.50 -43.52 -29.77 -17.35 -4.92 -42.22 -28.47 -16.04 -3.62];
cfg.blockPeriod = 55.56e-6;       % [s] time-based trigger: 0.2 deg at 10 Hz                   MANUAL 4.2.2

%% Beam and echo model
cfg.divH        = 3.0e-3;         % [rad] horizontal beam width (1/e^2, full)                  ASSUMPTION
cfg.divV        = 1.5e-3;         % [rad] vertical beam width                                  ASSUMPTION
cfg.mergeGap    = 0.6;            % [m] echoes closer than this overlap into one pulse         ASSUMPTION
cfg.detectAt    = 0.6;            % 50 % detection at this fraction of the manual's capability  ASSUMPTION
cfg.detectWidth = 0.15;           % softness of the detection limit (log signal)               ASSUMPTION

%% Measurement errors
cfg.sigmaRange     = 0.01;        % [m] 1 sigma, 1..200 m (manual: accuracy +/-2 cm, read as 2 sigma)
cfg.sigmaRangeNear = 0.025;       % [m] 1 sigma, 0.3..1 m (manual: +/-5 cm)
cfg.rangeStep      = 0.004;       % [m] distance unit                                          MANUAL 3.1.2.1
cfg.sigmaRefl      = 0.03;        % relative noise of the reflectivity reading                 ASSUMPTION

%% Surface reflectivity at 905 nm [fraction]. ALL ASSUMPTIONS - measure your own cones.
cfg.refl.ground     = 0.15;       % asphalt
cfg.refl.blueBody   = 0.25;
cfg.refl.yellowBody = 0.60;
cfg.refl.orangeBody = 0.50;
cfg.refl.white      = 0.80;       % white stripe
cfg.refl.black      = 0.07;       % black stripe
cfg.refl.distractor = 0.35;       % spare-cone stack
cfg.refl.timing     = 0.45;       % timekeeping equipment
% stripe heights above ground [m], rows [from to]. ASSUMPTION - measure your own cones.
cfg.stripeSmall = [0.12 0.20];
cfg.stripeBig   = [0.17 0.24; 0.31 0.38];

%% Appendix D: reflectivity (%) for field values 0..254                                        MANUAL App. D
cfg.nonlinearTable = [ ...
    0 0.01 0.02 0.03 0.04 0.05 0.08 0.11 0.13 0.15 0.19 0.23 0.26 0.29 0.34 ...
    0.39 0.44 0.5 0.56 0.61 0.67 0.75 0.81 0.87 0.95 1.05 1.15 1.25 1.35 1.45 ...
    1.55 1.65 1.75 1.85 1.95 2.06 2.19 2.31 2.44 2.56 2.69 2.81 2.94 3.07 3.21 ...
    3.36 3.5 3.64 3.79 3.93 4.08 4.25 4.42 4.58 4.75 4.92 5.1 5.3 5.5 5.7 ...
    5.9 6.1 6.3 6.5 6.7 6.9 7.1 7.3 7.5 7.7 7.9 8.12 8.37 8.62 8.87 ...
    9.1 9.3 9.5 9.7 9.9 10.17 10.5 10.83 11.12 11.37 11.62 11.87 12.12 12.37 12.62 ...
    12.87 13.17 13.5 13.83 14.17 14.5 14.83 15.12 15.37 15.62 15.87 16.17 16.5 16.83 17.17 ...
    17.5 17.83 18.17 18.5 18.83 19.17 19.5 19.83 20.25 20.75 21.17 21.5 21.83 22.17 22.5 ...
    22.83 23.25 23.75 24.17 24.5 24.83 25.25 25.75 26.17 26.5 26.83 27.25 27.75 28.17 28.5 ...
    28.83 29.25 29.75 30.25 30.75 31.17 31.5 31.83 32.25 32.75 33.25 33.75 34.25 34.75 35.25 ...
    35.75 36.25 36.75 37.25 37.75 38.25 38.75 39.17 39.5 39.83 40.5 41.25 41.75 42.25 42.75 ...
    43.25 43.75 44.25 44.75 45.25 45.75 46.25 46.75 47.25 47.75 48.25 48.75 49.5 50.25 50.75 ...
    51.25 51.75 52.25 52.75 53.5 54.25 54.75 55.25 55.75 56.5 57.25 57.75 58.25 58.75 59.5 ...
    60.25 60.75 61.25 61.75 62.5 63.25 63.75 64.5 65.25 65.75 66.25 66.75 67.5 68.25 68.75 ...
    69.5 70.25 70.75 71.5 72.25 72.75 73.5 74.25 74.75 75.5 76.5 77.25 77.75 78.5 79.25 ...
    79.75 80.5 81.25 81.75 82.5 83.5 84.25 84.75 85.5 86.5 87.25 87.75 88.5 89.25 89.75 ...
    90.5 91.5 92.5 93.25 93.75 94.5 95.5 96.25 96.75 97.5 98.5 99.5 132 196 242];

%% Overrides given by the caller
assert(mod(numel(varargin), 2) == 0, 'pandar40p_config: give settings as name, value pairs');
for k = 1:2:numel(varargin)
    name = char(varargin{k});
    assert(isfield(cfg, name), 'pandar40p_config: unknown setting "%s"', name);
    cfg.(name) = varargin{k + 1};
end

if ~isempty(cfg.angleFile)
    T = readmatrix(cfg.angleFile, 'NumHeaderLines', 1);
    assert(isequal(size(T), [40 3]), 'pandar40p_config: the angle file must have 40 rows: id, elevation, azimuth');
    T = sortrows(T, 1);
    cfg.elev = T(:, 2)';  cfg.azOffset = T(:, 3)';
end
assert(any(strcmp(cfg.returnMode, {'strongest', 'last', 'dual'})), 'returnMode must be strongest, last or dual');
assert(any(strcmp(cfg.reflMapping, {'linear', 'nonlinear'})), 'reflMapping must be linear or nonlinear');
end
