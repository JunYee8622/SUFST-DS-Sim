%% 
%% sim_params.m - master parameter file (runs at project startup)
% Loads all simulation parameters, the chosen track and bus definitions
% into the base workspace for the Simulink model.

%% ===== 0. Simulation =====
P.dt   = 0.05;          % simulation step [s]
% P.tEnd (stop time) is set further down, from the track length and testDrive.speed

% Smooth Camera view + point cloud view, drawn by a second MATLAB that starts by itself
% (smooth_viewer.m). false = the two figures inside this MATLAB, updated once per scan.
smoothViewer = true;

%% ===== 1. Environment =====
% Track (change the name to switch event):
% 'acceleration' | 'skidpad' | 'autocross_01' | 'autocross_02' |
% 'autocross_03' | 'trackdrive_01'
P.trackName = 'autocross_02';
P.trackDir  = fullfile(currentProject().RootFolder, 'tracks');

T = readtable(fullfile(P.trackDir, [P.trackName '.csv']), 'TextType', 'string');
trackMeta = load(fullfile(P.trackDir, [P.trackName '_meta.mat']));

% Everything physically on track (what the LiDAR will see)
objects = [T.x, T.y];
objType = T.type;

% Track cones only (ground truth for perception - excludes distractors)
isCone   = ismember(objType, ["blue", "yellow", "orange_small", "orange_big"]);
cones    = objects(isCone, :);
coneType = objType(isCone);

% Object shapes for the LiDAR model: [rBottom rTop height] in metres.
% Cone bodies modelled as truncated cones (DS Table 1: small cone base
% 228 x 228 mm, 325 mm tall; big cone 285 x 285 mm, 505 mm tall).
% Body radii are approximate - the square base plate is ignored.
geom.blue             = [0.105 0.020 0.325];
geom.yellow           = [0.105 0.020 0.325];
geom.orange_small     = [0.105 0.020 0.325];
geom.orange_big       = [0.130 0.025 0.505];
geom.distractor_stack = [0.105 0.030 0.600];   % stack of spare cones (approximate)
geom.timekeeping      = [0.150 0.150 1.200];   % timekeeping equipment (approximate)
objGeom = zeros(size(objects, 1), 3);
for k = 1:size(objects, 1)
    objGeom(k, :) = geom.(char(objType(k)));
end

% LiDAR: Hesai Pandar40P (design elevations, datasheet Appendix I)
lidarCfg.elev = [15 11 8 5 3 2 5/3 4/3 1 2/3 1/3 0 -1/3 -2/3 -1 -4/3 -5/3 -2 -7/3 -8/3 ...
                 -3 -10/3 -11/3 -4 -13/3 -14/3 -5 -16/3 -17/3 -6 -7 -8 -9 -10 -11 -12 -13 -14 -19 -25];
lidarCfg.az       = -180 : 0.2 : 180 - 0.2;  % 0.2 deg at 10 Hz -> 1800 steps
lidarCfg.Ts       = 0.1;                     % scan period [s] (10 Hz)
lidarCfg.range    = 80;                      % sim range limit [m] (sensor: 200 m)
lidarCfg.minRange = 0.3;                     % [m] (datasheet)
lidarCfg.noiseStd = 0.02;                    % range noise [m] (datasheet: +/-2 cm)
lidarCfg.mount    = [1.0 0 0.9];             % PLACEHOLDER [x fwd, y left, z up] in car frame [m]
                                             % (only used by lidar_raycast / view_lidar_scan, NOT by the Simulink model)

% Simulation 3D Lidar block (Unreal) in the Environment subsystem:
% attached to the car's "Front bumper" mount point (block setting), plus an extra offset.
lidarCfg.mountOffset = [0 0 0.10];           % extra [x fwd, y left, z up] from that point [m] - PLACEHOLDER, set from the CAD
                                             % The bumper point is ~0.30 m above the ground and lies INSIDE the car mesh's
                                             % collision shape: keep z >= 0.05 or every beam hits the car itself.
                                             % Sensor height above ground = 0.30 + z.
lidarCfg.rangeRes    = 0.004;                % [m] (datasheet: 4 mm step)

% Spinning-sweep physics (LiDAR Post-Processing block). A real LiDAR measures each
% azimuth at a different time within the 0.1 s sweep while the car moves, so the
% cloud is smeared at speed (1.5 m at 15 m/s). The Unreal block gives a snapshot;
% the post-processing re-creates the smear from the car's speed and yaw rate.
lidarCfg.motionDistortion = 1;               % 1 = on, 0 = off (clean snapshot)
lidarCfg.scanStartAz = 180;                  % where each sweep starts [deg, 0 = front, +90 = left]. ASSUMPTION - set
                                             % from the Hesai driver config (0 puts the tear in front of the car)
lidarCfg.spinDir     = -1;                   % -1 = clockwise seen from above (Hesai), +1 = anticlockwise
lidarCfg.refToSensor = [1.2 0];              % sensor position in the car frame, from the pose reference point [m]
lidarCfg.poseLagScans = 1;              % MEASURED: Unreal delivers each LiDAR scan 1 scan period (0.1 s) after the
                                             % pose it was taken at. The blocks use the pose from that many scans ago.

% Which LiDAR makes the cloud that perception gets:
%   'pandar40p'  physics model of the real sensor (pandar40p_scan.m): beam width,
%                reflectivity and detection limit, firing times, return modes
%   'unreal'     the Simulation 3D Lidar block's ideal beams + post-processing
lidarCfg.model = 'pandar40p';
% Its settings. More (beam width, cone reflectivity, stripes, noise) in pandar40p_config.m;
% add them here as name, value pairs to change them.
lidarCfg.pandar = pandar40p_config( ...
    'returnMode',  'strongest', ...          % 'strongest' | 'last' | 'dual'
    'reflMapping', 'linear', ...             % 'linear' | 'nonlinear' (as set on the real unit)
    'maxRange',    lidarCfg.range, ...
    'minRange',    lidarCfg.minRange, ...
    'scanStartAz', lidarCfg.scanStartAz, ...
    'azFov',       [-180 180], ...           % directions that return points; the car body is not modelled
    'sensorPos',   [lidarCfg.refToSensor, 0.30 + lidarCfg.mountOffset(3)]);
P.lidar = lidarCfg;                          % same values, for reference

% Start pose, taken from the track
P.pose0 = struct('x',    trackMeta.startPose(1), ...
                 'y',    trackMeta.startPose(2), ...
                 'z',    0, ...
                 'roll', 0, ...
                 'pitch',0, ...
                 'yaw',  trackMeta.startPose(3));

% Bus: VehiclePose (the Environment's input)
names = {'x', 'y', 'z', 'roll', 'pitch', 'yaw'};
elems = Simulink.BusElement.empty;
for i = 1:numel(names)
    elems(i) = Simulink.BusElement;
    elems(i).Name = names{i};
end
VehiclePose = Simulink.Bus;
VehiclePose.Elements = elems;

% Test driver: TEMPORARY stand-in for Vehicle dynamics. Moves the car
% along the true centreline at constant speed, for testing the Environment.
testDrive.centre = trackMeta.centre;
testDrive.ds     = 0.25;      % centre path spacing [m] (from generate_fs_tracks)
testDrive.speed  = 5;         % [m/s]
testDrive.closed = double(any(strcmp(trackMeta.event, {'autocross', 'trackdrive'})));

% Stop time: long enough to drive the whole event once at testDrive.speed
% (closed tracks: nLaps laps). The model uses it if its Stop time is set to P.tEnd
% (Model Settings > Solver > Stop time). Lower it for a quicker test.
pathLen = sum(vecnorm(diff(testDrive.centre), 2, 2));
if testDrive.closed, pathLen = pathLen * trackMeta.nLaps; end
P.tEnd = ceil(pathLen / testDrive.speed);

clear T names elems i k isCone geom pathLen   % tidy up temporary variables

fprintf('sim_params: track "%s" loaded (%d cones, %d other objects), stop time %d s at %g m/s\n', ...
    P.trackName, size(cones, 1), size(objects, 1) - size(cones, 1), P.tEnd, testDrive.speed);

%% ===== 2. Perception =====          (later)

%% ===== 3. State estimation / SLAM =====  (later)

%% ===== 4. Planning & Control =====  (later)

%% ===== 5. Vehicle dynamics =====    (later - from VD group)

%% ===== 6. Evaluation =====
% Scoring of the perception output is done by the Perception Score block (PerceptionScore.m);
% its settings are block parameters. perception/evaluate.py grades the same way offline.
% Both must use the same rules (30 m range, 3 hits, 0.25 m hit radius, 0.5 m gate);
% perception/test_scoring_rules.py fails if they drift apart.
