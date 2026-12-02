# SUFST Driverless Simulation – Work Summary

As of 1 Dec 2026 · Satay (Simulation & Validation)

## Purpose

The simulation & validation sub-team is building a simulator that lets the perception team test their LiDAR cone detection before the car runs, and scores how well it works.

- **Competition target:** FSG 2027 Driverless Cup (FSUK as a possible fallback).
- **Sensor:** the car uses one Hesai Pandar40P LiDAR and no camera, so perception is LiDAR-only.
- **What the simulator gives perception:** a Pandar40P-like point cloud (with per-point timestamps and the car's velocity), a live 3D view of the track for humans to watch, and a score for their detections (e.g. 30/45 cones found, precision, recall, position error).
- **How perception plugs in:** they write one Python function, `detect()`, in a single `.py` file. The simulator calls it once per LiDAR scan and scores what it returns. The Simulink model itself does not need to change when the algorithm does.
- **Other users later:** localisation, planning and control can drive the car in the same sim once the perception loop is working.

## Architecture

The simulator runs in MATLAB + Simulink with Unreal Engine 5. Perception's code runs **inside** the Simulink model through a Python block. There is no ROS 2 in the loop yet (see [Planned: ROS 2](#planned-ros-2-interface)).

```mermaid
flowchart LR
    subgraph SCENE["Scene and motion (Simulink + Unreal)"]
        CSV["Track CSV<br/>x, y, type"] --> UE["Unreal scene<br/>ground plate + one cone per CSV row"]
        CSV --> DRIVE["Test driver<br/>car follows centreline"]
        DRIVE --> VEH["Simulation 3D Vehicle"]
        UE --> LIDAR["Simulation 3D Lidar<br/>40 x 1800 beams"]
        VEH --> LIDAR
    end
    subgraph SENSOR["Sensor model"]
        POST["LiDAR Post-Processing<br/>40 rings, sweep distortion,<br/>noise, range limits"]
    end
    subgraph TEST["Perception and scoring"]
        PERC["Perception (Python) block<br/>calls detect() in the team's .py file"]
        SCORE["Perception Score block<br/>match vs truth"]
        VIEW["Detection view (Camera View 3D)<br/>LiDAR view (Point Cloud Viewer)"]
        REP["Report<br/>TP, FP, FN, precision, recall"]
    end
    LIDAR --> POST
    VEH -- "pose" --> POST
    POST -- "cloud, intensity, point time, ego velocity" --> PERC
    PERC -- "cones [x y z class]" --> SCORE
    PERC --> VIEW
    POST -- "undistorted cloud" --> SCORE
    CSV -- "ground truth" --> SCORE
    SCORE --> REP
    style PERC stroke:#2b6fd6,stroke-width:2px
```

One track CSV feeds the scene, the driving path and the ground truth. `LidarPostProcess` also passes the undistorted cloud to the scorer, which uses it only to decide which cones the LiDAR could really see.

The same `detect()` function can also be graded **offline without MATLAB** by `perception/evaluate.py`, which builds its own simplified scans of the same tracks.

## What is in the repo

Main project: `Environment_v1/` (open `Driverless_Simulink.prj`; `sim_params.m` runs at startup).

| Part | File | State |
| --- | --- | --- |
| Top model: scene, vehicle, LiDAR, post-processing, Python perception, score and viewers | `Models/fs_driverless_top_R2026a.slx` (older copy: `fs_driverless_top.slx`) | Blocks wired up in the model; the README's authors have not recorded a clean end-to-end run yet |
| Master parameters: track choice, cone geometry, LiDAR settings, scoring settings | `sim_params.m` | Runs at project start |
| Track library: acceleration, skidpad, 3 autocross, 1 trackdrive, with distractors | `generate_fs_tracks.m` → `tracks/*.csv` + `*_meta.mat` | Written; rule dimensions marked CHECK still to verify |
| Track check against FS rules (spacing, width, big orange) | `check_track.m` | Helper |
| Cones in Unreal | Init script of the Simulation 3D Actor in the `Environment` subsystem | Reads the track CSV when the simulation starts, adds a ground plate and one cone actor per row (Y is flipped for Unreal) |
| LiDAR post-processing: 40-ring selection, sweep motion distortion, range limits, noise, per-point time, ego velocity | `LidarPostProcess.m` (System block) | Written and wired |
| Python perception block | `PerceptionPython.m` (System block) | Written and wired; needs MATLAB's Python (3.9–3.12 with numpy) |
| Baseline detector (ground removal + clustering, numpy only) | `perception/perception.py` | Working example for perception to replace |
| Live scoring (the only MATLAB scorer) | `PerceptionScore.m` (System block, in the model) | Wired; scores each scan against the pose it was taken at (pose lag); saves every run's report to `results/` |
| Live viewers: LiDAR view (top-down) and Detection view (score) | `PointCloudViewer.m`, `CameraViewer3D.m` | Wired and run |
| Smooth live view | `smooth_view.py`, `smooth_viewer.m` | Tested with the full model from a batch run; not yet watched in a normal MATLAB session |
| Smooth replay and video of a finished run | `replay_run.m`, `runLog.m` (recorder) | Tested headless on the full model; not yet watched in a normal MATLAB session |
| Run-time report ("Where the time goes") and scan capture | `perfTimer.m`, `PerceptionPython.m` | Prints at the end of every run |
| Offline grader (no MATLAB) | `perception/evaluate.py` | Working; simplified sensor model (see limits below) |
| Standalone ray-cast LiDAR and viewers (no Unreal) | `lidar_raycast.m`, `view_lidar_scan.m`, `live_scan_view.m` | Used for quick checks |
| Rule check: fails if the MATLAB scorer, the model and `evaluate.py` use different scoring rules or pose lag | `perception/test_scoring_rules.py` | Runs without MATLAB: `python test_scoring_rules.py` |
| Dashboard installer | `add_perception_dashboard.m` | Adds the score and viewer blocks to a model (already applied to the current model) |

Older prototypes sit beside the main project and are not part of the current design: `Perception Simulator/` (earlier model plus `track_to_path.m`) and `Autocross & Skidpad Simulation/`.

## How perception uses it

1. Open the project in MATLAB, pick a track and speed in `sim_params.m` (`P.trackName`, `testDrive.speed`), save, and run `sim_params` in the Command Window. It only runs by itself when the project opens, so after an edit it must be run again, or the model keeps using the previous track. It also sets `P.tEnd`, the time to drive the whole event once; the model's Stop time must be set to `P.tEnd` (Model Settings > Solver) for that to be used, otherwise it stays at the fixed 30 s.
2. Edit `Environment_v1/perception/perception.py` (or point the Perception (Python) block at another file). Keep this signature:

   ```python
   detect(points, intensity, ring, timestamp, ego)
   # points    (N,3) float32  x forward, y left, z up [m], sensor frame
   # intensity (N,)  float32  reflectivity, 0..255 (% with linear mapping); 0..1 with the 'unreal' model and in evaluate.py
   # ring      (N,)  int32    channel 0..39 (0 = top beam, +15 deg)
   # timestamp (N,)  float32  time of each point within the 0.1 s sweep [s]
   # ego       (3,)  float64  [vx, vy, yaw rate] of the car during the sweep
   # returns rows [x, y, z, cls] in the sensor frame; cls 0 left, 1 right, 2 orange, 3 unknown
   ```

   Declaring fewer arguments is fine. The clouds are **not** de-skewed, like the real Hesai driver; `perception.py` shows how to use `timestamp` and `ego`.
3. The first time, tell MATLAB which Python to use (3.9–3.12 with numpy): set the Perception (Python) block's `PythonExecutable`, or the `SUFST_PYTHON` environment variable, or run `pyenv('Version', '<path to python.exe>')` before starting a simulation. Then press Run in Simulink. The file is re-imported at every simulation start, so there is no need to restart MATLAB.
4. Read the score in the live viewer and in `perceptionScoreReport` in the workspace when the run ends. The same report is saved to `Environment_v1/results/score_<track>_<speed>mps_<time>.mat`.

To check an algorithm without MATLAB:

```
cd Environment_v1/perception
python evaluate.py                          # grade perception.py on every track
python evaluate.py --file my_algorithm.py   # grade another file
python evaluate.py --tracks skidpad -v      # one track, one line per scan
```

Pass marks are the `LIMITS` at the top of `evaluate.py`: recall ≥ 90 %, precision ≥ 90 %, mean position error ≤ 0.15 m, 95th-percentile run time ≤ 0.1 s (10 scans per second). These are starting values; agree them with the perception lead. Exit code 0 means pass, so it also works in CI.

## Pandar40P sensor model

Two sensor models can feed perception, chosen by `lidarCfg.model` in `sim_params.m`:

- **`'pandar40p'` (default)**: `pandar40p_scan.m`, a physics model written from the Pandar40P user manual (402-en-250410). It builds the cloud from the car pose and the track objects. Unreal still draws the scene, but its point cloud is not used.
- **`'unreal'`**: the Simulation 3D Lidar block's ideal beams plus post-processing (below).

MATLAB's own `lidarSensor` (Lidar Toolbox R2026a) was tried first. In a flat-plate test it traced one zero-width ray per beam, returned nothing between a front and a rear surface, gave one point per beam, and still reported intensity 255 at 100 m after the default material reflectance was set to 0.025. It was not used.

| Property | Real Pandar40P (manual) | `'pandar40p'` model |
| --- | --- | --- |
| Channels | 40, −25° to +15° | Design elevations and azimuth offsets of every channel; a unit's angle correction file can be loaded (`angleFile`) |
| Firing times | Per block and channel (App. B) | Each firing cast from where the moving sensor is at that instant |
| Range | 0.3 to 200 m; 200 m at 10 or 20 % reflectivity by channel | Detection limit per channel from that capability, with a soft edge; 80 m simulation limit |
| Return modes | Last, strongest, dual | `returnMode`; dual doubles the columns (odd = last, even = strongest) |
| Range accuracy / step | ±2 cm (±5 cm below 1 m); 4 mm | σ = 1 cm (2.5 cm below 1 m); 4 mm |
| Reflectivity | 0–255, linear (%) or nonlinear (App. D) | From returned power; `reflMapping` selects the mapping |
| Edges | A beam partly on a front edge can give a point between two surfaces | Nine sub-rays per beam; close echoes merge |
| Mount | on the car | `lidarCfg.refToSensor`, height 0.30 + `lidarCfg.mountOffset(3)` (placeholders) |

**Not in the manual, so assumed** (all in `pandar40p_config.m`, replace with measurements): beam width (3.0 × 1.5 mrad), echo merge distance (0.6 m), softness of the detection limit, reflectivity of cones, stripes and asphalt, stripe heights, and where the sweep starts. **Not modelled:** sunlight noise, weather, dirt, retro-reflector ghosts, the car's own body (use `azFov` to blank what the mount cannot see), pitch / roll / vibration, non-flat ground, and the sensor's optional filters (off by default on the real unit). **Not yet compared with a real recording.**

Run `test_pandar40p` in MATLAB (no Simulink or Python needed) to check the model against the manual's tables and a plain ray cast.

Measured on `autocross_02`, 5 m/s, 30 s, team detector (`lidar_detection_adapter.py`), strongest return:

| Run | Recall | Precision | Position error |
| --- | --- | --- | --- |
| `'unreal'` | 89.6 % | 55.8 % | 0.26 m |
| `'pandar40p'` | 79.6 % | 75.5 % | 0.20 m |
| `'pandar40p'`, motion distortion off | 100.0 % | 98.1 % | 0.06 m |

The runs are not like for like: Unreal's cloud is blocked behind the car by the car mesh, while the new model sees all round (about three times as many visible cones). The last row shows that the losses come from the sweep distortion: the team's pipeline does not de-skew, and the scorer compares against the cone positions at the start of the sweep. The model adds about 60 ms per scan (0.51× real time against 0.82×).

What `LidarPostProcess` adds on top of the Unreal snapshot (`'unreal'` model):

- **Motion distortion.** Every column is re-expressed at the moment its beam fires, using the car's speed and yaw rate, so a car at 15 m/s smears the cloud by about 1.5 m over one sweep. The sweep start and direction are assumptions (`scanStartAz`, `spinDir`); set them from the Hesai driver config.
- **Range limits and noise** along each beam.
- **Per-point time and ego velocity**, so perception can de-skew.
- **Pose lag.** Unreal was measured to deliver each scan one scan period after the pose it was taken at (`lidarCfg.poseLagScans = 1`); the blocks account for it.
- **Car-body mask (`EgoBox`).** The LiDAR mount point is inside the car mesh, so about 15,000 of the roughly 45,000 points per scan are the car itself, a dense blob behind the sensor. They are removed (box x −2.0 to 0.15 m, y ±0.9 m in the sensor frame, measured from real scans). Without this the team's detector took about 540 ms per scan; with it, about 6 ms. Set `EgoBox` to `[]` to keep the body, and re-measure it if `lidarCfg.mountOffset` changes. The real car's body will also be in a real recording, so perception needs its own handling there.

The `'unreal'` model has no dual return, dropout, roll/pitch/vibration, realistic intensity or non-flat ground.

Frames: Simulink and the Python interface use ISO 8855 (x forward, y left, z up). The track CSV is in the same convention; the Unreal init script flips Y when placing cones.

## Track library and driving path

Every track is defined once in a CSV, and both the Unreal scene and the scoring ground truth come from that same file.

**Track library (`generate_fs_tracks.m`)** follows the FS Driverless Specification track marking: blue left, yellow right, small orange for lanes and stop areas, big orange at start, finish and timekeeping lines, at most 5 m between cones, and a minimum width of 3 m.

| Track | Event | Laps | Notes |
| --- | --- | --- | --- |
| `acceleration` | Acceleration | 1 | 75 m run + 75 m stop area |
| `skidpad` | Skidpad | 4 circles | Right circle ×2, then left ×2 |
| `autocross_01` to `_03` | Autocross | 1 | Three closed layouts, tighter cone spacing in corners |
| `trackdrive_01` | Trackdrive | 10 | Same layout as `autocross_01` |

Each track also has spare cone stacks and timekeeping equipment beside it, so the scoring can catch false positives (`distractor_stack`, `timekeeping`).

**Driving path.** The current model uses the temporary `testDrive` settings in `sim_params.m`: the car follows `meta.centre` at constant speed (`testDrive.speed`, default 5 m/s) until real vehicle dynamics arrive. `Perception Simulator/track_to_path.m` is an older, more complete version (laps, run-out, skidpad) that has not been brought into the current model.

- Run each track at about 5, 10 and 15 m/s so speed-related effects show up.
- Keep skidpad near 8 m/s; 12 m/s would mean about 1.6 g, which a real FS car cannot do.

## Scoring

Both scorers (live and offline) use the same rules:

- A cone counts only if it is within 30 m of the sensor and hit by at least 3 LiDAR points (so cones hidden behind other cones are not held against perception).
- Detections are matched to those cones one-to-one with a 0.5 m gate (Hungarian assignment). Matched = TP, unmatched detection = FP, unmatched cone = FN.
- Precision, recall, position error, and recall by distance band are reported.
- Left/right accuracy is reported but not graded: LiDAR alone cannot see colour, and simulated intensity is not realistic.
- A detection that sits on a real cone the scorer did not count as visible (hit by fewer than 3 points) is neither TP nor FP. The detector found a real cone and it is not fair to score it; these are reported separately as "detections on unseen cones". A second detection on a cone that was already found is still a FP.
- False positives that sit on a distractor are counted separately (they are also in the FP total).

Settings live in two places only: the parameters of the Perception Score block (`PerceptionScore.m`) and the constants at the top of `evaluate.py`. `perception/test_scoring_rules.py` fails if they differ, and tests the false-positive rule in `evaluate.py` (the MATLAB copy of that rule is not run by the test and must be kept equal by hand). The live scorer also uses the same pose lag as `LidarPostProcess` (`lidarCfg.poseLagScans`), so the truth lines up with the cloud at speed.

**Smooth live view (default, `smoothViewer = true` in `sim_params.m`).** Pressing Run opens one extra window with the camera view on the left and the point cloud from above on the right. It is a separate Python process (`smooth_view.py`, needs numpy, scipy and opencv-python; pygame makes it faster), started by `smooth_viewer.m` with `SUFST_PYTHON` or MATLAB's `pyenv`. It animates between scans: the cameras glide with the car, and the cloud refreshes each time a scan arrives. When the simulation is slower than real time it plays at the simulation's speed. It stays open for the next run; close it or press q to quit. Without a suitable Python a second MATLAB runs `replay_run` instead, which is noticeably less smooth. Measured on `autocross_02` with the Pandar40P model: about 15 frames per second while the simulation runs (capped at 30), against one update per scan (about 5 per second there) for figures inside the simulation.

**In-model figures** (`smoothViewer = false`). Besides the Unreal scene there are two figures, one for each side of the test:

- **LiDAR view** (`PointCloudViewer.m`, block "Point Cloud Viewer"): what the sensor sees, from above. Grey = ground, red = returns above the ground, rings = detected cones (blue left, yellow right, orange other), grid every 5 m and rings at 10, 20, 30 m. No score and no truth. Set the block's `TopDown` off for the old oblique view, and `XLim` / `YLim` to zoom.
- **Detection view** (`CameraViewer3D.m`, block "Camera View 3D"): what was found, scored against the true cones. This is a virtual chase camera on the LiDAR cloud; there is no real camera in the sim.

**Speed of the live run.** The run is not real-time: Simulink advances as fast as it can, and the Unreal window only gets a new frame when a step finishes. The car moves every `P.dt` = 0.05 s of simulation time, so at `testDrive.speed` = 15 m/s it jumps 0.75 m per frame (5 m/s: 0.25 m). A 120 fps picture is not possible with a 72,000-ray LiDAR scan every 0.1 s. When a run ends, the Command Window prints "Where the time goes": the wall-clock time per scan and how much of it is each of our blocks, the two figures, and everything else (Unreal and Simulink). The two figures redraw every `DrawEvery` scans (default 1; a model saved earlier may still store 3, so check the block parameter). A point cloud can only change when a new LiDAR scan arrives, 10 times per simulated second like the real sensor, so the figures cannot look as smooth as the 3D window, which moves every 0.05 s. All the scoring and viewer blocks run once per scan (`Ts` = 0.1 s); without that they inherit the 0.05 s pose rate and score every scan twice. Measured on `autocross_02` at 5 m/s with the team's detector: 126 ms per scan redrawing both figures every scan (0.79× real time, about 8 figure updates per second), 115 ms redrawing every 3rd scan (0.87×). The Camera view draw (about 40 ms) is the largest of our own costs; the rest is Unreal and Simulink. To save real scans for offline testing, create an empty file `Environment_v1/results/DUMP_SCANS` (or run `setenv('SUFST_DUMP_SCANS','6')`) before pressing Run: every 5th scan is saved to `results/scan_dump/scan_NNN.mat` (`dumpXYZ`, `dumpRefl`, `dumpT`, `dumpEgo`); the file is removed after use. Restart MATLAB after changing a block's `.m` file.

**Smooth replay and video.** The live figures can never look smooth, so every run also saves its scans to `results/replay_<track>_<speed>mps_<time>.mat` when it ends (the Perception Score block records them; ground points are thinned 1 in 6). To watch the run properly, type `replay_run` in the Command Window: it plays the newest recording in a window at up to 30 fps in real time, with the camera gliding behind the car, the track's cones drawn in world coordinates, and the cloud refreshing every scan. **To watch it while the simulation runs**, open a second MATLAB window (about 1 GB more memory), `cd` to `Environment_v1`, type `replay_run([], 'live', true)` and press Run in the first window. Each scan is also written to `<temp folder>/sufst_live` (outside OneDrive), and the second window plays them about 0.6 s behind the simulation. It is a separate process, so it keeps drawing while the first one computes. For the fastest run, close the two small figure windows of the simulation (or set their `DrawEvery` to 1000): the second window replaces them. Measured headless with both running: the simulation 109 ms per scan (0.92× real time) and the follower steady at about 21 fps, with at most 52 ms between frames. `replay_run([], 'video', 'run.mp4')` writes the same thing to a 1280×720 video you can send to the perception team (about 10 MB for 8 s of run), and `'rate', 0.5` plays in slow motion. Measured headless on `autocross_02`: live playback about 24 fps at real-time speed, a typical frame 12 ms. The replay shows the undistorted cloud, not the smeared one the detector receives.

**Live scoring.** The `Perception Score` block compares detections with the true cones every scan and, when the run stops, prints a report and stores it as `perceptionScoreReport` in the workspace. The `Camera View 3D` block shows a chase-camera view of the cloud with detected cones drawn as 3D cones and a live panel (detected, on track, found, missed, false detections). Rings: green = true cone found, red with a pin = visible but missed, magenta pin = detection with no cone. Camera defaults are read from the Scene Configuration block; `CameraPos` and `CameraPitch` on the block change them. The LiDAR's x offset from the pose point is found from the first scan; if almost no cone lines up at any offset it warns, which usually means mirrored Y or the wrong yaw units.

**Offline scoring.** `evaluate.py` does the same on scans it generates itself.

Limits of the offline grader (so a pass there is necessary, not sufficient):

- Flat ground, cones only, sensor at a fixed 0.40 m height, no car body, no dropout.
- No sweep motion distortion, and `detect()` is called with at most 3 arguments (no `timestamp` or `ego`), so an algorithm that relies on them behaves differently from the Simulink run.
- The Simulink run is the more realistic check; real-car recordings come later.

## Planned: ROS 2 interface

The original plan was for perception to run as an ordinary ROS 2 node subscribing to `/lidar_points` (frame `hesai_lidar`, `sensor_msgs/PointCloud2`, x, y, z, intensity as float32 + ring as uint16, 18 bytes per point), so the same code runs in sim and on the car. **None of this is built.** The sim currently calls `detect()` directly.

The intended way to get there without a second code path: keep `detect()` as the contract, and wrap it in a thin ROS 2 node on the car (and later in the sim, via ROS 2 Publish blocks and rosbags). Still to do when this starts:

- Convert to the Hesai frame (x_h = −y, y_h = x, z_h = z) and match the real driver's message layout; check against a bag from the real Pandar40P.
- Raise array limits for the PointCloud2 size (≥ 1,296,000 bytes) and use best-effort QoS.
- Handle timing: Simulink time is not wall-clock; use Simulation Pacing or `/clock` with `use_sim_time`, and match detections to scans by header stamp.
- Agree the detected-cone message format (x, y, z, colour, confidence) with perception.
- Record rosbags per track and speed (point cloud, ground-truth cones, pose) for perception to use without MATLAB.

## Key decisions and why

| Decision | Why |
| --- | --- |
| Simulator moved from EUFS Sim2 (Gazebo) to MATLAB + Simulink + Unreal Engine (Nov 2026) | Other sub-teams test their work in it; Unreal gives a camera view and a ray-cast LiDAR from the same scene |
| Perception is one Python `detect()` function, called by a Simulink block | Simple for perception to edit and re-run; the same function can later be wrapped in a ROS 2 node for the car |
| One CSV per track feeds the scene, the driving path and the ground truth | Scene and truth cannot drift apart, so scores stay trustworthy |
| Cones spawned from the CSV by the Simulation 3D Actor init script | New tracks need no hand placement in the Unreal Editor |
| Per-point timestamps and ego velocity are given to `detect()` | The real driver does not de-skew; perception needs the same information to do it on the car |
| Constant speed along the centreline (temporary) | Repeatable runs, comparable across tracks; the vehicle block is kinematic |
| Scoring counts only cones the LiDAR could see | 30/45 is fair only if all 45 were in range, in view and hit by enough points |
| Use FSDS for track layouts only, not its Unreal map | FSDS is Unreal Engine 4 with AirSim cone actors; current MATLAB uses Unreal Engine 5, and the cones would not survive migration |

## Open issues and risks

1. **Offline grader is easier than the sim.** Add sweep distortion and pass `timestamp` and `ego` in `evaluate.py`; make its sensor height match `lidarCfg.mountOffset`.
2. **Coordinate check.** The Unreal init script flips Y; confirm on the acceleration track that blue cones appear on the car's left.
3. **Yaw units.** Confirm what the vehicle block expects (`track_to_path` outputs degrees by default).
4. **Row order of the LiDAR grid.** Confirm the top row is +15° (ring 0 = top beam is what `detect()` promises).
5. **Reflectivity.** Check whether the block outputs 0–1 or 0–255, and whether cone materials give realistic intensity. Colour classification from intensity is probably not testable in sim.
6. **Cone shapes.** Cones are Unreal primitive shapes with approximate sizes, not the real cone mesh.
7. **Hardware.** The laptop has an Intel Xe GPU and no NVIDIA card, which may limit Unreal performance.
8. **Rule dimensions.** Values marked CHECK in `generate_fs_tracks.m` still need verifying against FS Rules chapter D.
9. **No real-LiDAR check yet.** Compare point density on a cone at 5, 10 and 20 m with a real Pandar40P recording before trusting scores as a prediction for the car.

## Next steps

The next milestone is a clean recorded end-to-end run on each track at 5, 10 and 15 m/s with the baseline detector, with scores saved, so perception has a reference to beat.

1. Run the full Simulink model on each track; do the mirroring and yaw checks (issues 2–4).
2. Make `evaluate.py` as hard as the sim: sweep distortion, `timestamp` and `ego` (issue 1).
3. Bring the driving path (`track_to_path`) into the current model with laps and run-out.
4. Hand perception the project and `perception.py`, and agree the pass marks in `evaluate.py`.
5. Compare against a real Pandar40P recording (issue 9).
6. Build the ROS 2 interface and rosbag export (see above).

### FSG 2027 deadlines (projected from the 2026 handbook — confirm against the 2027 handbook)

| Deadline | Projected date |
| --- | --- |
| Registration quiz | 30 Jan 2027 |
| Driverless Cup Participation Intention (DCPI) | 20 Feb 2027 |
| **Autonomous System Form (ASF)** | **27 Mar 2027** |
| ASR Qualification (ASRQ) | 19 Jun 2027 |
| Vehicle Status Video (VSV) | 3 Jul 2027 |
| dbc file | 24 Jul 2027 |
| FSG event | 11–16 Aug 2027 |

Simulation evidence is first due with the ASF. The perception loop and scoring need to work by March to give the ASF real evidence; real-car correlation follows from April.
