"""lidar_detection_adapter.py - runs the perception team's "new_lidar_detection 1.py" in the simulator.

The team's file is a batch tool (CSV in, CSV out). The simulator calls detect() once per
LiDAR scan, so this adapter loads the team's file and wraps its FastPipeline in detect().
The team's file is NOT edited: when they send a new version, overwrite
"new_lidar_detection 1.py" next to this file and run again.

Use it:
    in Simulink: Perception (Python) block -> PythonFile = perception/lidar_detection_adapter.py
    offline:     python evaluate.py --file lidar_detection_adapter.py

What it does, per scan:
    points (N,3) sensor frame, x forward / y left / z up [m]  ->  FastPipeline
    -> cone centres (M,3)                                     ->  returned as rows [x y z]
Like the real driver and the team's own code, the cloud is NOT de-skewed (the sweep
distortion is left in on purpose, so the test is as hard as on the car). The team's
pipeline gives no colour, so the simulator assigns left / right from the side the cone is
on (y > 0 = left); colour accuracy in the score is therefore not meaningful.
"""

import importlib.util
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TEAM_FILE = HERE / "new_lidar_detection 1.py"      # the file perception gave us
_MODULE_NAME = "new_lidar_detection"


def _load_team_module():
    """Load the team's file fresh by path (its name has a space, so a plain import cannot).

    It is registered in sys.modules before it runs: its dataclasses need that. It is loaded
    again every time this adapter is imported, so edits to the team's file are picked up
    at the next simulation start, without restarting MATLAB.
    """
    if not TEAM_FILE.is_file():
        raise FileNotFoundError(f"perception file not found: {TEAM_FILE}")
    spec = importlib.util.spec_from_file_location(_MODULE_NAME, TEAM_FILE)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[_MODULE_NAME] = mod
    try:
        spec.loader.exec_module(mod)
    except BaseException:
        sys.modules.pop(_MODULE_NAME, None)
        raise
    return mod


_team = _load_team_module()
# The team's own settings (GRID_CONFIG, GROUND_CONFIG, CLUSTER_CONFIG) are used unchanged.
_pipeline = _team.FastPipeline(_team.GRID_CONFIG, _team.GROUND_CONFIG, _team.CLUSTER_CONFIG)


def detect(points, intensity=None, ring=None, timestamp=None, ego=None):
    """Cone centres in the sensor frame, rows [x, y, z] (side decides left / right in the sim)."""
    xyz = np.asarray(points, dtype=float).reshape(-1, 3)
    try:
        _, cones = _pipeline(xyz)
    except ValueError:
        # same as the team's main(): a frame whose ground cannot be estimated gives no cones
        return np.zeros((0, 3))
    return np.asarray(cones, dtype=float).reshape(-1, 3)
