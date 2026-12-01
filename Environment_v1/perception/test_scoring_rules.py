"""test_scoring_rules.py - fail if the MATLAB and Python scorers use different rules.

The live scorer (PerceptionScore.m, a block in the Simulink model) and the offline
grader (evaluate.py) must grade the same way, or a detector can pass one and fail
the other. This needs no MATLAB: it reads the numbers out of the files.

    python test_scoring_rules.py        (or:  pytest test_scoring_rules.py)

It compares, for the scoring rules and the pose lag:
  * the property defaults in PerceptionScore.m / LidarPostProcess.m
  * the values stored in the Simulink model's blocks (if the model is present)
  * the constants in evaluate.py and the lidarCfg in sim_params.m
"""

import html
import re
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import evaluate  # noqa: E402  (constants only; main() is not run)

# MATLAB property name -> constant in evaluate.py
RULES = {
    "ScoreRange": "SCORE_RANGE",
    "MinHits": "MIN_HITS",
    "HitRadius": "HIT_RADIUS",
    "GroundTol": "GROUND_TOL",
    "MatchGate": "MATCH_GATE",
}
MODELS = [ROOT / "Models" / "fs_driverless_top_R2026a.slx"]


def matlab_default(path, prop):
    """Default value of a numeric property in a MATLAB System object file."""
    text = (ROOT / path).read_text()
    m = re.search(rf"^\s*{prop}\s*=\s*(-?[\d.]+)", text, re.M)
    assert m, f"{prop} not found in {path}"
    return float(m.group(1))


def model_block_params(model, system):
    """Parameters stored on the first block of the given System object class."""
    with zipfile.ZipFile(model) as z:
        xml = z.read("simulink/systems/system_root.xml").decode()
    for blk in re.findall(r"<Block .*?</Block>", xml, re.S):
        if re.search(rf'<P Name="System">{system}</P>', blk):
            return {k: html.unescape(v) for k, v in re.findall(r'<P Name="(\w+)"[^>]*>([^<]*)</P>', blk)}
    return None


def test_matlab_defaults_match_evaluate():
    for prop, const in RULES.items():
        assert matlab_default("PerceptionScore.m", prop) == getattr(evaluate, const), \
            f"PerceptionScore.m {prop} differs from evaluate.py {const}"


def test_range_bands_match():
    text = (ROOT / "PerceptionScore.m").read_text()
    m = re.search(r"edges\s*=\s*\[([\d\s]+)\]", text)
    assert m, "range band edges not found in PerceptionScore.m"
    edges = [int(v) for v in m.group(1).split()]
    bands = [(edges[i], edges[i + 1]) for i in range(len(edges) - 1)]
    assert bands == evaluate.BANDS, f"range bands differ: MATLAB {bands}, evaluate.py {evaluate.BANDS}"


def test_model_block_matches_evaluate():
    for model in MODELS:
        if not model.exists():
            continue
        p = model_block_params(model, "PerceptionScore")
        assert p is not None, f"no PerceptionScore block in {model.name}"
        for prop, const in RULES.items():
            if prop in p:        # parameters not stored in the model use the .m default (tested above)
                assert float(p[prop]) == getattr(evaluate, const), \
                    f"{model.name}: PerceptionScore {prop}={p[prop]} differs from evaluate.py {const}"


def test_pose_lag_is_consistent():
    """The scorer and the LiDAR post-processing must use the same pose lag."""
    sim = (ROOT / "sim_params.m").read_text()
    m = re.search(r"poseLagScans\s*=\s*(\d+)", sim)
    assert m, "lidarCfg.poseLagScans not found in sim_params.m"
    cfg = float(m.group(1))
    assert matlab_default("PerceptionScore.m", "PoseLag") == cfg
    assert matlab_default("LidarPostProcess.m", "PoseLag") == cfg
    for model in MODELS:
        if not model.exists():
            continue
        for system in ("PerceptionScore", "LidarPostProcess"):
            p = model_block_params(model, system)
            if p and "PoseLag" in p:
                assert float(p["PoseLag"]) == cfg, f"{model.name}: {system} PoseLag={p['PoseLag']} != {cfg}"


def test_distractor_radius_matches():
    text = (ROOT / "PerceptionScore.m").read_text()
    m = re.search(r"hypot\(dxs - det\(u, 1\), dys - det\(u, 2\)\)\)\s*<\s*([\d.]+)", text)
    assert m, "distractor radius not found in PerceptionScore.m"
    assert float(m.group(1)) == evaluate.DISTRACTOR_RADIUS


def test_detection_on_unseen_cone_is_not_a_false_positive():
    """Same cases PerceptionScore.m handles: the rule lives in classify_detections()."""
    vis = [(5.0, 2.0)]
    unseen = [(10.0, 2.0)]            # a real cone the LiDAR hit too few times
    dist = [(20.0, -6.0)]             # spare cone stack
    det = [(5.1, 2.0),                # 0: on the visible cone            -> TP
           (5.2, 2.1),                # 1: second detection, same cone    -> FP (duplicate)
           (10.1, 2.0),               # 2: on the unseen cone             -> ignored
           (15.0, 8.0),               # 3: empty ground                   -> FP
           (20.0, -6.1)]              # 4: on a distractor                -> FP, counted as distractor
    pairs, ignored, fp, dist_fp = evaluate.classify_detections(det, vis, unseen, dist)
    assert [i for i, _ in pairs] == [0]
    assert ignored == [2]
    assert fp == [1, 3, 4]
    assert dist_fp == 1


def test_no_detections_and_no_cones():
    pairs, ignored, fp, dist_fp = evaluate.classify_detections([], [], [], [])
    assert (pairs, ignored, fp, dist_fp) == ([], [], [], 0)


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS  {name}")
            except AssertionError as err:
                failed += 1
                print(f"FAIL  {name}: {err}")
    sys.exit(1 if failed else 0)
