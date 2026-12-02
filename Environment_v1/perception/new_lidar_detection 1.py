#!/usr/bin/env python3
"""LiDAR cone detection run from a CSV file, without ROS 2.

Usage:
    1. Put a CSV with x,y,z columns in the same directory as this file.
    2. Set INPUT_FILENAME below to the name of that CSV.
    3. Run it from PyCharm, or run python new_lidar_detection.py.

The whole CSV is processed as one frame. Coordinates are in metres.
The only external dependency is NumPy. No ROS 2 or other local modules needed.

Processing (FastPipeline):
    1. Polar grid       put every point into a (sector, ring) cell
    2. Ground estimate  estimate one ground height per cell
    3. Ground removal   keep points slightly above the ground (cone candidates)
    4. Clustering       group nearby candidates
    5. Cone filter      keep cone-sized clusters and output their centres

The algorithm, constants and default values are those of config.py,
clustering.py and pipeline.py in v4's dv_perception/algorithms (used by
lidar_pipeline_node.py). The code here is reorganised for readability and
gives bit-identical results.

Output (x,y,z columns, same frame as the input):
    output/new_lidar_detection/<input name>_cones.csv       cone centres
    output/new_lidar_detection/<input name>_candidates.csv  candidate points after ground removal
"""
from __future__ import annotations

import csv
import time
from dataclasses import dataclass, fields
from numbers import Integral
from pathlib import Path

import numpy as np


# =============================================================================
# Settings
# =============================================================================

# Change this file name to use a different input.
INPUT_FILENAME = "lidar-map-20261006-192953-50a0989c.csv"

# Input and output paths are relative to this .py file, not to the working directory.
HERE = Path(__file__).resolve().parent
OUTPUT_DIRECTORY = HERE / "output" / "new_lidar_detection"

# The detection settings (GRID_CONFIG, GROUND_CONFIG, CLUSTER_CONFIG) are near
# the end of this file, after the config classes they use.


# =============================================================================
# Configuration
# =============================================================================

def _validate_finite(config) -> None:
    """Reject non-finite numeric settings before they reach array operations."""
    for item in fields(config):
        value = getattr(config, item.name)
        if value is not None and not isinstance(value, str) and not np.isfinite(value):
            raise ValueError(f"{item.name} must be finite")


def _validate_counts(config, **minimums: int) -> None:
    """Require each named setting to be an integer (not a bool) >= its minimum."""
    for name, minimum in minimums.items():
        value = getattr(config, name)
        if isinstance(value, (bool, np.bool_)) or not isinstance(value, Integral) or value < minimum:
            raise ValueError(f"{name} must be an integer >= {minimum}")


# Tolerance used when building bin edges, so that e.g. 30 / 0.1 does not
# produce a spurious 1e-15 m wide final ring from floating point error.
_EDGE_EPS = 1e-9


def _bin_edges(start: float, stop: float, step: float) -> np.ndarray:
    """Edges start, start+step, ..., stop; the final bin may be narrower than step."""
    n_full = int(np.floor((stop - start) / step + _EDGE_EPS))
    edges = start + step * np.arange(n_full + 1)
    if len(edges) == 1 or stop - edges[-1] > _EDGE_EPS * max(1.0, abs(stop)):
        edges = np.append(edges, stop)
    edges[-1] = stop
    return edges


@dataclass(frozen=True)
class PolarGridConfig:
    """All tunable parameters of the polar grid.

    angle_step_deg      angular width of one sector [deg]. If it does not divide
                        360 exactly, the last sector is narrower.
    radial_step_m       radial depth of one ring [m]. If it does not divide
                        (max_radius_m - min_radius_m) exactly, the last ring is
                        narrower.
    min_radius_m        points closer than this are excluded (e.g. the car body).
    max_radius_m        points at or beyond this are excluded.
    origin_x, origin_y  grid centre in the input frame [m] (LiDAR position by default).
    angle_offset_deg    rotates the grid: sector 0 starts at this angle, measured
                        counterclockwise from +X. All *_deg outputs are relative
                        to this rotated grid.
    min_points_per_cell cells with fewer points are flagged insufficient_data
                        (not used by FastPipeline; kept for config compatibility).

    Intervals are half-open: angles [start, end), radii [start, end).
    """

    angle_step_deg: float = 5.0
    radial_step_m: float = 1.0
    min_radius_m: float = 0.0
    max_radius_m: float = 30.0
    origin_x: float = 0.0
    origin_y: float = 0.0
    angle_offset_deg: float = 0.0
    min_points_per_cell: int = 5

    def __post_init__(self) -> None:
        _validate_finite(self)
        _validate_counts(self, min_points_per_cell=0)
        if not 0 < self.angle_step_deg <= 360:
            raise ValueError("angle_step_deg must be in (0, 360]")
        if self.radial_step_m <= 0:
            raise ValueError("radial_step_m must be positive")
        if not 0 <= self.min_radius_m < self.max_radius_m:
            raise ValueError("need 0 <= min_radius_m < max_radius_m")

    @property
    def angle_edges(self) -> np.ndarray:
        """Sector boundaries [deg], from 0 to 360 inclusive."""
        return _bin_edges(0.0, 360.0, self.angle_step_deg)

    @property
    def radius_edges(self) -> np.ndarray:
        """Ring boundaries [m], from min_radius_m to max_radius_m inclusive."""
        return _bin_edges(self.min_radius_m, self.max_radius_m, self.radial_step_m)

    @property
    def n_sectors(self) -> int:
        return len(self.angle_edges) - 1

    @property
    def n_rings(self) -> int:
        return len(self.radius_edges) - 1


@dataclass(frozen=True)
class GroundConfig:
    """All tunable parameters of ground estimation and removal.

    Seeds (one ground sample per grid cell)
    method                  "line" (per-sector line fit, handles slopes) or
                            "lowest" (per-cell mean of the lowest points).
    lowest_fraction         fraction of a cell's points averaged for its seed.
    min_lowest_points       ...but at least this many (or all, if fewer).
    min_points_per_bin      cells with fewer points give no seed (filled later).

    Plausibility checks
    reference_ground_z      expected ground z [m] (about -sensor height). None ->
                            median seed of cells within reference_radius_m.
    reference_radius_m      radius used to derive reference_ground_z automatically.
    max_ground_deviation_m  allowed |ground - reference| at the origin [m]; grows
                            with distance by tan(max_ground_slope_deg).
    max_ground_slope_deg    steepest plausible ground slope [deg].
    max_neighbour_step_m    allowed step to the median of neighbouring cells on top
                            of the slope allowance [m].

    Line fit (method "line")
    line_min_bins           sectors with fewer usable cells get no line.
    line_inlier_tol_m       cells further than this from the line are outliers [m].
    line_iterations         inlier refit passes after the Theil-Sen start.
    line_max_rmse_m         sector lines with a larger inlier RMSE are rejected.
    line_max_extrapolation_m  don't evaluate a line further than this beyond its
                            nearest / furthest supporting cell [m].

    Gap filling and interpolation
    max_fill_iterations     neighbour-fill passes; cells still empty after that
                            get the reference height.
    interpolate             interpolate the ground bilinearly between sector and
                            ring centres per point instead of using one value per
                            cell (smoother on slopes and cross-slopes).

    Ground removal
    ground_threshold_m      points up to this height above ground are ground [m].
    max_object_height_m     points higher than this above ground are removed [m]
                            (FSG large cone is 0.505 m).
    below_ground_tolerance_m  points more than this below ground are noise [m].
    """

    method: str = "line"
    lowest_fraction: float = 0.1
    min_lowest_points: int = 3
    min_points_per_bin: int = 5

    reference_ground_z: float | None = None
    reference_radius_m: float = 10.0
    max_ground_deviation_m: float = 0.3
    max_ground_slope_deg: float = 8.0
    max_neighbour_step_m: float = 0.08

    line_min_bins: int = 3
    line_inlier_tol_m: float = 0.05
    line_iterations: int = 3
    line_max_rmse_m: float = 0.05
    line_max_extrapolation_m: float = 3.0

    max_fill_iterations: int = 50
    interpolate: bool = True

    ground_threshold_m: float = 0.05
    max_object_height_m: float = 0.6
    below_ground_tolerance_m: float = 0.15

    def __post_init__(self) -> None:
        _validate_finite(self)
        _validate_counts(self, min_lowest_points=1, min_points_per_bin=1,
                         line_min_bins=2, line_iterations=0, max_fill_iterations=0)
        for name in ("reference_radius_m", "max_ground_deviation_m", "max_neighbour_step_m",
                     "line_inlier_tol_m", "line_max_rmse_m", "line_max_extrapolation_m",
                     "below_ground_tolerance_m"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0")
        if self.method not in ("line", "lowest"):
            raise ValueError("method must be 'line' or 'lowest'")
        if not 0 < self.lowest_fraction <= 1:
            raise ValueError("lowest_fraction must be in (0, 1]")
        if not 0 <= self.max_ground_slope_deg < 90:
            raise ValueError("max_ground_slope_deg must be in [0, 90)")
        if not 0 <= self.ground_threshold_m < self.max_object_height_m:
            raise ValueError("need 0 <= ground_threshold_m < max_object_height_m")

    @property
    def max_slope(self) -> float:
        """Steepest plausible ground gradient dz/dr."""
        return float(np.tan(np.radians(self.max_ground_slope_deg)))


@dataclass(frozen=True)
class ClusterConfig:
    """All tunable parameters of cone clustering.

    eps_base_m, eps_per_m   linking distance at range r is eps_base_m + eps_per_m * r [m]
    eps_min_m, eps_max_m    ...clipped to this interval. eps_max_m must stay below
                            the smallest gap between cones (~1 m on a skidpad).
    origin_x, origin_y      sensor position used to compute range [m].

    min_points_near         clusters closer than near_range_m need this many points.
    min_points_far          clusters at far_range_m or beyond need this many;
                            linear in between.
    near_range_m, far_range_m  ranges of the two point-count limits [m].

    max_footprint_m         largest XY extent (bounding-box diagonal) of a cone [m]
                            (FSG large cone base is 0.285 m; margin for noise).
    max_z_extent_m          largest z_max - z_min within a cluster [m].
    max_top_height_m        highest allowed point above ground [m]
                            (FSG large cone is 0.505 m).
    min_top_height_m        cluster top must reach at least this above ground [m].
    """

    eps_base_m: float = 0.12
    eps_per_m: float = 0.01
    eps_min_m: float = 0.12
    eps_max_m: float = 0.45
    origin_x: float = 0.0
    origin_y: float = 0.0

    min_points_near: int = 5
    min_points_far: int = 1
    near_range_m: float = 5.0
    far_range_m: float = 10.0

    max_footprint_m: float = 0.5
    max_z_extent_m: float = 0.55
    max_top_height_m: float = 0.55
    min_top_height_m: float = 0.08

    def __post_init__(self) -> None:
        _validate_finite(self)
        _validate_counts(self, min_points_near=1, min_points_far=1)
        if self.eps_base_m < 0:
            raise ValueError("eps_base_m must be >= 0")
        if self.max_footprint_m <= 0 or self.max_z_extent_m <= 0:
            raise ValueError("max_footprint_m and max_z_extent_m must be positive")
        if not 0 <= self.min_top_height_m <= self.max_top_height_m:
            raise ValueError("need 0 <= min_top_height_m <= max_top_height_m")
        if not 0 < self.eps_min_m <= self.eps_max_m:
            raise ValueError("need 0 < eps_min_m <= eps_max_m")
        if self.eps_per_m < 0:
            raise ValueError("eps_per_m must be >= 0")
        if not 1 <= self.min_points_far <= self.min_points_near:
            raise ValueError("need 1 <= min_points_far <= min_points_near")
        if not 0 <= self.near_range_m < self.far_range_m:
            raise ValueError("need 0 <= near_range_m < far_range_m")

    def eps_at(self, r: np.ndarray) -> np.ndarray:
        """Linking distance [m] at range r."""
        return np.clip(self.eps_base_m + self.eps_per_m * np.asarray(r, float),
                       self.eps_min_m, self.eps_max_m)

    def min_points_at(self, r: np.ndarray) -> np.ndarray:
        """Minimum cluster size at range r (linear between near and far, rounded up)."""
        t = np.clip((np.asarray(r, float) - self.near_range_m)
                    / (self.far_range_m - self.near_range_m), 0.0, 1.0)
        n = self.min_points_near + t * (self.min_points_far - self.min_points_near)
        return np.ceil(n - 1e-9).astype(int)


# =============================================================================
# Pipeline
# =============================================================================

# Safety margin [m] for the ground-bound shortcut in _above_ground (far above
# float rounding, far below any meaningful height).
_BOUND_MARGIN = 1e-9


class FastPipeline:
    """Polar grid -> ground removal -> cone clustering for one frame at a time.

    Usage: candidates, cones = FastPipeline()(xyz) with xyz an (N, 3) array.

    Per-cell values are stored either as (n_sectors, n_rings) arrays or as flat
    arrays with cell index = sector * n_rings + ring.
    """

    def __init__(self, grid_cfg: PolarGridConfig | None = None,
                 ground_cfg: GroundConfig | None = None,
                 cluster_cfg: ClusterConfig | None = None) -> None:
        self.grid = grid = grid_cfg or PolarGridConfig()
        self.ground = ground = ground_cfg or GroundConfig()
        self.cluster = cluster_cfg or ClusterConfig(origin_x=grid.origin_x,
                                                    origin_y=grid.origin_y)

        # ---- grid geometry (fixed per config)
        self.angle_edges = grid.angle_edges    # [deg]
        self.radius_edges = grid.radius_edges  # [m]
        self.n_sectors = len(self.angle_edges) - 1
        self.n_rings = len(self.radius_edges) - 1
        self.n_cells = self.n_sectors * self.n_rings
        self.ring_centres = 0.5 * (self.radius_edges[:-1] + self.radius_edges[1:])
        self.sector_half_widths = 0.5 * np.diff(self.angle_edges)
        self.sector_centres = self.angle_edges[:-1] + self.sector_half_widths

        # ---- ground plausibility limits per cell (flat index)
        # Distance to a neighbouring cell centre: the ring step or the sector
        # arc length, whichever is larger.
        cell_spacing = np.maximum(grid.radial_step_m,
                                  np.radians(grid.angle_step_deg) * self.ring_centres)
        # Max |ground - reference height|, growing with range by the max slope.
        self.max_reference_deviation = np.tile(
            ground.max_ground_deviation_m + ground.max_slope * self.ring_centres, self.n_sectors)
        # Max |ground - median of the neighbouring cells|.
        self.max_neighbour_step = np.tile(
            ground.max_neighbour_step_m + ground.max_slope * cell_spacing, self.n_sectors)
        # Rings used to derive the reference height automatically.
        self.reference_rings = self.ring_centres <= ground.reference_radius_m

        self._ring_pair_cache: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        self._build_neighbour_tables()

    def _build_neighbour_tables(self) -> None:
        """Flat indices of the (up to) 8 neighbours of every cell.

        Sectors wrap around (sector -1 is the last one); rings do not. With 1 or
        2 sectors, the sector offsets -1, 0 and +1 are not all different, and
        each neighbour is listed only once.
        """
        n_sectors, n_rings = self.n_sectors, self.n_rings
        sector_offsets = dict.fromkeys(o % n_sectors for o in (-1, 0, 1))
        self.neighbour_offsets = [(ds, dr) for ds in sector_offsets for dr in (-1, 0, 1)
                                  if not (ds == 0 and dr == 0)]

        # neighbour_index[k, cell] = flat index of neighbour k of a cell, or
        # n_cells (a NaN sentinel, see _with_sentinel) beyond the first / last ring.
        sector, ring = np.divmod(np.arange(self.n_cells), n_rings)
        self.neighbour_index = np.empty((len(self.neighbour_offsets), self.n_cells),
                                        dtype=np.intp)
        for k, (ds, dr) in enumerate(self.neighbour_offsets):
            nb_ring = ring + dr
            self.neighbour_index[k] = np.where((nb_ring >= 0) & (nb_ring < n_rings),
                                               (sector + ds) % n_sectors * n_rings + nb_ring,
                                               self.n_cells)
        # The same table with one row per cell.
        self.neighbour_rows = np.ascontiguousarray(self.neighbour_index.T)

    # ------------------------------------------------------------------ public
    def __call__(self, xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(candidate points (M, 3), cone centres (K, 3)) for one frame.

        Raises ValueError if no ground reference can be estimated (e.g. an
        empty frame) and reference_ground_z is not set.
        """
        points = np.asarray(xyz, dtype=float).reshape(-1, 3)
        z, r, angle, cell, rows = self._partition(points)                # stage 1
        ground_map = self._ground_map(cell, z, r)                        # stage 2
        keep, height = self._above_ground(z, r, angle, cell, ground_map)  # stage 3
        candidates = points[keep if rows is None else rows[keep]]
        return candidates, self._cone_centres(candidates, height)       # stages 4-5

    # ------------------------------------------------------- stage 1: polar grid
    def _partition(self, points: np.ndarray):
        """Put the points that lie inside the grid into cells.

        Returns, for those points only: z, range r [m], grid angle [deg] and
        flat cell index. Also returns their row numbers in points, or None if
        every point is inside.
        """
        grid = self.grid
        x, y, z = points[:, 0], points[:, 1], points[:, 2]
        # Skip the subtraction (and its copy) when the origin is 0.
        dx = x - grid.origin_x if grid.origin_x != 0.0 else x
        dy = y - grid.origin_y if grid.origin_y != 0.0 else y
        r = np.hypot(dx, dy)

        # A NaN / inf x or y gives a NaN / inf range, which fails the range
        # test, so only z needs its own finite check.
        inside = r < self.radius_edges[-1]
        if self.radius_edges[0] > 0.0:
            inside &= r >= self.radius_edges[0]
        inside &= np.isfinite(z)
        rows = None
        if not inside.all():  # crop before the arctan2
            rows = np.flatnonzero(inside)
            z, r, dx, dy = z[rows], r[rows], dx[rows], dy[rows]

        angle = np.arctan2(dy, dx)
        np.degrees(angle, out=angle)
        if grid.angle_offset_deg == 0.0:
            # angle is in [-180, 180], so np.mod(angle, 360) is just "+360 if
            # negative" (numpy computes it the same way, so the result is
            # bit-identical).
            np.add(angle, 360.0, out=angle, where=angle < 0.0)
        else:
            angle = np.mod(angle - grid.angle_offset_deg, 360.0)
        # Rounding can give exactly 360 (e.g. -1e-14 + 360), which is sector 0.
        angle[angle >= 360.0] = 0.0

        cell = _bin_index(angle, self.angle_edges, grid.angle_step_deg, 0.0)
        cell *= self.n_rings
        cell += _bin_index(r, self.radius_edges, grid.radial_step_m, self.radius_edges[0])
        return z, r, angle, cell, rows

    # -------------------------------------------------- stage 2: ground estimate
    def _ground_map(self, cell: np.ndarray, z: np.ndarray, r: np.ndarray) -> np.ndarray:
        """Ground height [m] of every cell, as an (n_sectors, n_rings) array."""
        seed_z, seed_r = self._lowest_point_seeds(cell, z, r)
        z_ref = self._reference_height(seed_z)
        if self.ground.method == "line":
            plausible_z = self._reject_implausible(seed_z, z_ref)
            plausible_r = np.where(np.isfinite(plausible_z), seed_r, np.nan)
            estimate = self._line_estimates(plausible_z, plausible_r)
        else:  # "lowest": the seeds are the estimate
            estimate = seed_z
        estimate = self._reject_implausible(estimate, z_ref)
        return self._fill_gaps(estimate, z_ref)

    def _lowest_point_seeds(self, cell: np.ndarray, z: np.ndarray, r: np.ndarray):
        """Per cell: mean z and mean range of its lowest points.

        Cells with fewer than min_points_per_bin points get NaN.
        Returns two (n_sectors, n_rings) arrays.
        """
        cfg = self.ground
        seed_z = np.full(self.n_cells, np.nan)
        seed_r = np.full(self.n_cells, np.nan)
        if len(z):
            # Sort by cell, then by z. Same order as np.lexsort((z, cell)) but
            # ~6x faster: one float key sorted stably. Exact as long as z
            # differences exceed ~1e-11 m, which LiDAR float32 coordinates
            # always do.
            z_shifted = z - z.min()
            key = cell * (z_shifted.max() + 1.0)
            key += z_shifted
            order = np.argsort(key, kind="stable")

            # The points of each cell are now one run, lowest first. (The
            # sorted cell array is not kept, to keep peak memory low.)
            start, count = _runs(cell[order])
            enough = count >= cfg.min_points_per_bin
            start, count = start[enough], count[enough]
            if len(start):
                seed_cell = cell[order[start]]
                # k lowest points per cell: lowest_fraction of the points, at
                # least min_lowest_points, at most all of them.
                k = np.minimum(np.maximum(np.ceil(cfg.lowest_fraction * count),
                                          cfg.min_lowest_points), count).astype(np.intp)
                lowest = order[_ranges(start, k)]
                run = np.repeat(np.arange(len(k)), k)  # which cell each lowest point belongs to
                seed_z[seed_cell] = np.bincount(run, weights=z[lowest]) / k
                seed_r[seed_cell] = np.bincount(run, weights=r[lowest]) / k
        shape = (self.n_sectors, self.n_rings)
        return seed_z.reshape(shape), seed_r.reshape(shape)

    def _reference_height(self, seed_z: np.ndarray) -> float:
        """Expected ground height [m].

        reference_ground_z if set; otherwise the median seed of the cells within
        reference_radius_m, or of all cells if none of those has a seed.
        """
        cfg = self.ground
        if cfg.reference_ground_z is not None:
            return float(cfg.reference_ground_z)
        values = seed_z[:, self.reference_rings]
        values = values[np.isfinite(values)]
        if values.size == 0:
            values = seed_z[np.isfinite(seed_z)]
        if values.size == 0:
            raise ValueError("no usable bins to derive a reference ground height; "
                             "set GroundConfig.reference_ground_z")
        return float(np.median(values))

    def _with_sentinel(self, grid: np.ndarray) -> np.ndarray:
        """grid flattened, plus a trailing NaN that neighbour_index uses for 'no neighbour'."""
        extended = np.empty(self.n_cells + 1)
        extended[:-1] = grid.ravel()
        extended[-1] = np.nan
        return extended

    def _reject_implausible(self, estimate: np.ndarray, z_ref: float) -> np.ndarray:
        """Copy of estimate with NaN in the cells that are implausible as ground.

        A cell is implausible if it is too far from the reference height, or
        (when it has at least 2 valid neighbours) too far from their median.
        """
        extended = self._with_sentinel(estimate)
        out = extended[:-1]  # a view: NaNs written to out are seen by the neighbour lookup
        out[np.abs(out - z_ref) > self.max_reference_deviation] = np.nan
        # Cells that are already NaN stay NaN, so only the others are compared
        # with the median of their neighbours.
        cells = np.flatnonzero(np.isfinite(out))
        neighbours = extended[self.neighbour_rows[cells]]
        n_valid = np.isfinite(neighbours).sum(axis=1)
        step_ok = (np.abs(out[cells] - _nanmedian_rows(neighbours))
                   <= self.max_neighbour_step[cells])
        out[cells[(n_valid >= 2) & ~step_ok]] = np.nan
        return out.reshape(self.n_sectors, self.n_rings)

    def _line_estimates(self, seed_z: np.ndarray, seed_r: np.ndarray) -> np.ndarray:
        """Ground at the ring centres from one line z = a + b * r per sector.

        NaN where a sector has no acceptable line, or where the ring is more
        than line_max_extrapolation_m beyond the seeds that support the line.
        All sectors are fitted at once: in Z, R and ok, one row is one sector
        and one column is one ring.
        """
        cfg = self.ground
        estimate = np.full((self.n_sectors, self.n_rings), np.nan)
        ok = np.isfinite(seed_z) & np.isfinite(seed_r)  # cells with a usable seed
        rows = np.flatnonzero(ok.sum(axis=1) >= cfg.line_min_bins)
        if not rows.size:
            return estimate
        # Only the sectors with enough seeds can have a line.
        Z, R, ok = seed_z[rows], seed_r[rows], ok[rows]

        with np.errstate(invalid="ignore", divide="ignore"):
            a, b, alive = self._theil_sen_lines(Z, R, ok)
            a, b, alive = self._refit_lines(Z, R, ok, a, b, alive)

            # Quality of the final lines, measured on their inliers.
            inl = self._line_inliers(Z, R, ok, a, b)
            n = inl.sum(axis=1)
            residual = np.where(inl, Z - (a[:, None] + b[:, None] * R), 0.0)
            rmse = np.sqrt((residual * residual).sum(axis=1) / np.maximum(n, 1))
        alive &= (n >= cfg.line_min_bins) & (np.abs(b) <= cfg.max_slope) \
            & (rmse <= cfg.line_max_rmse_m)

        # Evaluate each accepted line at the ring centres close to its inliers.
        rc = self.ring_centres
        inl &= alive[:, None]
        lo = np.where(inl, R, np.inf).min(axis=1) - cfg.line_max_extrapolation_m
        hi = np.where(inl, R, -np.inf).max(axis=1) + cfg.line_max_extrapolation_m
        near = alive[:, None] & (rc >= lo[:, None]) & (rc <= hi[:, None])
        estimate[rows] = np.where(near, a[:, None] + b[:, None] * rc, np.nan)
        return estimate

    def _theil_sen_lines(self, Z: np.ndarray, R: np.ndarray, ok: np.ndarray):
        """Robust start lines: median pairwise slope b, then median intercept a.

        Returns a, b and alive (sectors with at least one usable pair of seeds).
        Called inside np.errstate, as NaN rows and zero divisions are expected.
        """
        # Rings without a seed in any of these sectors add nothing to a median.
        cols = np.flatnonzero(ok.any(axis=0))
        Zc, Rc, okc = Z[:, cols], R[:, cols], ok[:, cols]
        i, j = self._ring_pairs(len(cols))
        dr = Rc[:, j] - Rc[:, i]
        usable = okc[:, i] & okc[:, j] & (np.abs(dr) > 1e-6)
        b = _nanmedian_rows(np.where(usable, (Zc[:, j] - Zc[:, i]) / dr, np.nan))
        alive = usable.any(axis=1)
        a = _nanmedian_rows(np.where(okc, Zc - b[:, None] * Rc, np.nan))
        return a, b, alive

    def _refit_lines(self, Z: np.ndarray, R: np.ndarray, ok: np.ndarray,
                     a: np.ndarray, b: np.ndarray, alive: np.ndarray):
        """Refit each line by least squares on its inliers.

        Repeats up to line_iterations times, or until the inliers stop changing.
        A sector with too few inliers, or all inliers at the same range, is no
        longer alive and keeps its last line. Called inside np.errstate.
        """
        cfg = self.ground
        R0, Z0 = np.nan_to_num(R), np.nan_to_num(Z)
        inl = None
        for _ in range(cfg.line_iterations):
            previous, inl = inl, self._line_inliers(Z, R, ok, a, b)
            if previous is not None and np.array_equal(inl, previous):
                break  # same inliers give the same lines again: converged
            n = inl.sum(axis=1)
            r_spread = (np.where(inl, R, -np.inf).max(axis=1)
                        - np.where(inl, R, np.inf).min(axis=1))
            alive &= (n >= cfg.line_min_bins) & (r_spread >= 1e-6)
            # Least squares z = a + b r on the inliers (same as np.polyfit deg 1).
            w = inl.astype(float)
            n_safe = np.maximum(n, 1)
            r_mean = (w * R0).sum(axis=1) / n_safe
            z_mean = (w * Z0).sum(axis=1) / n_safe
            dr = np.where(inl, R - r_mean[:, None], 0.0)
            dz = np.where(inl, Z - z_mean[:, None], 0.0)
            b = np.where(alive, (dr * dz).sum(axis=1) / (dr * dr).sum(axis=1), b)
            a = np.where(alive, z_mean - b * r_mean, a)
        return a, b, alive

    def _line_inliers(self, Z: np.ndarray, R: np.ndarray, ok: np.ndarray,
                      a: np.ndarray, b: np.ndarray) -> np.ndarray:
        """Seeds within line_inlier_tol_m of their sector's line z = a + b r."""
        return ok & (np.abs(Z - (a[:, None] + b[:, None] * R)) <= self.ground.line_inlier_tol_m)

    def _ring_pairs(self, n: int) -> tuple[np.ndarray, np.ndarray]:
        """All index pairs i < j of n rings (cached, as n rarely changes between frames)."""
        if n not in self._ring_pair_cache:
            self._ring_pair_cache[n] = np.triu_indices(n, k=1)
        return self._ring_pair_cache[n]

    def _fill_gaps(self, estimate: np.ndarray, z_ref: float) -> np.ndarray:
        """Fill NaN cells with the mean of their valid neighbours, in passes.

        Each pass fills every empty cell that has a valid neighbour, using the
        values from before the pass. Only the still-empty cells are looked at.
        Cells still empty after max_fill_iterations passes get z_ref.
        """
        out = self._with_sentinel(estimate)
        missing = np.flatnonzero(~np.isfinite(out[:-1]))
        for _ in range(self.ground.max_fill_iterations):
            if not missing.size:
                break
            neighbours = out[self.neighbour_index[:, missing]]
            valid = np.isfinite(neighbours)
            n_valid = valid.sum(axis=0)
            fill = n_valid > 0
            if not fill.any():
                break
            total = np.where(valid, neighbours, 0.0).sum(axis=0)
            out[missing[fill]] = total[fill] / n_valid[fill]
            missing = missing[~fill]
        out[missing] = z_ref
        return out[:-1].reshape(self.n_sectors, self.n_rings)

    # --------------------------------------------------- stage 3: ground removal
    def _above_ground(self, z: np.ndarray, r: np.ndarray, angle: np.ndarray,
                      cell: np.ndarray, ground_map: np.ndarray):
        """Points with ground_threshold_m < height above ground <= max_object_height_m.

        Returns their indices (sorted by cell, stable) and their heights.
        """
        thr, max_h = self.ground.ground_threshold_m, self.ground.max_object_height_m

        # Shortcut: most points are clearly ground or clearly too high. The
        # interpolated ground of a point is a convex mix of the cells in its
        # 3x3 neighbourhood, so it lies in [lo, hi] of that neighbourhood. Only
        # the points these bounds can't decide need the exact interpolation.
        # The small margin covers floating point rounding, so the result is
        # identical.
        lo, hi = self._ground_bounds(ground_map)
        lo, hi = lo + (thr - _BOUND_MARGIN), hi + (max_h + _BOUND_MARGIN)
        maybe = np.flatnonzero((z > lo[cell]) & (z <= hi[cell]))

        sector, ring = np.divmod(cell[maybe], self.n_rings)
        height = z[maybe] - self._interpolated_ground(sector, ring, r[maybe], angle[maybe],
                                                      ground_map)
        selected = np.flatnonzero((height > thr) & (height <= max_h))

        # Keep the candidates sorted by cell (stable), as the reference pipeline
        # does: the cluster numbering, and hence the cone order, depends on it.
        selected = selected[np.argsort(cell[maybe[selected]], kind="stable")]
        return maybe[selected], height[selected]

    def _ground_bounds(self, ground_map: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Per cell (flat index): min / max ground over the cells that
        _interpolated_ground can mix for a point in that cell."""
        g = ground_map.ravel()
        if not self.ground.interpolate:
            return g, g
        neighbours = self._with_sentinel(ground_map)[self.neighbour_index]  # NaN beyond the ring ends
        return (np.fmin(g, np.fmin.reduce(neighbours, axis=0)),
                np.fmax(g, np.fmax.reduce(neighbours, axis=0)))

    def _interpolated_ground(self, sector: np.ndarray, ring: np.ndarray, r: np.ndarray,
                             angle: np.ndarray, ground_map: np.ndarray) -> np.ndarray:
        """Ground height [m] at each point, bilinear between sector and ring centres.

        With interpolate=False, simply the ground of the point's own cell.
        """
        if not self.ground.interpolate:
            return ground_map[sector, ring]

        # Along the range: the two ring centres around r, and the weight of the outer one.
        rc = self.ring_centres
        if len(rc) > 1:
            # r lies between rc[ring - 1] and rc[ring + 1], so this equals
            # np.searchsorted(rc, r), clipped to a valid pair.
            j = np.clip(ring + (r > rc[ring]), 1, len(rc) - 1)
            w_ring = np.clip((r - rc[j - 1]) / (rc[j] - rc[j - 1]), 0.0, 1.0)
            r0, r1 = j - 1, j
        else:
            r0 = r1 = ring
            w_ring = np.zeros(len(r))

        # Along the angle: the neighbouring sector on the point's side, and its
        # weight (0 at the centre of the point's own sector).
        offset = angle - self.sector_centres[sector]
        other = np.where(offset >= 0, sector + 1, sector - 1) % self.n_sectors
        w_sector = np.abs(offset) / (self.sector_half_widths[sector]
                                     + self.sector_half_widths[other])

        g_own = ground_map[sector, r0] * (1 - w_ring) + ground_map[sector, r1] * w_ring
        g_other = ground_map[other, r0] * (1 - w_ring) + ground_map[other, r1] * w_ring
        return g_own * (1 - w_sector) + g_other * w_sector

    # ---------------------------------------- stages 4-5: clustering, cone filter
    def _cone_centres(self, candidates: np.ndarray, height: np.ndarray) -> np.ndarray:
        """Centres (K, 3) of the candidate clusters that are cone-shaped."""
        cfg = self.cluster
        if len(candidates) == 0:
            return np.empty((0, 3))
        x, y, z = candidates[:, 0], candidates[:, 1], candidates[:, 2]
        labels = cluster_labels(x, y, np.hypot(x - cfg.origin_x, y - cfg.origin_y), cfg)

        # Sort the points by cluster, so that each cluster is one run.
        order = np.argsort(labels, kind="stable")
        starts, size = _runs(labels[order])
        xs, ys, zs, hs = x[order], y[order], z[order], height[order]

        def per_cluster(ufunc, values):
            return ufunc.reduceat(values, starts)

        cx = per_cluster(np.add, xs) / size
        cy = per_cluster(np.add, ys) / size
        cz = per_cluster(np.add, zs) / size
        footprint = np.hypot(per_cluster(np.maximum, xs) - per_cluster(np.minimum, xs),
                             per_cluster(np.maximum, ys) - per_cluster(np.minimum, ys))
        z_extent = per_cluster(np.maximum, zs) - per_cluster(np.minimum, zs)
        top = per_cluster(np.maximum, hs)  # highest point above ground
        rng = np.hypot(cx - cfg.origin_x, cy - cfg.origin_y)

        is_cone = ((footprint <= cfg.max_footprint_m)
                   & (z_extent <= cfg.max_z_extent_m)
                   & (top <= cfg.max_top_height_m)
                   & (size >= cfg.min_points_at(rng))
                   & (top >= cfg.min_top_height_m))
        return np.column_stack([cx, cy, cz])[is_cone]


# =============================================================================
# Clustering (stage 4)
# =============================================================================

# Shrinks the "certainly linked" cells a little, so that rounding in the cell
# index can never claim a link the exact distance test would refuse.
_CELL_MARGIN = 1.0 - 1e-6


def cluster_labels(x: np.ndarray, y: np.ndarray, r: np.ndarray,
                   cfg: ClusterConfig) -> np.ndarray:
    """Cluster label per point, numbered 0..k-1 in order of first appearance.

    Points i and j are linked when their XY distance is below eps(max(r_i, r_j));
    a cluster is a connected group of linked points.

    Testing every close pair is quadratic in the size of a dense blob (a wall,
    a person, a cone seen by many beams), so the pairs are found in two steps
    that give exactly the same clusters:

    1. Points in the same or a touching small cell are always linked, so whole
       cells are joined without looking at a single pair.
    2. Only pairs from different step-1 groups can still add a link, and only
       those are tested.
    """
    if len(x) == 0:
        return np.empty(0, dtype=np.intp)

    group, n_groups = _small_cell_groups(x, y, cfg.eps_min_m)  # step 1
    if n_groups > 1:                                            # step 2
        ga, gb = _cross_links(x, y, cfg.eps_at(r) ** 2, group, n_groups, cfg.eps_max_m)
        if len(ga):
            group = connected_components(n_groups, ga, gb)[group]
            n_groups = int(group.max()) + 1
    return _number_by_first_point(group, n_groups)


def _small_cell_groups(x: np.ndarray, y: np.ndarray, eps_min: float) -> tuple[np.ndarray, int]:
    """Step 1: group label per point, joining all points of touching small cells.

    Two points in the same or touching cells of side eps_min / (2 sqrt 2) are
    less than 2 sqrt 2 * side = eps_min apart, so they are always linked.
    Returns the labels and the number of groups.
    """
    key, width = _cell_keys(x, y, eps_min / (2.0 * np.sqrt(2.0)) * _CELL_MARGIN)
    order = np.argsort(key, kind="stable")
    key = key[order]
    start, size = _runs(key)
    cells = key[start]
    # Every pair of touching occupied cells (once, via the 4 forward neighbours).
    a, b = [], []
    for offset in _forward(width):
        pos, hit = _lookup(cells, cells + offset)
        a.append(np.flatnonzero(hit))
        b.append(pos[hit])
    cell_group = connected_components(len(cells), np.concatenate(a), np.concatenate(b))
    group = np.empty(len(x), dtype=np.intp)
    group[order] = np.repeat(cell_group, size)
    return group, int(cell_group.max()) + 1


def _cross_links(x: np.ndarray, y: np.ndarray, eps2: np.ndarray, group: np.ndarray,
                 n_groups: int, cell_side: float) -> tuple[np.ndarray, np.ndarray]:
    """Step 2: group pairs (a, b) with at least one linked pair of points between them.

    Points are hashed into square cells of side eps_max_m, so any linked pair
    lies in the same or an adjacent cell, and sorted by (cell, group). A "run"
    is the points of one group in one cell; only runs of different groups are
    paired, each unordered pair of neighbouring cells once (the cell itself
    plus 4 of its 8 neighbours).
    """
    key, width = _cell_keys(x, y, cell_side)
    key = key * n_groups + group
    order = np.argsort(key, kind="stable")
    key = key[order]
    run_start, run_size = _runs(key)                   # runs of points
    run_cell, run_group = np.divmod(key[run_start], n_groups)
    cell_start, cell_size = _runs(run_cell)            # cells = runs of runs
    cells = run_cell[cell_start]
    n_runs = len(run_start)

    # Per run, 5 ranges of partner runs: the later runs of its own cell, and
    # all runs of the 4 forward neighbour cells.
    partner_first = np.empty((n_runs, 5), dtype=np.intp)
    partner_count = np.empty((n_runs, 5), dtype=np.intp)
    partner_first[:, 0] = np.arange(1, n_runs + 1)
    partner_count[:, 0] = np.repeat(cell_start + cell_size, cell_size) - partner_first[:, 0]
    for k, offset in enumerate(_forward(width), start=1):
        pos, hit = _lookup(cells, cells + offset)
        partner_first[:, k] = np.repeat(cell_start[pos], cell_size)
        partner_count[:, k] = np.repeat(np.where(hit, cell_size[pos], 0), cell_size)
    run_a = np.repeat(np.arange(n_runs), partner_count.sum(axis=1))
    run_b = _ranges(partner_first.ravel(), partner_count.ravel())
    different = run_group[run_a] != run_group[run_b]
    run_a, run_b = run_a[different], run_b[different]
    if not len(run_a):
        return run_a, run_b

    # Every point of run a against every point of run b (positions in the sorted order).
    points_a = _ranges(run_start[run_a], run_size[run_a])
    n_b = np.repeat(run_size[run_b], run_size[run_a])
    pi = np.repeat(points_a, n_b)
    pj = _ranges(np.repeat(run_start[run_b], run_size[run_a]), n_b)
    xs, ys, eps2_sorted = x[order], y[order], eps2[order]
    d2 = (xs[pi] - xs[pj]) ** 2 + (ys[pi] - ys[pj]) ** 2
    # eps grows with range, so eps(max(r_i, r_j)) is the larger of the two eps.
    linked = d2 < np.maximum(eps2_sorted[pi], eps2_sorted[pj])
    sorted_group = group[order]
    return sorted_group[pi[linked]], sorted_group[pj[linked]]


def _number_by_first_point(group: np.ndarray, n_groups: int) -> np.ndarray:
    """Renumber group labels 0..k-1 in order of each group's first point."""
    n = len(group)
    first = np.empty(n_groups, dtype=np.intp)
    first[group[::-1]] = np.arange(n - 1, -1, -1)  # repeated index: the last write wins
    rank = np.empty(n_groups, dtype=np.intp)
    rank[np.argsort(first)] = np.arange(n_groups)
    return rank[group]


def connected_components(n: int, i: np.ndarray, j: np.ndarray) -> np.ndarray:
    """Component label per node, numbered 0..k-1 in order of first appearance.

    Vectorised union-find over the edges (i, j): hook roots together, then
    compress paths, until every edge lies inside one tree.
    """
    parent = np.arange(n)
    while len(i):
        ri, rj = parent[i], parent[j]
        apart = ri != rj
        if not apart.any():
            break
        # Edges inside one tree stay inside it, so they are dropped for good.
        i, j, ri, rj = i[apart], j[apart], ri[apart], rj[apart]
        # Hook each edge's larger root onto its smaller root, then compress paths.
        lo = np.minimum(ri, rj)
        np.minimum.at(parent, ri, lo)
        np.minimum.at(parent, rj, lo)
        while True:
            nxt = parent[parent]
            if np.array_equal(nxt, parent):
                break
            parent = nxt
    # Every node now points at the smallest node of its component.
    return (np.cumsum(parent == np.arange(n)) - 1)[parent]


def _cell_keys(x: np.ndarray, y: np.ndarray, side: float) -> tuple[np.ndarray, int]:
    """Row-major key of each point's square cell, and the key width of one row.

    Indices start at 1 and a row is one cell wider than needed on both sides,
    so key + dx * width + dy is the key of the neighbour (dx, dy) and never the
    key of a cell in another row.
    """
    cx = np.floor(x / side).astype(np.int64)
    cy = np.floor(y / side).astype(np.int64)
    cx -= cx.min() - 1
    cy -= cy.min() - 1
    width = int(cy.max()) + 2
    return cx * width + cy, width


def _forward(width: int) -> tuple[int, int, int, int]:
    """Key offsets of 4 of the 8 neighbours (the other 4 see this cell as theirs)."""
    return 1, width - 1, width, width + 1


def _lookup(sorted_keys: np.ndarray, wanted: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Position of each wanted key in sorted_keys, and whether it is there at all."""
    pos = np.minimum(np.searchsorted(sorted_keys, wanted), len(sorted_keys) - 1)
    return pos, sorted_keys[pos] == wanted


# =============================================================================
# Array helpers
# =============================================================================

def _bin_index(values: np.ndarray, edges: np.ndarray, step: float, start: float) -> np.ndarray:
    """np.searchsorted(edges, values, 'right') - 1 via division, for start <= values < edges[-1].

    The division guess is off by at most one bin at an edge (floating point,
    or the narrower last bin), so it is corrected against the real edges.
    It lies in [0, n]: edges[b] always exists, and values < edges[-1] brings a
    guess of n back to n - 1.
    """
    b = ((values - start) / step if start else values / step).astype(np.intp)
    b = b - (values < edges[b])
    return b + (values >= edges[1:][b])


def _runs(sorted_values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Start and length of every run of equal values in a sorted, non-empty array."""
    start = np.flatnonzero(sorted_values[1:] != sorted_values[:-1]) + 1
    start = np.concatenate(([0], start))
    return start, np.diff(start, append=len(sorted_values))


def _ranges(start: np.ndarray, count: np.ndarray) -> np.ndarray:
    """arange(start[k], start[k] + count[k]) for every k, concatenated."""
    end = np.cumsum(count)
    return np.repeat(start - (end - count), count) + np.arange(end[-1] if len(end) else 0)


def _nanmedian_rows(a: np.ndarray) -> np.ndarray:
    """np.nanmedian(a, axis=1) of a 2-D array without its overhead / warnings.

    NaN for a row without a finite value, and for every row if a has no columns
    (e.g. no ring pairs in a grid with one ring).
    """
    if a.shape[1] == 0:
        return np.full(a.shape[0], np.nan)
    n = np.isfinite(a).sum(axis=1)
    s = np.sort(a, axis=1)  # NaNs sort last
    rows = np.arange(len(a))
    # n == 0 picks s[:, 0] twice, which is then a NaN.
    return 0.5 * (s[rows, np.maximum(n - 1, 0) // 2] + s[rows, n // 2])


# =============================================================================
# CSV input / output and main (no ROS 2 needed)
# =============================================================================

# Detection settings. Unset fields use the same defaults as the v4 ROS 2 node.
# Example: PolarGridConfig(max_radius_m=25.0), GroundConfig(method="lowest")
GRID_CONFIG = PolarGridConfig()
GROUND_CONFIG = GroundConfig()
CLUSTER_CONFIG = ClusterConfig()


def load_xyz_csv(path: str | Path) -> np.ndarray:
    """Read x,y,z by header name and return an (N, 3) array in the original row order."""
    path = Path(path)
    points = []
    # utf-8-sig reads both plain UTF-8 and UTF-8 with a BOM.
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        missing = {"x", "y", "z"} - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path.name}: CSV is missing required columns: {', '.join(sorted(missing))}")
        for row in reader:
            try:
                points.append([float(row[name]) for name in ("x", "y", "z")])
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"{path.name}:{reader.line_num}: x, y and z must be numbers"
                ) from exc
    return np.asarray(points, dtype=float).reshape(-1, 3)


def save_xyz_csv(path: str | Path, xyz: np.ndarray) -> None:
    """Save candidate points or cone centres as an x,y,z CSV. Writes the header even if empty."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, np.asarray(xyz, dtype=float).reshape(-1, 3),
               delimiter=",", header="x,y,z", comments="")


def main() -> None:
    input_path = HERE / INPUT_FILENAME
    xyz = load_xyz_csv(input_path)
    pipeline = FastPipeline(GRID_CONFIG, GROUND_CONFIG, CLUSTER_CONFIG)

    started = time.perf_counter()
    try:
        candidates, cones = pipeline(xyz)
    except ValueError as exc:
        # Like the original node, a frame whose ground cannot be estimated gives empty results.
        print(f"Skipping frame: {exc}")
        candidates = cones = np.empty((0, 3))
    elapsed_ms = 1e3 * (time.perf_counter() - started)

    cones_path = OUTPUT_DIRECTORY / f"{input_path.stem}_cones.csv"
    candidates_path = OUTPUT_DIRECTORY / f"{input_path.stem}_candidates.csv"
    save_xyz_csv(cones_path, cones)
    save_xyz_csv(candidates_path, candidates)

    print(f"Input: {input_path}")
    print(f"{len(xyz)} points -> {len(candidates)} candidates -> {len(cones)} cones")
    print(f"Detection time: {elapsed_ms:.1f} ms")
    print(f"Cone centres: {cones_path}")
    print(f"Candidates: {candidates_path}")


if __name__ == "__main__":
    main()
