"""Pure NumPy 2.5D rolling local traversability state-machine engine (v5).

Maintains a 10 m x 10 m robot-centered rolling grid (0.10 m resolution) in
``nav_odom`` XY with gravity-leveled Z using an explicit 4-state dual-sensor
machine (``UNKNOWN``, ``GROUND``, ``OBSTACLE``, ``DYNAMIC_OBSTACLE``):

- **Monotonic grid clock**: ``eff_ns = max(stamp_ns, latest_ns)`` prevents
  inter-sensor timestamp offsets (e.g. live +104 ms RGB-D vs LiDAR) from
  regressing cell ages.
- **Dual-sensor corroboration (no hard zone bias)**:
  - Each LiDAR frame updates a world-anchored spherical range map ``(el, az)``
    from ``lidar_origin`` (zero rotation/translation parallax).
  - High RGB-D points (``el >= -2.0 deg`` inside JT128's dense FOV) require
    3D spherical LiDAR corroboration; uncorroborated points (e.g. blue-sky
    stereo mismatches, glare ghosts) are dropped so the cell stays ``UNKNOWN``.
  - Low RGB-D points (``el < -2.0 deg``, below JT128's near-ground FOV) rely
    directly on RGB-D for dense ground, curbs, steps, and low obstacles.
- **Three obstacle detection paths** (Z-distribution shape, no single-point
  ``max_z`` veto):
  1. Low RGB-D vertical obstacle (``el < -2.0 deg``).
  2. High RGB-D + LiDAR corroborated vertical obstacle (``el >= -2.0 deg``).
  3. LiDAR-only 360-degree vertical obstacle.
  Plus geometric terrain obstacles on ``ground_z`` (3x3 plane slope > 22 deg
  or 1..2 cell height jump >= 0.10 m).
- **Asymmetric state transitions** (only ``DYNAMIC_OBSTACLE`` uses time fading):
  - ``UNKNOWN -> GROUND``: 2 consistent clean RGB-D ground frames & flat terrain
    (no time fading; persists until rolling out of the 10 m x 10 m window).
  - ``UNKNOWN -> OBSTACLE``: any of the 3 obstacle paths or terrain step/slope.
  - ``OBSTACLE -> GROUND``: 2 consistent clean RGB-D ground frames (e.g. when a
    standing person or parked car leaves).
  - ``GROUND -> DYNAMIC_OBSTACLE``: any obstacle path on confirmed ``GROUND``
    (fades back to ``GROUND`` after ``dyn_ttl_s = 0.5 s`` or immediately on
    clean RGB-D ground).
  - ``DYNAMIC_OBSTACLE -> OBSTACLE``: ONLY when RGB-D-participating obstacle
    paths (Path 1 or Path 2) sustain continuously for ``rgbd_dyn_promote_s``
    (2.0 s), e.g. a car parking on road. LiDAR-only (Path 3) never permanently
    locks ``GROUND`` behind/beside the robot.
"""
from __future__ import annotations

import math
import time
import numpy as np

UNKNOWN = np.uint8(0)
GROUND = np.uint8(1)
OBSTACLE = np.uint8(2)


def _dilate3x3(mask: np.ndarray) -> np.ndarray:
    """3x3 binary dilation with a full square kernel (pure NumPy)."""
    p = np.pad(mask, 1, mode='constant', constant_values=False)
    return (
        p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:] |
        p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:] |
        p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:]
    )


def _erode3x3(mask: np.ndarray) -> np.ndarray:
    """3x3 binary erosion with a full square kernel (pure NumPy)."""
    p = np.pad(mask, 1, mode='constant', constant_values=False)
    return (
        p[:-2, :-2] & p[:-2, 1:-1] & p[:-2, 2:] &
        p[1:-1, :-2] & p[1:-1, 1:-1] & p[1:-1, 2:] &
        p[2:, :-2] & p[2:, 1:-1] & p[2:, 2:]
    )


def _close3x3(mask: np.ndarray) -> np.ndarray:
    """3x3 morphological closing: bridges 1-cell gaps without inflating width."""
    return _erode3x3(_dilate3x3(mask))


def _min_valid_3x3(values: np.ndarray, valid: np.ndarray) -> np.ndarray:
    """3x3 neighborhood minimum over valid cells (returns +inf where no valid cell)."""
    v = np.where(valid, values, np.inf)
    p = np.pad(v, 1, mode='constant', constant_values=np.inf)
    out = np.minimum(p[:-2, :-2], p[:-2, 1:-1])
    out = np.minimum(out, p[:-2, 2:])
    out = np.minimum(out, p[1:-1, :-2])
    out = np.minimum(out, p[1:-1, 1:-1])
    out = np.minimum(out, p[1:-1, 2:])
    out = np.minimum(out, p[2:, :-2])
    out = np.minimum(out, p[2:, 1:-1])
    out = np.minimum(out, p[2:, 2:])
    return out


def _box_sum_batch(arr: np.ndarray, radius: int) -> np.ndarray:
    """Exact (2*radius+1)x(2*radius+1) separable window sum over (C, H, W)."""
    c, h, w = arr.shape
    pad = np.zeros((c, h + 2 * radius, w + 2 * radius), dtype=arr.dtype)
    pad[:, radius:radius + h, radius:radius + w] = arr
    tmp = pad[:, :h, :].copy()
    for k in range(1, 2 * radius + 1):
        tmp += pad[:, k:k + h, :]
    out = tmp[:, :, :w].copy()
    for k in range(1, 2 * radius + 1):
        out += tmp[:, :, k:k + w]
    return out


def _shift_slices(size: int, delta: int) -> tuple[slice, slice]:
    """Return (dst_slice, src_slice) for shifting a 1D array by +delta origin cells."""
    if delta >= 0:
        return slice(0, size - delta), slice(delta, size)
    return slice(-delta, size), slice(0, size + delta)


class Traversability25DGrid:
    """Rolling 2.5D dual-sensor 4-state local traversability grid (v5)."""

    def __init__(
        self,
        grid_size_m: float = 10.0,
        resolution: float = 0.10,
        # Sensor range bounds (metres from sensor origin)
        lidar_range_min: float = 0.45,
        lidar_range_max: float = 8.0,
        rgbd_range_min: float = 0.25,
        rgbd_range_max: float = 4.2,
        # Robot body box filter in IMU/base_link frame (CAD: X=[-0.417,+0.204], Y=[+-0.187])
        body_front_m: float = 0.26,
        body_rear_m: float = 0.48,
        body_half_width_m: float = 0.24,
        # LiDAR 3D spherical corroboration for high RGB-D points
        lidar_verify_el_deg: float = -2.0,
        sphere_bin_deg: float = 1.5,
        lidar_match_tol_m: float = 0.30,
        lidar_fresh_ttl_s: float = 0.50,
        # Loose outer Z guard around lidar_origin_z
        nominal_lidar_height_m: float = 0.44,
        z_outer_below_m: float = 2.5,
        z_outer_above_m: float = 2.0,
        # Ground Z-distribution estimation parameters
        ground_quantile: float = 0.20,
        ground_alpha: float = 0.35,
        min_ground_points: int = 2,
        ground_confirm_frames: int = 2,
        obstacle_confirm_frames: int = 2,
        obs_confirm_ttl_s: float = 0.35,
        max_ground_spread_m: float = 0.08,
        # Geometric terrain traversability: slope angle + short-range height jump
        max_slope_deg: float = 22.0,
        slope_window_radius: int = 1,
        slope_min_cells: int = 5,
        step_height_m: float = 0.10,
        step_span_cells: tuple[int, ...] = (1,),
        # Above-surface vertical obstacle & dynamic state parameters
        dyn_min_z: float = 0.15,
        dyn_max_z: float = 0.70,
        dyn_min_points: int = 3,
        dyn_ttl_s: float = 0.50,
        rgbd_dyn_promote_s: float = 2.0,
    ) -> None:
        if grid_size_m <= 0.0 or resolution <= 0.0:
            raise ValueError('grid_size_m and resolution must be positive')
        self.grid_size_m = float(grid_size_m)
        self.resolution = float(resolution)
        self.grid_cells = int(round(self.grid_size_m / self.resolution))
        if self.grid_cells < 4:
            raise ValueError('grid must have at least 4 cells per side')

        self.lidar_range_min = float(lidar_range_min)
        self.lidar_range_max = float(lidar_range_max)
        self.rgbd_range_min = float(rgbd_range_min)
        self.rgbd_range_max = float(rgbd_range_max)

        self.body_front_m = float(body_front_m)
        self.body_rear_m = float(body_rear_m)
        self.body_half_width_m = float(body_half_width_m)

        self.lidar_verify_el_deg = float(lidar_verify_el_deg)
        self.lidar_verify_el_rad = math.radians(self.lidar_verify_el_deg)
        self.sphere_bin_deg = float(sphere_bin_deg)
        self.sphere_bin_rad = math.radians(self.sphere_bin_deg)
        self.el_min_rad = math.radians(-15.0)
        self.el_max_rad = math.radians(75.0)
        self.n_el = int(math.ceil((self.el_max_rad - self.el_min_rad) / self.sphere_bin_rad))
        self.n_az = int(math.ceil(2.0 * math.pi / self.sphere_bin_rad))
        self.lidar_match_tol_m = float(lidar_match_tol_m)
        self.lidar_fresh_ttl_ns = int(round(float(lidar_fresh_ttl_s) * 1e9))

        self.nominal_lidar_height_m = float(nominal_lidar_height_m)
        self.z_outer_below_m = float(z_outer_below_m)
        self.z_outer_above_m = float(z_outer_above_m)

        self.ground_quantile = float(ground_quantile)
        self.ground_alpha = float(ground_alpha)
        self.min_ground_points = int(min_ground_points)
        self.ground_confirm_frames = int(ground_confirm_frames)
        self.obstacle_confirm_frames = max(1, int(obstacle_confirm_frames))
        self.obs_confirm_ttl_ns = int(round(float(obs_confirm_ttl_s) * 1e9))
        self.max_ground_spread_m = float(max_ground_spread_m)

        self.max_slope_deg = float(max_slope_deg)
        self._max_slope_tan2 = math.tan(math.radians(self.max_slope_deg)) ** 2
        self.slope_window_radius = int(slope_window_radius)
        self.slope_min_cells = int(slope_min_cells)
        self.step_height_m = float(step_height_m)
        self.step_span_cells = tuple(int(s) for s in step_span_cells if int(s) >= 1)

        self.dyn_min_z = float(dyn_min_z)
        self.dyn_max_z = float(dyn_max_z)
        self.dyn_min_points = int(dyn_min_points)
        self.dyn_ttl_ns = int(round(float(dyn_ttl_s) * 1e9))
        self.rgbd_dyn_promote_ns = int(round(float(rgbd_dyn_promote_s) * 1e9))

        # Rolling window origin in integer grid indices (bottom-left cell)
        self.origin_ix: int | None = None
        self.origin_iy: int | None = None
        self.shift_count: int = 0
        self.latest_ns: int = 0

        # World-anchored LiDAR 3D spherical range map (nav_odom frame)
        self.lidar_sphere_origin: np.ndarray | None = None
        self.lidar_sphere_stamp_ns: int = -1
        self.lidar_min_r = np.full((self.n_el, self.n_az), np.inf, dtype=np.float32)
        self.lidar_max_r = np.zeros((self.n_el, self.n_az), dtype=np.float32)

        # Informational display reference Z (never used for gating)
        self.z_ref: float | None = None

        # Precomputed local grid coordinates for vectorized 3x3 slope plane fitting
        n = self.grid_cells
        coords = (np.arange(n, dtype=np.float64) - 0.5 * n) * self.resolution
        gx, gy = np.meshgrid(coords, coords, indexing='ij')
        self._gx = gx
        self._gy = gy
        self._gxx = gx * gx
        self._gyy = gy * gy
        self._gxy = gx * gy
        self._slope_stack = np.empty((9, n, n), dtype=np.float64)

        self._terrain_dirty: bool = True
        self._cached_terrain_bad = np.zeros((n, n), dtype=bool)
        self._cached_steep = np.zeros((n, n), dtype=bool)
        self._cached_jump = np.zeros((n, n), dtype=bool)
        self._version: int = 0
        self._cache_key: tuple[int, int] | None = None
        self._cache_masks: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None

        # Runtime telemetry
        self.last_source: str = ''
        self.last_input_points: int = 0
        self.last_filtered_points: int = 0
        self.last_update_ms: float = 0.0
        self.rgbd_high_total: int = 0
        self.rgbd_high_rejected: int = 0
        self.dyn_promoted_count: int = 0
        self.obs_to_gnd_count: int = 0

        self._reset_arrays()

    def _reset_arrays(self) -> None:
        n = self.grid_cells
        self.state = np.full((n, n), UNKNOWN, dtype=np.uint8)
        self.ground_z = np.full((n, n), np.nan, dtype=np.float64)
        self.ground_streak = np.zeros((n, n), dtype=np.uint16)
        self.obs_streak = np.zeros((n, n), dtype=np.uint16)
        self.obs_last_ns = np.full((n, n), -1, dtype=np.int64)
        self.dyn_stamp_ns = np.full((n, n), -1, dtype=np.int64)
        self.rgbd_dyn_start_ns = np.full((n, n), -1, dtype=np.int64)
        self.rgbd_dyn_last_ns = np.full((n, n), -1, dtype=np.int64)
        self.obs_source = np.zeros((n, n), dtype=np.uint8)
        self._terrain_dirty = True
        self._cached_terrain_bad.fill(False)
        self._cached_steep.fill(False)
        self._cached_jump.fill(False)
        self._cache_key = None

    def _recenter(self, robot_x: float, robot_y: float) -> None:
        half = self.grid_cells // 2
        target_ix = int(math.floor(robot_x / self.resolution)) - half
        target_iy = int(math.floor(robot_y / self.resolution)) - half
        if self.origin_ix is None:
            self.origin_ix = target_ix
            self.origin_iy = target_iy
            return

        dx = target_ix - self.origin_ix
        dy = target_iy - self.origin_iy
        if dx == 0 and dy == 0:
            return

        self.origin_ix = target_ix
        self.origin_iy = target_iy
        self.shift_count += 1
        self._terrain_dirty = True

        n = self.grid_cells
        if abs(dx) >= n or abs(dy) >= n:
            self._reset_arrays()
            return

        dst_x, src_x = _shift_slices(n, dx)
        dst_y, src_y = _shift_slices(n, dy)

        def _shift(arr: np.ndarray, fill_val):
            out = np.full((n, n), fill_val, dtype=arr.dtype)
            out[dst_x, dst_y] = arr[src_x, src_y]
            return out

        self.state = _shift(self.state, UNKNOWN)
        self.ground_z = _shift(self.ground_z, np.nan)
        self.ground_streak = _shift(self.ground_streak, 0)
        self.obs_streak = _shift(self.obs_streak, 0)
        self.obs_last_ns = _shift(self.obs_last_ns, -1)
        self.dyn_stamp_ns = _shift(self.dyn_stamp_ns, -1)
        self.rgbd_dyn_start_ns = _shift(self.rgbd_dyn_start_ns, -1)
        self.rgbd_dyn_last_ns = _shift(self.rgbd_dyn_last_ns, -1)
        self.obs_source = _shift(self.obs_source, 0)

    def _update_lidar_sphere(
        self, pts_nav: np.ndarray, lidar_origin_nav: np.ndarray, eff_ns: int
    ) -> None:
        vec = pts_nav - lidar_origin_nav
        r_xy = np.hypot(vec[:, 0], vec[:, 1])
        r = np.hypot(r_xy, vec[:, 2]).astype(np.float32)
        el = np.arctan2(vec[:, 2], np.maximum(r_xy, 1e-6))
        az = np.arctan2(vec[:, 1], vec[:, 0]) + math.pi
        in_el = (el >= self.el_min_rad) & (el < self.el_max_rad) & (r >= 0.30)
        if not np.any(in_el):
            return
        eb = np.floor((el[in_el] - self.el_min_rad) / self.sphere_bin_rad).astype(np.intp)
        ab = np.floor(az[in_el] / self.sphere_bin_rad).astype(np.intp) % self.n_az
        rr = r[in_el]
        self.lidar_min_r.fill(np.inf)
        self.lidar_max_r.fill(0.0)
        np.minimum.at(self.lidar_min_r, (eb, ab), rr)
        np.maximum.at(self.lidar_max_r, (eb, ab), rr)
        self.lidar_sphere_origin = lidar_origin_nav.copy()
        self.lidar_sphere_stamp_ns = eff_ns

    def _verify_high_rgbd_with_lidar(
        self, pts_nav: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """Corroborate high RGB-D points (el >= lidar_verify_el) against LiDAR sphere.

        Fast path checks the center (el, az) bin first (~90% hit rate), and only
        evaluates the remaining 8 angular neighbors on unmatched points.
        """
        vec = pts_nav - self.lidar_sphere_origin
        r_xy = np.hypot(vec[:, 0], vec[:, 1])
        r = np.hypot(r_xy, vec[:, 2]).astype(np.float32)
        el = np.arctan2(vec[:, 2], np.maximum(r_xy, 1e-6))
        is_high = el >= self.lidar_verify_el_rad
        n_high = int(np.count_nonzero(is_high))
        if n_high == 0:
            return np.ones(len(pts_nav), dtype=bool), is_high

        self.rgbd_high_total += n_high
        az = np.arctan2(vec[is_high, 1], vec[is_high, 0]) + math.pi
        eb = np.floor((el[is_high] - self.el_min_rad) / self.sphere_bin_rad).astype(np.intp)
        ab = np.floor(az / self.sphere_bin_rad).astype(np.intp) % self.n_az
        rh = r[is_high]
        valid_eb = (eb >= 0) & (eb < self.n_el)
        confirmed = np.zeros(n_high, dtype=bool)
        if np.any(valid_eb):
            v_idx = np.flatnonzero(valid_eb)
            eb_v = eb[v_idx]
            ab_v = ab[v_idx]
            rh_v = rh[v_idx]
            tol = np.float32(self.lidar_match_tol_m)
            min_r = self.lidar_min_r
            max_r = self.lidar_max_r
            n_el = self.n_el
            n_az = self.n_az

            # Center bin first
            mr = min_r[eb_v, ab_v]
            xr = max_r[eb_v, ab_v]
            ok = (xr > 0.0) & (rh_v >= mr - tol) & (rh_v <= xr + tol)
            confirmed[v_idx[ok]] = True

            # Only check 8 angular neighbors on points that missed the center bin
            rem = np.flatnonzero(~ok)
            if len(rem):
                eb_r = eb_v[rem]
                ab_r = ab_v[rem]
                rh_r = rh_v[rem]
                ok_r = np.zeros(len(rem), dtype=bool)
                for de in (-1, 0, 1):
                    e2 = np.clip(eb_r + de, 0, n_el - 1)
                    for da in (-1, 0, 1):
                        if de == 0 and da == 0:
                            continue
                        a2 = (ab_r + da) % n_az
                        mr2 = min_r[e2, a2]
                        xr2 = max_r[e2, a2]
                        ok_r |= (xr2 > 0.0) & (rh_r >= mr2 - tol) & (rh_r <= xr2 + tol)
                confirmed[v_idx[rem[ok_r]]] = True

        self.rgbd_high_rejected += int(np.count_nonzero(~confirmed))
        keep = np.ones(len(pts_nav), dtype=bool)
        keep[is_high] = confirmed
        return keep, is_high

    def _update_info_z_ref(self, lidar_origin_z: float) -> None:
        c = self.grid_cells // 2
        r = max(1, int(round(1.5 / self.resolution)))
        sub_st = self.state[max(0, c - r):c + r + 1, max(0, c - r):c + r + 1]
        sub_gz = self.ground_z[max(0, c - r):c + r + 1, max(0, c - r):c + r + 1]
        ok = (sub_st == GROUND) & np.isfinite(sub_gz)
        if int(np.count_nonzero(ok)) >= 5:
            self.z_ref = float(np.median(sub_gz[ok]))
        else:
            self.z_ref = float(lidar_origin_z - self.nominal_lidar_height_m)

    def update(
        self,
        source: str,
        points: np.ndarray,
        robot_xy: tuple[float, float] | np.ndarray,
        robot_yaw: float,
        lidar_origin_z: float,
        now_ns: int,
        sensor_origin: tuple[float, float, float] | np.ndarray | None = None,
    ) -> dict:
        """Ingest one LiDAR or RGB-D frame in nav_odom XY + gravity-leveled Z."""
        started = time.perf_counter()
        if source not in ('lidar', 'rgbd'):
            raise ValueError(f'Unknown sensor source: {source!r} (expected "lidar" or "rgbd")')

        eff_ns = max(int(now_ns), self.latest_ns)
        self.latest_ns = eff_ns

        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        yaw = float(robot_yaw)
        lidar_z = float(lidar_origin_z)
        self._recenter(rx, ry)

        pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        n_input = len(pts)
        self.last_source = source
        self.last_input_points = n_input

        if n_input == 0:
            self.last_filtered_points = 0
            self._update_info_z_ref(lidar_z)
            self._version += 1
            self._cache_key = None
            self.last_update_ms = (time.perf_counter() - started) * 1000.0
            return {'source': source, 'input_points': 0, 'filtered_points': 0, 'update_ms': self.last_update_ms}

        if sensor_origin is None:
            s_orig = np.array([rx, ry, lidar_z], dtype=np.float64)
        else:
            s_orig = np.asarray(sensor_origin, dtype=np.float64).reshape(3)

        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2]
        finite = np.isfinite(px) & np.isfinite(py) & np.isfinite(pz)

        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        drx = px - rx
        dry = py - ry
        bx = cos_y * drx + sin_y * dry
        by = -sin_y * drx + cos_y * dry
        outside_body = ~(
            (bx >= -self.body_rear_m) & (bx <= self.body_front_m) &
            (by >= -self.body_half_width_m) & (by <= self.body_half_width_m)
        )

        # LiDAR updates its full 360 spherical range map BEFORE 10m grid crop
        # so distant walls/trees still prove empty air in front of them.
        if source == 'lidar':
            valid_sphere = finite & outside_body
            if np.any(valid_sphere):
                self._update_lidar_sphere(pts[valid_sphere], s_orig, eff_ns)
            r_min, r_max = self.lidar_range_min, self.lidar_range_max
        else:
            r_min, r_max = self.rgbd_range_min, self.rgbd_range_max

        dsx = px - s_orig[0]
        dsy = py - s_orig[1]
        dsz = pz - s_orig[2]
        dist2 = dsx * dsx + dsy * dsy + dsz * dsz
        in_range = (dist2 >= r_min * r_min) & (dist2 <= r_max * r_max)
        in_outer_z = (pz >= lidar_z - self.z_outer_below_m) & (pz <= lidar_z + self.z_outer_above_m)

        inv_res = 1.0 / self.resolution
        ix_all = np.floor(px * inv_res).astype(np.int64) - self.origin_ix
        iy_all = np.floor(py * inv_res).astype(np.int64) - self.origin_iy
        n = self.grid_cells
        in_grid = (ix_all >= 0) & (ix_all < n) & (iy_all >= 0) & (iy_all < n)

        keep = finite & in_range & in_outer_z & outside_body & in_grid
        if not np.any(keep):
            self.last_filtered_points = 0
            self._update_info_z_ref(lidar_z)
            self._version += 1
            self._cache_key = None
            self.last_update_ms = (time.perf_counter() - started) * 1000.0
            return {'source': source, 'input_points': n_input, 'filtered_points': 0, 'update_ms': self.last_update_ms}

        pts_k = pts[keep]
        ix = ix_all[keep]
        iy = iy_all[keep]
        is_high_k = np.zeros(len(pts_k), dtype=bool)

        # High RGB-D points (el >= lidar_verify_el_deg) require LiDAR 3D corroboration
        if (
            source == 'rgbd'
            and self.lidar_sphere_origin is not None
            and self.lidar_sphere_stamp_ns >= 0
            and (eff_ns - self.lidar_sphere_stamp_ns) <= self.lidar_fresh_ttl_ns
        ):
            ver_keep, is_high_all = self._verify_high_rgbd_with_lidar(pts_k)
            if not np.any(ver_keep):
                self.last_filtered_points = 0
                self._update_info_z_ref(lidar_z)
                self._version += 1
                self._cache_key = None
                self.last_update_ms = (time.perf_counter() - started) * 1000.0
                return {'source': source, 'input_points': n_input, 'filtered_points': 0, 'update_ms': self.last_update_ms}
            pts_k = pts_k[ver_keep]
            ix = ix[ver_keep]
            iy = iy[ver_keep]
            is_high_k = is_high_all[ver_keep]

        pz_k = pts_k[:, 2]
        n_filtered = len(pz_k)
        self.last_filtered_points = n_filtered
        cell_idx = (ix * n + iy).astype(np.intp)

        # Single radix-like sort by (cell_idx, pz)
        z_min = float(pz_k.min())
        z_q = np.clip(np.round((pz_k - z_min) * 10000.0), 0.0, 4294967295.0).astype(np.uint64)
        packed = (cell_idx.astype(np.uint64) << np.uint64(32)) | z_q
        order = np.argsort(packed)
        s_cell = cell_idx[order]
        s_z = pz_k[order]
        s_high = is_high_k[order]

        change = np.empty(len(s_cell), dtype=bool)
        change[0] = True
        change[1:] = s_cell[1:] != s_cell[:-1]
        starts = np.flatnonzero(change)
        ends = np.empty_like(starts)
        ends[:-1] = starts[1:]
        ends[-1] = len(s_cell)
        counts = ends - starts
        u_cells = s_cell[starts]

        st_flat = self.state.ravel()
        gz_flat = self.ground_z.ravel()
        gs_flat = self.ground_streak.ravel()
        os_flat = self.obs_streak.ravel()
        ol_flat = self.obs_last_ns.ravel()
        ds_flat = self.dyn_stamp_ns.ravel()
        rds_flat = self.rgbd_dyn_start_ns.ravel()
        rdl_flat = self.rgbd_dyn_last_ns.ravel()
        src_flat = self.obs_source.ravel()

        # Per-cell floor: locked ground_z when state == GROUND, else this frame's low_z (p20)
        span = counts - 1
        frac = self.ground_quantile * span
        lo = np.floor(frac).astype(np.intp)
        hi = np.ceil(frac).astype(np.intp)
        w = frac - lo
        raw_low_z = s_z[starts + lo] * (1.0 - w) + s_z[starts + hi] * w

        is_gnd_state = (st_flat[u_cells] == GROUND) & np.isfinite(gz_flat[u_cells])
        band_floor = np.where(is_gnd_state, gz_flat[u_cells], raw_low_z)

        pt_floor = np.repeat(band_floor, counts)
        in_band = s_z <= (pt_floor + self.dyn_max_z)

        if np.any(in_band):
            b_cell = s_cell[in_band]
            b_z = s_z[in_band]
            b_floor = pt_floor[in_band]
            b_high = s_high[in_band]

            # Z-distribution shape split: ground layer vs obstacle layer (no single max_z veto)
            is_obs_pt = (b_z - b_floor) > self.dyn_min_z

            obs_cells = np.empty(0, dtype=np.intp)
            obs_has_high = np.empty(0, dtype=bool)
            if np.any(is_obs_pt):
                o_cells = b_cell[is_obs_pt]
                o_high = b_high[is_obs_pt]
                oc_ch = np.empty(len(o_cells), dtype=bool)
                oc_ch[0] = True
                oc_ch[1:] = o_cells[1:] != o_cells[:-1]
                oc_st = np.flatnonzero(oc_ch)
                oc_en = np.empty_like(oc_st)
                oc_en[:-1] = oc_st[1:]
                oc_en[-1] = len(o_cells)
                oc_cnt = oc_en - oc_st
                hit_m = oc_cnt >= self.dyn_min_points
                if np.any(hit_m):
                    obs_cells = o_cells[oc_st[hit_m]]
                    obs_has_high = np.add.reduceat(o_high.astype(np.int32), oc_st)[hit_m] > 0

            # Apply asymmetric obstacle state transitions
            if len(obs_cells):
                if source == 'lidar':
                    # Path 3 (LiDAR-only): ALWAYS transient DYNAMIC_OBSTACLE (0.5 s fade)
                    # on both GROUND and UNKNOWN cells; never writes permanent OBSTACLE so
                    # body sway or close-following operators never permanently lock roads.
                    non_obs = obs_cells[st_flat[obs_cells] != OBSTACLE]
                    if len(non_obs):
                        ds_flat[non_obs] = eff_ns
                        # Reset tentative ground streak on UNKNOWN cells occluded by LiDAR
                        unk_hit = non_obs[st_flat[non_obs] == UNKNOWN]
                        if len(unk_hit):
                            gs_flat[unk_hit] = 0
                else:
                    # Path 1 (low RGB-D) / Path 2 (high RGB-D + LiDAR corroborated)
                    is_gnd = st_flat[obs_cells] == GROUND
                    non_gnd = obs_cells[~is_gnd]
                    if len(non_gnd):
                        non_gnd_high = obs_has_high[~is_gnd]
                        already_obs = st_flat[non_gnd] == OBSTACLE
                        if np.any(already_obs):
                            ao = non_gnd[already_obs]
                            gs_flat[ao] = 0
                            ds_flat[ao] = -1
                            os_flat[ao] = 0
                            ol_flat[ao] = -1
                            src_flat[ao] = np.where(non_gnd_high[already_obs], 2, 1)
                        unk = non_gnd[~already_obs]
                        if len(unk):
                            unk_high = non_gnd_high[~already_obs]
                            gs_flat[unk] = 0
                            cont_o = (
                                (os_flat[unk] > 0)
                                & (ol_flat[unk] >= 0)
                                & ((eff_ns - ol_flat[unk]) <= self.obs_confirm_ttl_ns)
                            )
                            os_flat[unk] = np.where(
                                cont_o,
                                np.minimum(os_flat[unk] + np.uint16(1), np.uint16(60000)),
                                np.uint16(1),
                            )
                            ol_flat[unk] = eff_ns
                            confirmed_o = os_flat[unk] >= self.obstacle_confirm_frames
                            if np.any(confirmed_o):
                                co = unk[confirmed_o]
                                st_flat[co] = OBSTACLE
                                ds_flat[co] = -1
                                os_flat[co] = 0
                                ol_flat[co] = -1
                                src_flat[co] = np.where(unk_high[confirmed_o], 2, 1)

                    gnd_hit = obs_cells[is_gnd]
                    if len(gnd_hit):
                        ds_flat[gnd_hit] = eff_ns
                        # Only RGB-D-participating obstacles can promote sustained
                        # DYNAMIC_OBSTACLE -> OBSTACLE (e.g. a car parking on road).
                        cont = (rds_flat[gnd_hit] >= 0) & ((eff_ns - rdl_flat[gnd_hit]) <= self.dyn_ttl_ns)
                        rds_flat[gnd_hit] = np.where(cont, rds_flat[gnd_hit], eff_ns)
                        rdl_flat[gnd_hit] = eff_ns
                        promote = (eff_ns - rds_flat[gnd_hit]) >= self.rgbd_dyn_promote_ns
                        if np.any(promote):
                            p_cells = gnd_hit[promote]
                            st_flat[p_cells] = OBSTACLE
                            ds_flat[p_cells] = -1
                            gs_flat[p_cells] = 0
                            rds_flat[p_cells] = -1
                            rdl_flat[p_cells] = -1
                            src_flat[p_cells] = np.where(obs_has_high[is_gnd][promote], 2, 1)
                            self.dyn_promoted_count += len(p_cells)
                            self._terrain_dirty = True

            # Reset tentative UNKNOWN->OBSTACLE streak when RGB-D observes the cell clean
            if source == 'rgbd' and len(u_cells):
                if len(obs_cells):
                    idx_u = np.searchsorted(obs_cells, u_cells)
                    ib = idx_u < len(obs_cells)
                    hit_u = np.zeros(len(u_cells), dtype=bool)
                    hit_u[ib] = obs_cells[idx_u[ib]] == u_cells[ib]
                    clean_u = u_cells[~hit_u]
                else:
                    clean_u = u_cells
                if len(clean_u):
                    os_flat[clean_u] = 0
                    ol_flat[clean_u] = -1

            # RGB-D ground surface detection (Z-distribution shape)
            if source == 'rgbd':
                is_gnd_pt = ~is_obs_pt
                if np.any(is_gnd_pt):
                    g_cell = b_cell[is_gnd_pt]
                    g_z = b_z[is_gnd_pt]
                    gc_ch = np.empty(len(g_cell), dtype=bool)
                    gc_ch[0] = True
                    gc_ch[1:] = g_cell[1:] != g_cell[:-1]
                    gc_st = np.flatnonzero(gc_ch)
                    gc_en = np.empty_like(gc_st)
                    gc_en[:-1] = gc_st[1:]
                    gc_en[-1] = len(g_cell)
                    gc_cnt = gc_en - gc_st
                    gc_u = g_cell[gc_st]

                    not_obs = np.ones(len(gc_u), dtype=bool)
                    if len(obs_cells):
                        idx_in_obs = np.searchsorted(obs_cells, gc_u)
                        in_bounds = idx_in_obs < len(obs_cells)
                        matched = np.zeros(len(gc_u), dtype=bool)
                        matched[in_bounds] = obs_cells[idx_in_obs[in_bounds]] == gc_u[in_bounds]
                        not_obs = ~matched

                    enough = not_obs & (gc_cnt >= self.min_ground_points)
                    if np.any(enough):
                        c_u = gc_u[enough]
                        c_st = gc_st[enough]
                        c_cnt = gc_cnt[enough]
                        c_sp = c_cnt - 1

                        def _q(q: float) -> np.ndarray:
                            f = q * c_sp
                            l = np.floor(f).astype(np.intp)
                            h = np.ceil(f).astype(np.intp)
                            ww = f - l
                            return g_z[c_st + l] * (1.0 - ww) + g_z[c_st + h] * ww

                        low_z = _q(self.ground_quantile)
                        spread = _q(0.90) - _q(0.10)
                        flat = spread <= self.max_ground_spread_m
                        if np.any(flat):
                            fc = c_u[flat]
                            fz = low_z[flat]
                            already_gnd = st_flat[fc] == GROUND
                            if np.any(already_gnd):
                                ag = fc[already_gnd]
                                agz = fz[already_gnd]
                                gz_flat[ag] = (1.0 - self.ground_alpha) * gz_flat[ag] + self.ground_alpha * agz
                                ds_flat[ag] = -1
                                rds_flat[ag] = -1
                                rdl_flat[ag] = -1
                            if np.any(~already_gnd):
                                ng = fc[~already_gnd]
                                ngz = fz[~already_gnd]
                                agrees = (
                                    (gs_flat[ng] > 0)
                                    & np.isfinite(gz_flat[ng])
                                    & (np.abs(ngz - gz_flat[ng]) < self.step_height_m)
                                )
                                gz_flat[ng] = np.where(
                                    agrees,
                                    (1.0 - self.ground_alpha) * gz_flat[ng] + self.ground_alpha * ngz,
                                    ngz,
                                )
                                gs_flat[ng] = np.where(agrees, np.minimum(gs_flat[ng] + np.uint16(1), np.uint16(60000)), np.uint16(1))
                            self._terrain_dirty = True

        # Only recompute terrain geometry & state promotions when ground/shift changed
        if self._terrain_dirty:
            self._recompute_terrain_and_promote()

        self._update_info_z_ref(lidar_z)
        self._version += 1
        self._cache_key = None
        self.last_update_ms = (time.perf_counter() - started) * 1000.0
        return {
            'source': source,
            'input_points': n_input,
            'filtered_points': n_filtered,
            'z_ref': self.z_ref,
            'update_ms': self.last_update_ms,
        }

    def _compute_steep_mask(self, valid_ground: np.ndarray) -> np.ndarray:
        """Fit local (2r+1)x(2r+1) plane to valid_ground via separable box sums."""
        n = self.grid_cells
        if not np.any(valid_ground):
            return np.zeros((n, n), dtype=bool)

        r = self.slope_window_radius
        h0 = float(np.median(self.ground_z[valid_ground]))
        m = valid_ground.astype(np.float64)
        h = np.where(valid_ground, self.ground_z - h0, 0.0)

        st = self._slope_stack
        st[0] = m
        st[1] = m * self._gx
        st[2] = m * self._gy
        st[3] = h
        st[4] = m * self._gxx
        st[5] = m * self._gyy
        st[6] = m * self._gxy
        st[7] = self._gx * h
        st[8] = self._gy * h

        cnt, sx, sy, sh, sxx, syy, sxy, sxh, syh = _box_sum_batch(st, r)
        inv_n = np.where(cnt > 0.0, 1.0 / np.maximum(cnt, 1.0), 0.0)
        mx = sx * inv_n
        my = sy * inv_n
        mh = sh * inv_n

        cxx = sxx * inv_n - mx * mx
        cyy = syy * inv_n - my * my
        cxy = sxy * inv_n - mx * my
        cxh = sxh * inv_n - mx * mh
        cyh = syh * inv_n - my * mh

        det = cxx * cyy - cxy * cxy
        fit_ok = valid_ground & (cnt >= self.slope_min_cells) & (det > 5e-7)
        safe_det = np.where(fit_ok, det, 1.0)
        a = (cyy * cxh - cxy * cyh) / safe_det
        b = (cxx * cyh - cxy * cxh) / safe_det
        return fit_ok & ((a * a + b * b) > self._max_slope_tan2)

    def _recompute_terrain_and_promote(self) -> None:
        n = self.grid_cells
        cand = (
            ((self.state == GROUND) | (self.ground_streak >= self.ground_confirm_frames))
            & np.isfinite(self.ground_z)
        )
        if not np.any(cand):
            self._cached_steep.fill(False)
            self._cached_jump.fill(False)
            self._cached_terrain_bad.fill(False)
            self._terrain_dirty = False
            return

        # Directional step jump: mark ONLY the higher cell of each height discontinuity
        # so upward curbs/walls do not bloat onto adjacent flat road while downward
        # drop-offs (riverbanks/cliffs) still mark the upper lip for safety.
        jump = np.zeros((n, n), dtype=bool)
        thresh = self.step_height_m - 1e-6
        gz = self.ground_z
        for dist in self.step_span_cells:
            if dist >= n:
                continue
            bx = cand[:-dist, :] & cand[dist:, :]
            dz_x = gz[:-dist, :] - gz[dist:, :]
            jump[:-dist, :] |= bx & (dz_x >= thresh)
            jump[dist:, :] |= bx & ((-dz_x) >= thresh)

            by = cand[:, :-dist] & cand[:, dist:]
            dz_y = gz[:, :-dist] - gz[:, dist:]
            jump[:, :-dist] |= by & (dz_y >= thresh)
            jump[:, dist:] |= by & ((-dz_y) >= thresh)

        # Fit 3x3 slope excluding already-flagged step cells, and require the cell itself
        # to sit above its lowest 3x3 valid neighbor so elevated curbs/wall-feet never
        # pull adjacent flat road cells past max_slope_deg.
        slope_cand = cand & (~jump)
        raw_steep = self._compute_steep_mask(slope_cand)
        if np.any(raw_steep):
            min_nbr = _min_valid_3x3(gz, slope_cand)
            drop_thresh = 0.75 * self.resolution * math.tan(math.radians(self.max_slope_deg))
            steep = raw_steep & np.isfinite(min_nbr) & ((gz - min_nbr) >= drop_thresh)
        else:
            steep = raw_steep

        terrain_bad = steep | jump

        # Promote UNKNOWN / OBSTACLE -> GROUND once confirmed flat & terrain-safe
        promote = (self.state != GROUND) & (self.ground_streak >= self.ground_confirm_frames) & (~terrain_bad)
        if np.any(promote):
            self.obs_to_gnd_count += int(np.count_nonzero(promote & (self.state == OBSTACLE)))
            self.state[promote] = GROUND
            self.obs_streak[promote] = 0
            self.obs_last_ns[promote] = -1
            self.dyn_stamp_ns[promote] = -1
            self.rgbd_dyn_start_ns[promote] = -1
            self.rgbd_dyn_last_ns[promote] = -1
            self.obs_source[promote] = 0

        # UNKNOWN candidate on curb/steep edge -> OBSTACLE
        curb = (self.state == UNKNOWN) & (self.ground_streak >= self.ground_confirm_frames) & terrain_bad
        if np.any(curb):
            self.state[curb] = OBSTACLE
            self.obs_streak[curb] = 0
            self.obs_last_ns[curb] = -1
            self.obs_source[curb] = 4

        self._cached_steep = steep
        self._cached_jump = jump
        self._cached_terrain_bad = terrain_bad
        self._terrain_dirty = False

    def _compute_masks(self, now_ns: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (persistent_mask, dynamic_mask, confirmed_free_mask) at monotonic now_ns."""
        eff_ns = max(int(now_ns), self.latest_ns)
        key = (self._version, eff_ns)
        if self._cache_key == key and self._cache_masks is not None:
            return self._cache_masks

        n = self.grid_cells
        if self.origin_ix is None:
            empty = np.zeros((n, n), dtype=bool)
            result = (empty, empty, empty)
            self._cache_key = key
            self._cache_masks = result
            return result

        if self._terrain_dirty:
            self._recompute_terrain_and_promote()

        terrain_bad = self._cached_terrain_bad
        active_dyn = (
            (self.state != OBSTACLE)
            & (self.dyn_stamp_ns >= 0)
            & ((eff_ns - self.dyn_stamp_ns) <= self.dyn_ttl_ns)
        )
        persistent_mask = (self.state == OBSTACLE) | ((self.state == GROUND) & terrain_bad)
        dynamic_mask = active_dyn & (~persistent_mask)
        confirmed_free = (self.state == GROUND) & (~persistent_mask) & (~dynamic_mask)

        result = (persistent_mask, dynamic_mask, confirmed_free)
        self._cache_key = key
        self._cache_masks = result
        return result

    def _mask_to_points(self, mask: np.ndarray) -> np.ndarray:
        """Convert boolean grid mask to (K, 3) float32 cell-center points (x, y, 0.0) in nav_odom."""
        if self.origin_ix is None or not np.any(mask):
            return np.empty((0, 3), dtype=np.float32)
        ix, iy = np.nonzero(mask)
        pts = np.empty((len(ix), 3), dtype=np.float32)
        res = self.resolution
        pts[:, 0] = (ix + self.origin_ix + 0.5) * res
        pts[:, 1] = (iy + self.origin_iy + 0.5) * res
        pts[:, 2] = 0.0
        return pts

    def persistent_obstacle_points(self, now_ns: int) -> np.ndarray:
        """Return (K, 3) float32 static/persistent obstacle cell centers."""
        persistent_mask, _, _ = self._compute_masks(now_ns)
        return self._mask_to_points(persistent_mask)

    def step_points(self, now_ns: int) -> np.ndarray:
        """Alias for persistent_obstacle_points (retained for compatibility)."""
        return self.persistent_obstacle_points(now_ns)

    def dynamic_obstacle_points(self, now_ns: int) -> np.ndarray:
        """Return (K, 3) float32 transient dynamic obstacle cell centers (on GROUND)."""
        _, dynamic_mask, _ = self._compute_masks(now_ns)
        return self._mask_to_points(dynamic_mask)

    def confirmed_free_points(self, now_ns: int) -> np.ndarray:
        """Return (K, 3) float32 confirmed traversable ground cell centers."""
        _, _, confirmed_free = self._compute_masks(now_ns)
        return self._mask_to_points(confirmed_free)

    def diagnostics(self, now_ns: int) -> dict:
        """Return summary metrics of current grid state at now_ns."""
        persistent_mask, dynamic_mask, confirmed_free = self._compute_masks(now_ns)
        origin_xy = None
        if self.origin_ix is not None:
            origin_xy = [self.origin_ix * self.resolution, self.origin_iy * self.resolution]
        return {
            'grid_size_m': self.grid_size_m,
            'resolution': self.resolution,
            'grid_cells': self.grid_cells,
            'origin_xy': origin_xy,
            'z_ref': self.z_ref,
            'max_slope_deg': self.max_slope_deg,
            'step_height_m': self.step_height_m,
            'dyn_min_z': self.dyn_min_z,
            'dyn_max_z': self.dyn_max_z,
            'lidar_verify_el_deg': self.lidar_verify_el_deg,
            'confirmed_free_cells': int(np.count_nonzero(confirmed_free)),
            'persistent_obstacle_cells': int(np.count_nonzero(persistent_mask)),
            'dynamic_obstacle_cells': int(np.count_nonzero(dynamic_mask)),
            'unknown_cells': int(np.count_nonzero(self.state == UNKNOWN)),
            'shift_count': self.shift_count,
            'rgbd_high_rejected': self.rgbd_high_rejected,
            'dyn_promoted_count': self.dyn_promoted_count,
            'obs_to_gnd_count': self.obs_to_gnd_count,
            'last_source': self.last_source,
            'last_input_points': self.last_input_points,
            'last_filtered_points': self.last_filtered_points,
            'last_update_ms': round(self.last_update_ms, 3),
        }
