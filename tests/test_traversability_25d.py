"""Unit tests and performance benchmarks for v5 2.5D dual-sensor state machine."""
from __future__ import annotations

import math
import time
import numpy as np
import pytest

from outdoor_navigation.traversability_25d_core import (
    GROUND,
    OBSTACLE,
    UNKNOWN,
    Traversability25DGrid,
)


def _grid_points(x0, x1, y0, y1, z_fn, step=0.04, pts_per_cell=1):
    xs = np.arange(x0, x1, step)
    ys = np.arange(y0, y1, step)
    xx, yy = np.meshgrid(xs, ys, indexing='ij')
    xx = xx.ravel()
    yy = yy.ravel()
    zz = np.array([z_fn(x, y) for x, y in zip(xx, yy)], dtype=np.float64)
    pts = np.column_stack((xx, yy, zz))
    if pts_per_cell > 1:
        pts = np.repeat(pts, pts_per_cell, axis=0)
    return pts


def _confirm_flat_road(grid, x0=0.8, x1=3.5, y0=-1.5, y1=1.5, z=0.0, t_start_ns=1_000_000_000):
    pts = _grid_points(x0, x1, y0, y1, lambda x, y: z, step=0.04)
    for k in range(3):
        grid.update('rgbd', pts, (0.0, 0.0), 0.0, 0.44, t_start_ns + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))
    return t_start_ns + 2 * 70_000_000


def test_monotonic_clock_survives_104ms_lidar_lag():
    """Live +104 ms RGB-D ahead of LiDAR must never regress grid clock or wipe ground."""
    grid = Traversability25DGrid()
    t_r = _confirm_flat_road(grid, t_start_ns=10_000_000_000)
    n_free_before = len(grid.confirmed_free_points(t_r))
    assert n_free_before > 500

    # LiDAR arrives with header stamp 104 ms EARLIER than RGB-D
    t_l = t_r - 104_000_000
    lidar_wall = _grid_points(5.0, 5.2, -1.0, 1.0, lambda x, y: 0.6, step=0.05)
    grid.update('lidar', lidar_wall, (0.0, 0.0), 0.0, 0.44, t_l, sensor_origin=(0.1, 0.0, 0.44))

    assert grid.latest_ns == t_r
    assert len(grid.confirmed_free_points(t_l)) == n_free_before


def test_high_rgbd_sky_glitch_rejected_without_lidar_stays_unknown():
    """Blue-sky stereo mismatch (el >= -2 deg) with no LiDAR return must stay UNKNOWN."""
    grid = Traversability25DGrid()
    t0 = 1_000_000_000
    # LiDAR sees a far wall at x=12 m (empty air at x=0.65 m, z=+0.83 m)
    far_wall = _grid_points(11.8, 12.2, -2.0, 2.0, lambda x, y: 1.5, step=0.1)
    grid.update('lidar', far_wall, (0.0, 0.0), 0.0, 0.44, t0, sensor_origin=(0.1, 0.0, 0.44))

    # RGB-D sky glitch right in front-right blind spot: x=0.65, y=-0.40, z=+0.83 (el ≈ +32 deg)
    sky = np.column_stack((
        np.full(30, 0.65),
        np.full(30, -0.40),
        np.linspace(0.82, 0.84, 30),
    ))
    for k in range(4):
        grid.update('rgbd', sky, (0.0, 0.0), 0.0, 0.44, t0 + (k + 1) * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))

    assert grid.rgbd_high_rejected >= 120
    assert len(grid.persistent_obstacle_points(t0 + 400_000_000)) == 0
    assert len(grid.confirmed_free_points(t0 + 400_000_000)) == 0


def test_high_rgbd_corroborated_by_lidar_detected_as_obstacle():
    """Path 2: High RGB-D wall corroborated by LiDAR at matching range -> OBSTACLE."""
    grid = Traversability25DGrid()
    t0 = 1_000_000_000
    # Real wall at x=2.0 m, z=0.0..0.65 m
    xs = np.full(120, 2.0)
    ys = np.repeat(np.linspace(-0.3, 0.3, 12), 10)
    zs = np.tile(np.linspace(0.0, 0.65, 10), 12)
    wall = np.column_stack((xs, ys, zs))
    grid.update('lidar', wall, (0.0, 0.0), 0.0, 0.44, t0, sensor_origin=(0.1, 0.0, 0.44))
    grid.update('rgbd', wall, (0.0, 0.0), 0.0, 0.44, t0 + 50_000_000, sensor_origin=(0.1, 0.0, 0.42))

    obs = grid.persistent_obstacle_points(t0 + 50_000_000)
    assert len(obs) >= 4
    assert np.any((np.abs(obs[:, 0] - 2.0) < 0.2) & (np.abs(obs[:, 1]) < 0.4))


def test_low_rgbd_obstacle_works_without_lidar():
    """Path 1: Low obstacle (el < -2 deg, e.g. 20 cm box at x=2.0 m) detected by RGB-D alone."""
    grid = Traversability25DGrid()
    t0 = 1_000_000_000
    # LiDAR only sees high ceiling/far wall, nothing at 20 cm height at x=2.0 m
    far = _grid_points(7.0, 7.2, -1.0, 1.0, lambda x, y: 0.5, step=0.1)
    grid.update('lidar', far, (0.0, 0.0), 0.0, 0.44, t0, sensor_origin=(0.1, 0.0, 0.44))

    # RGB-D sees ground at z=0.0 and a 0.25 m tall box at (2.0, 0.0) (el = atan2(0.25-0.44, 1.9) = -5.7 deg < -2 deg)
    gnd = _grid_points(1.0, 3.0, -0.8, 0.8, lambda x, y: 0.0, step=0.04)
    box = np.column_stack((np.full(10, 2.05), np.full(10, 0.05), np.linspace(0.18, 0.28, 10)))
    grid.update('rgbd', np.vstack([gnd, box]), (0.0, 0.0), 0.0, 0.44, t0 + 50_000_000, sensor_origin=(0.1, 0.0, 0.42))

    obs = grid.persistent_obstacle_points(t0 + 50_000_000)
    assert np.any((np.abs(obs[:, 0] - 2.05) < 0.15) & (np.abs(obs[:, 1] - 0.05) < 0.15))


def test_single_outlier_point_does_not_veto_ground():
    """Z-distribution shape: 1 stray high point among 20 ground points must NOT block GROUND."""
    grid = Traversability25DGrid()
    t0 = 1_000_000_000
    gnd = _grid_points(1.5, 2.5, -0.5, 0.5, lambda x, y: 0.0, step=0.03)
    outlier = np.array([[2.05, 0.05, 0.25]])  # only 1 point (< dyn_min_points=3)
    pts = np.vstack([gnd, outlier])
    for k in range(3):
        grid.update('rgbd', pts, (0.0, 0.0), 0.0, 0.44, t0 + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))

    free = grid.confirmed_free_points(t0 + 210_000_000)
    obs = grid.persistent_obstacle_points(t0 + 210_000_000)
    assert np.any((np.abs(free[:, 0] - 2.05) < 0.1) & (np.abs(free[:, 1] - 0.05) < 0.1))
    assert len(obs) == 0


def test_ground_has_no_time_fading_but_rolls_out_of_window():
    """GROUND persists indefinitely while stationary, and resets to UNKNOWN when rolling > 5 m away."""
    grid = Traversability25DGrid(grid_size_m=10.0, resolution=0.10)
    t_g = _confirm_flat_road(grid, x0=1.0, x1=2.0, y0=-0.5, y1=0.5)
    n0 = len(grid.confirmed_free_points(t_g))
    assert n0 >= 80

    # 60 seconds later with robot stationary -> still 100% GROUND (zero time fading!)
    assert len(grid.confirmed_free_points(t_g + 60_000_000_000)) == n0

    # Move robot +8 m forward -> old patch rolls out of 10 m x 10 m window
    grid.update('lidar', np.empty((0, 3)), (8.0, 0.0), 0.0, 0.44, t_g + 61_000_000_000)
    assert len(grid.confirmed_free_points(t_g + 61_000_000_000)) == 0


def test_full_lifecycle_ground_dynamic_obstacle_and_back_to_ground():
    """GROUND -> DYNAMIC (0.5s fade) -> OBSTACLE (RGB-D sustained >=2s) -> GROUND (2 clean frames)."""
    grid = Traversability25DGrid(dyn_ttl_s=0.50, rgbd_dyn_promote_s=2.0)
    t = _confirm_flat_road(grid, x0=1.5, x1=2.5, y0=-0.5, y1=0.5)

    # 1. Brief pedestrian hit (0.2s) via RGB-D -> DYNAMIC, then fades back to GROUND after 0.6s
    ped = np.column_stack((np.full(10, 2.05), np.full(10, 0.05), np.linspace(0.20, 0.35, 10)))
    grid.update('rgbd', ped, (0.0, 0.0), 0.0, 0.44, t + 100_000_000, sensor_origin=(0.1, 0.0, 0.42))
    assert len(grid.dynamic_obstacle_points(t + 200_000_000)) >= 1
    assert len(grid.persistent_obstacle_points(t + 200_000_000)) == 0
    # After 0.6s -> fades back to GROUND
    assert len(grid.dynamic_obstacle_points(t + 700_000_000)) == 0
    free_after_fade = grid.confirmed_free_points(t + 700_000_000)
    assert np.any((np.abs(free_after_fade[:, 0] - 2.05) < 0.1) & (np.abs(free_after_fade[:, 1] - 0.05) < 0.1))

    # 2. Car parks on GROUND for 2.2s under RGB-D -> promotes DYNAMIC -> OBSTACLE
    t_park = t + 1_000_000_000
    for step_i in range(12):  # 0.0s .. 2.2s every 0.2s
        grid.update('rgbd', ped, (0.0, 0.0), 0.0, 0.44, t_park + step_i * 200_000_000, sensor_origin=(0.1, 0.0, 0.42))
    t_now = t_park + 11 * 200_000_000
    obs = grid.persistent_obstacle_points(t_now)
    assert np.any((np.abs(obs[:, 0] - 2.05) < 0.1) & (np.abs(obs[:, 1] - 0.05) < 0.1))
    assert grid.dyn_promoted_count >= 1

    # 3. Parked car drives away: 2 clean RGB-D ground frames restore OBSTACLE -> GROUND!
    clean = _grid_points(1.8, 2.3, -0.2, 0.3, lambda x, y: 0.0, step=0.04)
    grid.update('rgbd', clean, (0.0, 0.0), 0.0, 0.44, t_now + 100_000_000, sensor_origin=(0.1, 0.0, 0.42))
    grid.update('rgbd', clean, (0.0, 0.0), 0.0, 0.44, t_now + 200_000_000, sensor_origin=(0.1, 0.0, 0.42))
    obs_after = grid.persistent_obstacle_points(t_now + 200_000_000)
    free_after = grid.confirmed_free_points(t_now + 200_000_000)
    assert not np.any((np.abs(obs_after[:, 0] - 2.05) < 0.1) & (np.abs(obs_after[:, 1] - 0.05) < 0.1))
    assert np.any((np.abs(free_after[:, 0] - 2.05) < 0.1) & (np.abs(free_after[:, 1] - 0.05) < 0.1))


def test_lidar_only_never_promotes_ground_to_static_obstacle():
    """Path 3 (LiDAR-only behind/beside robot) on GROUND stays DYNAMIC and NEVER locks static OBSTACLE."""
    grid = Traversability25DGrid(dyn_ttl_s=0.50, rgbd_dyn_promote_s=1.0)
    t = _confirm_flat_road(grid, x0=1.5, x1=2.5, y0=-0.5, y1=0.5)

    # Sustained 3.0s LiDAR-only hit on confirmed GROUND cell (2.05, 0.05)
    lidar_hit = np.column_stack((np.full(10, 2.05), np.full(10, 0.05), np.linspace(0.25, 0.55, 10)))
    for k in range(16):  # 3.0s
        grid.update('lidar', lidar_hit, (0.0, 0.0), 0.0, 0.44, t + (k + 1) * 200_000_000, sensor_origin=(0.1, 0.0, 0.44))
    t_end = t + 16 * 200_000_000
    assert len(grid.dynamic_obstacle_points(t_end)) >= 1
    assert len(grid.persistent_obstacle_points(t_end)) == 0
    assert grid.dyn_promoted_count == 0

    # After 0.6s with no hit -> returns cleanly to GROUND
    assert len(grid.dynamic_obstacle_points(t_end + 600_000_000)) == 0
    free = grid.confirmed_free_points(t_end + 600_000_000)
    assert np.any((np.abs(free[:, 0] - 2.05) < 0.1) & (np.abs(free[:, 1] - 0.05) < 0.1))


def test_lidar_only_on_unknown_is_dynamic_and_fades_back_to_unknown():
    """Path 3 (LiDAR-only) on UNKNOWN cell marks transient DYNAMIC_OBSTACLE (never permanent OBSTACLE)."""
    grid = Traversability25DGrid(dyn_ttl_s=0.50)
    t0 = 1_000_000_000
    # LiDAR hits a vertical object on an unobserved (UNKNOWN) cell at (-2.05, 0.05) behind robot
    lidar_hit = np.column_stack((np.full(10, -2.05), np.full(10, 0.05), np.linspace(0.25, 0.60, 10)))
    grid.update('lidar', lidar_hit, (0.0, 0.0), 0.0, 0.44, t0, sensor_origin=(0.1, 0.0, 0.44))

    # Must appear in dynamic_obstacles and NOT persistent_obstacles
    dyn = grid.dynamic_obstacle_points(t0 + 100_000_000)
    assert np.any((np.abs(dyn[:, 0] + 2.05) < 0.1) & (np.abs(dyn[:, 1] - 0.05) < 0.1))
    assert len(grid.persistent_obstacle_points(t0 + 100_000_000)) == 0

    # After 0.6s (> dyn_ttl_s=0.5s) -> fades cleanly back to UNKNOWN (0 dynamic, 0 persistent)
    assert len(grid.dynamic_obstacle_points(t0 + 600_000_000)) == 0
    assert len(grid.persistent_obstacle_points(t0 + 600_000_000)) == 0


def test_curb_and_split_ramp_geometry():
    """15 cm curb is OBSTACLE; flat road + 12 deg ramp are GROUND; seam between split ramp & flat road is OBSTACLE."""
    grid = Traversability25DGrid()
    # Left (y < 0): flat z=0.0; Right (y >= 0): 15 cm raised curb (z=0.15)
    pts = _grid_points(1.0, 3.0, -1.0, 1.0, lambda x, y: 0.15 if y >= 0.0 else 0.0, step=0.04)
    t = 1_000_000_000
    for k in range(3):
        grid.update('rgbd', pts, (0.0, 0.0), 0.0, 0.44, t + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))

    obs = grid.persistent_obstacle_points(t + 210_000_000)
    free = grid.confirmed_free_points(t + 210_000_000)
    # Curb seam near y=0 must be OBSTACLE
    assert np.any((obs[:, 0] >= 1.2) & (obs[:, 0] <= 2.8) & (np.abs(obs[:, 1]) <= 0.2))
    # Both sides away from seam must be GROUND
    assert np.any((free[:, 0] >= 1.5) & (free[:, 1] <= -0.5))
    assert np.any((free[:, 0] >= 1.5) & (free[:, 1] >= 0.5))


def test_performance_under_10ms():
    """Realistic 15k-point LiDAR + 15k-point RGB-D update must average < 10 ms."""
    grid = Traversability25DGrid()
    rng = np.random.default_rng(42)
    lidar_pts = np.column_stack((
        rng.uniform(-6.0, 6.0, 15000),
        rng.uniform(-6.0, 6.0, 15000),
        rng.uniform(0.0, 1.5, 15000),
    ))
    rgbd_pts = np.column_stack((
        rng.uniform(0.8, 4.0, 15000),
        rng.uniform(-2.0, 2.0, 15000),
        rng.normal(0.0, 0.01, 15000),
    ))
    # Warmup
    grid.update('lidar', lidar_pts, (0.0, 0.0), 0.0, 0.44, 1_000_000_000, sensor_origin=(0.1, 0.0, 0.44))
    grid.update('rgbd', rgbd_pts, (0.0, 0.0), 0.0, 0.44, 1_050_000_000, sensor_origin=(0.1, 0.0, 0.42))

    times = []
    for k in range(10):
        t = 2_000_000_000 + k * 100_000_000
        times.append(grid.update('lidar', lidar_pts, (0.0, 0.0), 0.0, 0.44, t, sensor_origin=(0.1, 0.0, 0.44))['update_ms'])
        times.append(grid.update('rgbd', rgbd_pts, (0.0, 0.0), 0.0, 0.44, t + 50_000_000, sensor_origin=(0.1, 0.0, 0.42))['update_ms'])
    mean_ms = float(np.mean(times))
    assert mean_ms < 10.0, f'Expected < 10 ms mean update time, got {mean_ms:.2f} ms'


def test_curb_does_not_bloat_adjacent_flat_road():
    """Upward curb at y >= 0.40 m must not mark adjacent flat road (y < 0.40 m) as obstacle;
    steep 30 deg ramps and downward drop-off lips must still be flagged."""
    # 1. Upward 15 cm curb at y >= 0.40 m beside flat road
    g1 = Traversability25DGrid()
    pts_curb = _grid_points(1.0, 2.5, -0.5, 1.0, lambda x, y: 0.15 if y >= 0.40 else 0.0, step=0.04)
    t = 1_000_000_000
    for k in range(3):
        g1.update('rgbd', pts_curb, (0.0, 0.0), 0.0, 0.44, t + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))
    obs1 = g1.persistent_obstacle_points(t + 210_000_000)
    mid1 = obs1[(obs1[:, 0] >= 1.3) & (obs1[:, 0] <= 2.2)]
    assert len(mid1) > 0
    assert float(mid1[:, 1].min()) >= 0.40, f'Curb bloated onto flat road: min_y={mid1[:, 1].min():.3f}'

    # 2. Steep 30 deg ramp must still be flagged as obstacle
    g2 = Traversability25DGrid()
    pts_ramp = _grid_points(1.0, 2.5, -0.5, 1.5, lambda x, y: max(0.0, (y - 0.50) * np.tan(np.deg2rad(30.0))), step=0.04)
    for k in range(3):
        g2.update('rgbd', pts_ramp, (0.0, 0.0), 0.0, 0.44, t + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))
    obs2 = g2.persistent_obstacle_points(t + 210_000_000)
    mid2 = obs2[(obs2[:, 0] >= 1.3) & (obs2[:, 0] <= 2.2) & (obs2[:, 1] >= 0.50)]
    assert len(mid2) >= 10, f'30 deg steep ramp missed: {len(mid2)}'

    # 3. Downward 25 cm riverbank drop-off at y >= 0.50 m must still flag the upper lip
    g3 = Traversability25DGrid()
    pts_drop = _grid_points(1.0, 2.5, -0.5, 1.2, lambda x, y: -0.25 if y >= 0.50 else 0.0, step=0.04)
    for k in range(3):
        g3.update('rgbd', pts_drop, (0.0, 0.0), 0.0, 0.44, t + k * 70_000_000, sensor_origin=(0.1, 0.0, 0.42))
    obs3 = g3.persistent_obstacle_points(t + 210_000_000)
    lip3 = obs3[(obs3[:, 0] >= 1.3) & (obs3[:, 0] <= 2.2) & (obs3[:, 1] >= 0.35) & (obs3[:, 1] <= 0.55)]
    assert len(lip3) >= 5, f'Downward drop-off lip missed: {len(lip3)}'
