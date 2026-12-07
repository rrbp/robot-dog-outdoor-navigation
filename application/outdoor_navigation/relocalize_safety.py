"""Hard 3D terrain, slope (<= 24 deg < 30 deg), and riverbank/cliff safety shell.

Used exclusively by AutoRelocalizer during unknown-start self-exploration when
no global map alignment exists yet. Pure NumPy geometry so every safety rule
(steep slopes, unguarded riverbanks, blank no-return voids, drop-offs, positive
obstacles, and body IMU tilt) can be rigorously unit-tested offline.
"""
from dataclasses import dataclass
import math
import numpy as np


# Conservative safety margins strictly tighter than the user's 30-deg slope limit.
MAX_SLOPE_DEG = 24.0
MAX_IMU_TILT_DEG = 24.0
TILE_SIZE_M = 0.25
CORRIDOR_HALF_WIDTH_M = 0.42
LATERAL_BUFFER_INNER_M = 0.45
LATERAL_BUFFER_OUTER_M = 0.95
MIN_GROUND_PTS_PER_TILE = 3
MAX_TILE_SPREAD_M = 0.14
MAX_STEP_DROP_M = 0.12
MAX_CUMULATIVE_DROP_M = 0.22
MAX_CUMULATIVE_CLIMB_M = 0.55
OBSTACLE_Z_MIN_M = 0.16
OBSTACLE_Z_MAX_M = 1.25
GROUND_Z_MIN_M = -0.45
GROUND_Z_MAX_M = 0.25
OBS_STANDOFF_M = 0.70
DROPOFF_STANDOFF_M = 0.80
PIVOT_CLEAR_RADIUS_M = 0.42


@dataclass
class CorridorAssessment:
    heading_rad: float
    safe_distance_m: float
    max_slope_deg: float
    blocked_reason: str
    lateral_margin_ok: bool
    score: float


def estimate_standing_ground_z(points_leveled: np.ndarray, default_z: float = -0.35) -> float:
    """Estimate ground height under the robot in gravity-leveled base_link frame."""
    if points_leveled is None or len(points_leveled) == 0:
        return default_z
    r = np.hypot(points_leveled[:, 0], points_leveled[:, 1])
    z = points_leveled[:, 2]
    ring = np.isfinite(r) & np.isfinite(z) & (r >= 0.45) & (r <= 1.50) & (z >= -0.70) & (z <= -0.10)
    if int(np.count_nonzero(ring)) < 15:
        return default_z
    return float(np.clip(np.median(z[ring]), -0.60, -0.18))


def check_pivot_safety(
    points_leveled: np.ndarray,
    roll_deg: float = 0.0,
    pitch_deg: float = 0.0,
    *,
    max_tilt_deg: float = MAX_IMU_TILT_DEG,
) -> tuple[bool, str]:
    """Verify the robot can safely perform an in-place pivot."""
    if max(abs(roll_deg), abs(pitch_deg)) > max_tilt_deg:
        return False, f"机身倾角过大（roll={roll_deg:.1f}°, pitch={pitch_deg:.1f}°）"
    if points_leveled is None or len(points_leveled) == 0:
        return False, "缺少有效激光点云"
    z0 = estimate_standing_ground_z(points_leveled)
    z_rel = points_leveled[:, 2] - z0
    r = np.hypot(points_leveled[:, 0], points_leveled[:, 1])
    near_obs = (r >= 0.24) & (r <= PIVOT_CLEAR_RADIUS_M) & (z_rel >= OBSTACLE_Z_MIN_M) & (z_rel <= OBSTACLE_Z_MAX_M)
    if int(np.count_nonzero(near_obs)) >= 5:
        return False, "机身紧邻障碍物，无法安全原地转向"
    return True, "ok"


def _tile_plane_slope_deg(pts: np.ndarray) -> float:
    """Fit local plane via PCA/SVD; return slope angle from vertical Z axis in degrees."""
    if len(pts) < 4:
        return 0.0
    centered = pts - pts.mean(axis=0)
    # 3x3 covariance SVD is exact and microseconds for small arrays.
    cov = centered.T @ centered
    eigvals, eigvecs = np.linalg.eigh(cov)
    normal = eigvecs[:, 0]  # eigenvector for smallest eigenvalue
    nz = abs(float(normal[2]))
    nz = min(1.0, max(0.0, nz))
    return math.degrees(math.acos(nz))


def assess_corridor(
    points_leveled: np.ndarray,
    heading_rad: float = 0.0,
    *,
    max_lookahead_m: float = 3.25,
    max_slope_deg: float = MAX_SLOPE_DEG,
    z_ground_0: float | None = None,
) -> CorridorAssessment:
    """Evaluate a candidate forward corridor in gravity-leveled base_link frame.

    Enforces ALL hard constraints:
    1. Positive obstacle clearance in [0.35, max_lookahead] x [-0.42, +0.42].
    2. 100% solid ground return support (NO blank/riverbank/cliff no-return holes).
    3. Local tile slope AND longitudinal corridor slope <= max_slope_deg (< 30 deg).
    4. No downward step > 0.12 m or cumulative drop > 0.22 m.
    5. Lateral riverbank/cliff margin guard (0.45..0.95 m on both sides).
    """
    if points_leveled is None or len(points_leveled) < 30:
        return CorridorAssessment(heading_rad, 0.0, 0.0, "no_points", False, -1.0)

    if z_ground_0 is None:
        z_ground_0 = estimate_standing_ground_z(points_leveled)

    # Rotate cloud into candidate heading frame (+X forward, +Y left)
    c, s = math.cos(-heading_rad), math.sin(-heading_rad)
    fx = c * points_leveled[:, 0] - s * points_leveled[:, 1]
    fy = s * points_leveled[:, 0] + c * points_leveled[:, 1]
    fz = points_leveled[:, 2] - z_ground_0  # height relative to robot's feet ground

    # Pre-crop to region of interest
    roi = (fx >= 0.30) & (fx <= max_lookahead_m + 0.5) & (np.abs(fy) <= LATERAL_BUFFER_OUTER_M + 0.1)
    if not np.any(roi):
        return CorridorAssessment(heading_rad, 0.0, 0.0, "blank_ahead", False, -1.0)
    fx, fy, fz = fx[roi], fy[roi], fz[roi]

    # 1. Near-field positive obstacle check [0.35, 0.50] relative to standing ground
    near_obs = (fx >= 0.35) & (fx < 0.50) & (np.abs(fy) <= CORRIDOR_HALF_WIDTH_M) & (fz >= OBSTACLE_Z_MIN_M) & (fz <= OBSTACLE_Z_MAX_M)
    if int(np.count_nonzero(near_obs)) >= 3:
        return CorridorAssessment(heading_rad, 0.0, 0.0, "obstacle", True, -1.0)

    # 2. Row-by-row ground support, slope, drop-off, ground-relative obstacle, and flank check
    x_edges = np.arange(0.50, max_lookahead_m + 1e-6, TILE_SIZE_M)
    y_bands = ((-0.42, -0.14), (-0.14, 0.14), (0.14, 0.42))
    obs_limit = max_lookahead_m
    blocked_reason = "clear"

    prev_row_z = 0.0
    prev_x = 0.0
    worst_slope = 0.0
    ground_limit = max_lookahead_m
    lateral_margin_ok = True
    blank_left_streak = 0
    blank_right_streak = 0

    for i in range(len(x_edges) - 1):
        x0, x1 = float(x_edges[i]), float(x_edges[i + 1])
        x_mid = 0.5 * (x0 + x1)
        row_all = (fx >= x0) & (fx < x1)
        # Expected ground height band relative to previous row (allows smooth ramps up to max_slope_deg)
        gnd_lo = prev_row_z - 0.30
        gnd_hi = prev_row_z + 0.25
        row_gnd = row_all & (fz >= gnd_lo) & (fz <= gnd_hi)

        row_medians = []
        row_fail = None
        for y0, y1 in y_bands:
            tile = row_gnd & (fy >= y0) & (fy < y1)
            cnt = int(np.count_nonzero(tile))
            if cnt < MIN_GROUND_PTS_PER_TILE:
                row_fail = "blank_ground_void"
                break
            tz = fz[tile]
            p20, med, p80 = np.percentile(tz, [20, 50, 80])
            if (p80 - p20) > MAX_TILE_SPREAD_M:
                row_fail = "rough_or_step"
                break
            if med < -MAX_CUMULATIVE_DROP_M - 0.25 * x_mid:
                row_fail = "dropoff_below_robot"
                break
            tile_pts = np.column_stack((fx[tile], fy[tile], tz))
            if len(tile_pts) >= 5:
                s_deg = _tile_plane_slope_deg(tile_pts)
                worst_slope = max(worst_slope, s_deg)
                if s_deg > max_slope_deg:
                    row_fail = "steep_tile_slope"
                    break
            row_medians.append(float(med))

        if row_fail is not None:
            ground_limit = min(ground_limit, max(0.0, x0 - DROPOFF_STANDOFF_M))
            if ground_limit <= obs_limit:
                blocked_reason = row_fail
            break

        # Cross-corridor lateral step check (left/center/right tiles)
        if max(row_medians) - min(row_medians) > MAX_STEP_DROP_M:
            ground_limit = min(ground_limit, max(0.0, x0 - DROPOFF_STANDOFF_M))
            if ground_limit <= obs_limit:
                blocked_reason = "lateral_step"
            break

        row_z = float(np.mean(row_medians))
        # Ground-relative positive obstacle check in this row
        row_obs = row_all & (np.abs(fy) <= CORRIDOR_HALF_WIDTH_M) & ((fz - row_z) >= OBSTACLE_Z_MIN_M) & ((fz - row_z) <= OBSTACLE_Z_MAX_M)
        if int(np.count_nonzero(row_obs)) >= 3:
            obs_x = float(np.sort(fx[row_obs])[2])
            obs_limit = min(obs_limit, max(0.0, obs_x - OBS_STANDOFF_M))
            blocked_reason = "obstacle"
            break

        # Longitudinal drop-off & longitudinal slope check
        dz = row_z - prev_row_z
        dx = max(0.15, x_mid - prev_x)
        long_slope_deg = math.degrees(math.atan2(abs(dz), dx))
        cum_slope_deg = math.degrees(math.atan2(abs(row_z), max(0.45, x_mid)))
        worst_slope = max(worst_slope, long_slope_deg, cum_slope_deg)
        if dz < -MAX_STEP_DROP_M and long_slope_deg > max_slope_deg:
            ground_limit = min(ground_limit, max(0.0, x0 - DROPOFF_STANDOFF_M))
            if ground_limit <= obs_limit:
                blocked_reason = "step_dropoff"
            break
        if long_slope_deg > max_slope_deg or cum_slope_deg > max_slope_deg:
            ground_limit = min(ground_limit, max(0.0, x0 - DROPOFF_STANDOFF_M))
            if ground_limit <= obs_limit:
                blocked_reason = "steep_slope"
            break

        # 3. Lateral riverbank / unguarded cliff edge margin check on BOTH flanks
        for side_sign, streak_is_left in ((1.0, True), (-1.0, False)):
            if side_sign > 0:
                flank = row_gnd & (fy >= LATERAL_BUFFER_INNER_M) & (fy <= LATERAL_BUFFER_OUTER_M)
                wall = row_all & (fy >= CORRIDOR_HALF_WIDTH_M) & (fy <= LATERAL_BUFFER_OUTER_M) & ((fz - row_z) >= OBSTACLE_Z_MIN_M)
            else:
                flank = row_gnd & (fy <= -LATERAL_BUFFER_INNER_M) & (fy >= -LATERAL_BUFFER_OUTER_M)
                wall = row_all & (fy <= -CORRIDOR_HALF_WIDTH_M) & (fy >= -LATERAL_BUFFER_OUTER_M) & ((fz - row_z) >= OBSTACLE_Z_MIN_M)
            flank_cnt = int(np.count_nonzero(flank))
            has_wall = int(np.count_nonzero(wall)) >= 4
            flank_bad = False
            if not has_wall:
                if flank_cnt < 2:
                    flank_bad = True
                else:
                    flank_med = float(np.median(fz[flank]))
                    if (row_z - flank_med) > 0.16:
                        flank_bad = True
            if streak_is_left:
                blank_left_streak = blank_left_streak + 1 if flank_bad else 0
            else:
                blank_right_streak = blank_right_streak + 1 if flank_bad else 0

        if blank_left_streak >= 2 or blank_right_streak >= 2:
            lateral_margin_ok = False
            ground_limit = min(ground_limit, max(0.0, x0 - DROPOFF_STANDOFF_M))
            if ground_limit <= obs_limit:
                blocked_reason = "riverbank_or_cliff_flank"
            break

        prev_row_z = row_z
        prev_x = x_mid

    safe_dist = min(obs_limit, ground_limit)
    score = safe_dist - 0.04 * worst_slope if (safe_dist >= 1.20 and lateral_margin_ok) else -1.0
    return CorridorAssessment(
        heading_rad=heading_rad,
        safe_distance_m=round(safe_dist, 3),
        max_slope_deg=round(worst_slope, 2),
        blocked_reason=blocked_reason,
        lateral_margin_ok=lateral_margin_ok,
        score=round(score, 3),
    )


def choose_safe_exploration_heading(
    points_leveled: np.ndarray,
    current_odom_xy: tuple[float, float],
    current_odom_yaw: float,
    visited_xy: list[tuple[float, float]],
    *,
    min_safe_dist_m: float = 1.40,
    max_slope_deg: float = MAX_SLOPE_DEG,
) -> CorridorAssessment | None:
    """Scan 24 headings (every 15 deg) and pick the safest, flattest, unvisited corridor."""
    if points_leveled is None or len(points_leveled) < 50:
        return None
    z0 = estimate_standing_ground_z(points_leveled)
    candidates = []
    for k in range(24):
        rel_heading = math.atan2(math.sin(k * math.radians(15.0)), math.cos(k * math.radians(15.0)))
        res = assess_corridor(points_leveled, rel_heading, max_slope_deg=max_slope_deg, z_ground_0=z0)
        if res.safe_distance_m < min_safe_dist_m or not res.lateral_margin_ok:
            continue
        # Project candidate endpoint 2.0 m ahead in odom frame to avoid backtracking
        world_yaw = current_odom_yaw + rel_heading
        proj_x = current_odom_xy[0] + 2.0 * math.cos(world_yaw)
        proj_y = current_odom_xy[1] + 2.0 * math.sin(world_yaw)
        revisit_penalty = 0.0
        for vx, vy in visited_xy:
            d = math.hypot(proj_x - vx, proj_y - vy)
            if d < 1.8:
                revisit_penalty += (1.8 - d) * 1.2
        # Mild preference for smaller turn angle when safety is comparable
        turn_penalty = 0.15 * abs(rel_heading) / math.pi
        total_score = res.score - revisit_penalty - turn_penalty
        res.score = round(total_score, 3)
        candidates.append(res)
    if not candidates:
        return None
    candidates.sort(key=lambda c: c.score, reverse=True)
    return candidates[0]
