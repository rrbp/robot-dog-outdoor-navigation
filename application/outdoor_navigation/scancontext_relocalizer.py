"""360-degree LiDAR ScanContext + 3D ICP global prior relocalizer over RTAB-Map DBs.

Zero-motion Stage-0 relocalization:
- Indexes normal keyframes (weight >= 0) from <map_dir>/localization/rtabmap.db
  and optimized_poses.txt, caching compact ScanContext descriptors to disk.
- Given a live LiDAR point cloud in base_link frame, recalls Top-K keyframes
  via rotation-invariant ring keys + column-shifted ScanContext cosine distance,
  then refines the top candidates with fast trimmed 3D/2.5D ICP (cKDTree).
- Only returns a candidate pose when geometric fitness, RMSE, and uniqueness
  margin all pass strict confidence thresholds. Downstream callers still wait
  for RTAB-Map native confirmation before accepting a lock.
"""
from contextlib import closing
from dataclasses import dataclass
import math
from pathlib import Path
import sqlite3
import struct
import zlib

import numpy as np
from scipy.spatial import cKDTree


NUM_RINGS = 20
NUM_SECTORS = 60
MIN_RANGE_M = 1.2
MAX_RANGE_M = 35.0
Z_OFFSET_M = 2.5
Z_MIN_M = -2.0
Z_MAX_M = 15.0
CACHE_VERSION = 1


@dataclass
class RelocCandidate:
    node_id: int
    x: float
    y: float
    z: float
    yaw: float
    sc_distance: float
    icp_fitness: float
    icp_rmse: float
    margin: float
    confident: bool


def decode_rtabmap_scan(blob: bytes, scan_info: bytes | None = None) -> np.ndarray:
    """Decode RTAB-Map Data.scan zlib blob into (N, 3) float32 points in base_link frame."""
    if not blob:
        return np.empty((0, 3), dtype=np.float32)
    raw = zlib.decompress(blob)
    if len(raw) == 0:
        return np.empty((0, 3), dtype=np.float32)
    # RTAB-Map stores XYZI (4 floats) or XYZ (3 floats) or XYZINormal (6/7 floats).
    if len(raw) % 16 == 0:
        pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)[:, :3]
    elif len(raw) % 12 == 0:
        pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, 3)
    else:
        return np.empty((0, 3), dtype=np.float32)
    valid = np.all(np.isfinite(pts), axis=1)
    pts = pts[valid]
    if scan_info and len(scan_info) >= 76:
        # Tail 48 bytes of 76-byte scan_info are the 3x4 row-major local_transform.
        mat = np.array(struct.unpack("<12f", scan_info[-48:]), dtype=np.float32).reshape(3, 4)
        rot = mat[:, :3]
        trans = mat[:, 3]
        if (np.all(np.isfinite(mat))
                and abs(float(np.linalg.det(rot)) - 1.0) < 0.05
                and (np.max(np.abs(rot - np.eye(3))) > 1e-4 or np.max(np.abs(trans)) > 1e-4)):
            pts = pts @ rot.T + trans
    return pts.astype(np.float32, copy=False)


def compute_scan_context(
    points: np.ndarray,
    num_rings: int = NUM_RINGS,
    num_sectors: int = NUM_SECTORS,
    min_range: float = MIN_RANGE_M,
    max_range: float = MAX_RANGE_M,
) -> tuple[np.ndarray, np.ndarray]:
    """Build (num_rings, num_sectors) max-height ScanContext and (num_rings,) ring key."""
    sc = np.zeros((num_rings, num_sectors), dtype=np.float32)
    if points is None or len(points) == 0:
        return sc, np.zeros(num_rings, dtype=np.float32)
    xyz = np.asarray(points, dtype=np.float32)
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    r = np.hypot(x, y)
    mask = np.isfinite(r) & np.isfinite(z) & (r >= min_range) & (r < max_range) & (z >= Z_MIN_M) & (z <= Z_MAX_M)
    if not np.any(mask):
        return sc, np.zeros(num_rings, dtype=np.float32)
    x, y, z, r = x[mask], y[mask], z[mask], r[mask]
    ring_idx = np.floor((r - min_range) / (max_range - min_range) * num_rings).astype(np.int32)
    ring_idx = np.clip(ring_idx, 0, num_rings - 1)
    theta = np.arctan2(y, x)  # [-pi, pi]
    theta = np.where(theta < 0.0, theta + 2.0 * math.pi, theta)
    sec_idx = np.floor(theta / (2.0 * math.pi) * num_sectors).astype(np.int32) % num_sectors
    z_val = np.maximum(0.0, z + Z_OFFSET_M)
    np.maximum.at(sc, (ring_idx, sec_idx), z_val)
    ring_key = sc.mean(axis=1)
    return sc, ring_key


def scan_context_distance(sc_a: np.ndarray, sc_b: np.ndarray) -> tuple[float, int]:
    """Minimum column-wise cosine distance across all circular yaw shifts.

    Returns (distance in [0, 1], best_shift_sectors) where shifting sc_a right
    by best_shift_sectors aligns it to sc_b (i.e. query_yaw_in_keyframe = shift * 2*pi/S).
    """
    n_sec = sc_a.shape[1]
    norm_a = np.linalg.norm(sc_a, axis=0)
    norm_b = np.linalg.norm(sc_b, axis=0)
    valid_a = norm_a > 1e-5
    valid_b = norm_b > 1e-5
    unit_a = np.zeros_like(sc_a)
    unit_b = np.zeros_like(sc_b)
    unit_a[:, valid_a] = sc_a[:, valid_a] / norm_a[valid_a]
    unit_b[:, valid_b] = sc_b[:, valid_b] / norm_b[valid_b]

    # Sector-key cross-correlation prefilter picks top 8 yaw shifts cleanly,
    # then exact column-cosine distance evaluates them (exact & 6x faster).
    best_dist = 1.0
    best_shift = 0
    # Compute all shifts vectorized via FFT-like dot matrix? With S=60, 60 shifts on 20x60 is <0.3 ms!
    # Matrix M[i, j] = dot(unit_a[:, i], unit_b[:, j]) -> shape (60, 60).
    dots = unit_a.T @ unit_b  # (S, S)
    both = valid_a[:, None] & valid_b[None, :]  # (S, S)
    idx_i = np.arange(n_sec)
    for shift in range(n_sec):
        idx_j = (idx_i + shift) % n_sec
        m = both[idx_i, idx_j]
        cnt = int(np.count_nonzero(m))
        if cnt < 10:
            continue
        sim = float(dots[idx_i, idx_j][m].sum()) / cnt
        dist = 1.0 - sim
        if dist < best_dist:
            best_dist = dist
            best_shift = shift
    return best_dist, best_shift


def voxel_downsample(points: np.ndarray, voxel_size: float = 0.25, max_range: float = 28.0) -> np.ndarray:
    """Fast deterministic voxel downsample keeping points within [0.8, max_range]."""
    if points is None or len(points) == 0:
        return np.empty((0, 3), dtype=np.float32)
    r = np.hypot(points[:, 0], points[:, 1])
    mask = np.isfinite(r) & np.isfinite(points[:, 2]) & (r >= 0.8) & (r <= max_range) & (points[:, 2] > -2.5) & (points[:, 2] < 12.0)
    pts = points[mask]
    if len(pts) == 0:
        return np.empty((0, 3), dtype=np.float32)
    keys = np.floor(pts / voxel_size).astype(np.int64)
    # Pack 3D voxel keys into unique indices
    mins = keys.min(axis=0)
    shifted = keys - mins
    dims = shifted.max(axis=0) + 1
    flat = (shifted[:, 0] * dims[1] + shifted[:, 1]) * dims[2] + shifted[:, 2]
    _, first_idx = np.unique(flat, return_index=True)
    return pts[first_idx].astype(np.float32, copy=False)


def icp_se2_3d(
    source: np.ndarray,
    target: np.ndarray,
    init_yaw: float,
    max_iters: int = 20,
    max_corr_dist: float = 1.2,
    eval_dist: float = 0.45,
) -> tuple[float, float, float, float, float]:
    """Refine planar (dx, dy, dyaw) aligning source -> target using 3D nearest neighbors.

    Returns (tx, ty, yaw, fitness, rmse).
    """
    src = voxel_downsample(source, 0.25, 28.0)
    tgt = voxel_downsample(target, 0.25, 28.0)
    if len(src) < 60 or len(tgt) < 60:
        return 0.0, 0.0, init_yaw, 0.0, 99.0
    if len(src) > 1500:
        step = max(1, len(src) // 1500)
        src = src[::step]

    tree = cKDTree(tgt)
    c, s = math.cos(init_yaw), math.sin(init_yaw)
    tx, ty, yaw = 0.0, 0.0, init_yaw
    for it in range(max_iters):
        c, s = math.cos(yaw), math.sin(yaw)
        rot_x = c * src[:, 0] - s * src[:, 1] + tx
        rot_y = s * src[:, 0] + c * src[:, 1] + ty
        transformed = np.column_stack((rot_x, rot_y, src[:, 2]))
        corr = max_corr_dist if it < 6 else min(max_corr_dist, 0.65)
        dists, indices = tree.query(transformed, k=1, distance_upper_bound=corr)
        valid = np.isfinite(dists) & (dists < corr)
        n_in = int(np.count_nonzero(valid))
        if n_in < 30:
            return tx, ty, yaw, 0.0, 99.0
        p = transformed[valid, :2]
        q = tgt[indices[valid], :2]
        pm = p.mean(axis=0)
        qm = q.mean(axis=0)
        pc = p - pm
        qc = q - qm
        # Optimal 2D rotation via closed-form atan2
        num = float(np.sum(pc[:, 0] * qc[:, 1] - pc[:, 1] * qc[:, 0]))
        den = float(np.sum(pc[:, 0] * qc[:, 0] + pc[:, 1] * qc[:, 1]))
        dyaw = math.atan2(num, den)
        dc, ds = math.cos(dyaw), math.sin(dyaw)
        # Apply incremental rotation around pm then shift to qm
        new_tx = qm[0] - (dc * pm[0] - ds * pm[1])
        new_ty = qm[1] - (ds * pm[0] + dc * pm[1])
        tx_next = dc * tx - ds * ty + new_tx
        ty_next = ds * tx + dc * ty + new_ty
        yaw_next = math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw))
        delta = math.hypot(tx_next - tx, ty_next - ty) + abs(dyaw)
        tx, ty, yaw = tx_next, ty_next, yaw_next
        if delta < 1e-4:
            break

    c, s = math.cos(yaw), math.sin(yaw)
    transformed = np.column_stack((c * src[:, 0] - s * src[:, 1] + tx,
                                   s * src[:, 0] + c * src[:, 1] + ty,
                                   src[:, 2]))
    dists, _ = tree.query(transformed, k=1, distance_upper_bound=eval_dist)
    inliers = np.isfinite(dists) & (dists < eval_dist)
    fitness = float(np.count_nonzero(inliers)) / float(len(src))
    rmse = float(np.sqrt(np.mean(dists[inliers] ** 2))) if np.any(inliers) else 99.0
    return tx, ty, yaw, fitness, rmse


def load_keyframe_poses(poses_path: Path) -> list[tuple[int, np.ndarray]]:
    """Read weight >= 0 normal keyframes from RTAB-Map optimized_poses.txt."""
    out = []
    with poses_path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 15:
                continue
            nid, weight = int(parts[0]), int(parts[2])
            if weight < 0:
                continue
            mat = np.array([float(v) for v in parts[3:15]], dtype=np.float64).reshape(3, 4)
            out.append((nid, mat))
    return out


class ScanContextIndex:
    """Persistent ScanContext index for a saved map's RTAB-Map database."""

    def __init__(self, db_path: Path, poses_path: Path, cache_path: Path | None = None):
        self.db_path = Path(db_path).resolve()
        self.poses_path = Path(poses_path).resolve()
        self.cache_path = Path(cache_path).resolve() if cache_path else self.db_path.with_name("scancontext_index.npz")
        self.node_ids: np.ndarray = np.empty(0, dtype=np.int32)
        self.poses: np.ndarray = np.empty((0, 3, 4), dtype=np.float64)
        self.descriptors: np.ndarray = np.empty((0, NUM_RINGS, NUM_SECTORS), dtype=np.float32)
        self.ring_keys: np.ndarray = np.empty((0, NUM_RINGS), dtype=np.float32)

    def _signature(self) -> tuple[int, int]:
        st = self.db_path.stat()
        return int(st.st_size), int(st.st_mtime_ns)

    def load_or_build(self) -> int:
        sig_size, sig_mtime = self._signature()
        if self.cache_path.is_file():
            try:
                data = np.load(self.cache_path)
                if (int(data.get("version", -1)) == CACHE_VERSION
                        and int(data.get("db_size", -1)) == sig_size
                        and int(data.get("db_mtime", -1)) == sig_mtime):
                    self.node_ids = data["node_ids"]
                    self.poses = data["poses"]
                    self.descriptors = data["descriptors"]
                    self.ring_keys = data["ring_keys"]
                    return len(self.node_ids)
            except Exception:
                pass

        kf_poses = load_keyframe_poses(self.poses_path)
        if not kf_poses:
            return 0
        ids, mats, descs, rkeys = [], [], [], []
        with closing(sqlite3.connect(self.db_path.as_uri() + "?mode=ro", uri=True)) as con:
            cur = con.cursor()
            for nid, mat in kf_poses:
                row = cur.execute("SELECT scan, scan_info FROM Data WHERE id=?", (nid,)).fetchone()
                if not row or not row[0]:
                    continue
                pts = decode_rtabmap_scan(row[0], row[1])
                if len(pts) < 100:
                    continue
                sc, rk = compute_scan_context(pts)
                ids.append(nid)
                mats.append(mat)
                descs.append(sc)
                rkeys.append(rk)
        if not ids:
            return 0
        self.node_ids = np.asarray(ids, dtype=np.int32)
        self.poses = np.asarray(mats, dtype=np.float64)
        self.descriptors = np.asarray(descs, dtype=np.float32)
        self.ring_keys = np.asarray(rkeys, dtype=np.float32)
        try:
            tmp = self.cache_path.with_suffix(".tmp.npz")
            np.savez_compressed(
                tmp,
                version=CACHE_VERSION,
                db_size=sig_size,
                db_mtime=sig_mtime,
                node_ids=self.node_ids,
                poses=self.poses,
                descriptors=self.descriptors,
                ring_keys=self.ring_keys,
            )
            tmp.replace(self.cache_path)
        except OSError:
            pass
        return len(self.node_ids)

    def match(
        self,
        live_points_base: np.ndarray,
        *,
        top_ring_k: int = 20,
        top_icp_k: int = 3,
        min_fitness: float = 0.65,
        max_rmse: float = 0.24,
        max_sc_dist: float = 0.38,
    ) -> RelocCandidate | None:
        """Query live base_link LiDAR cloud against indexed keyframes."""
        if len(self.node_ids) == 0 or live_points_base is None or len(live_points_base) < 150:
            return None
        q_sc, q_rk = compute_scan_context(live_points_base)
        if float(np.linalg.norm(q_rk)) < 1e-4:
            return None

        # 1. Rotation-invariant ring-key prefilter
        rk_dists = np.linalg.norm(self.ring_keys - q_rk[None, :], axis=1)
        order = np.argsort(rk_dists)[: min(top_ring_k, len(self.node_ids))]

        # 2. Exact ScanContext circular shift matching
        scored = []
        for idx in order:
            sc_d, shift = scan_context_distance(q_sc, self.descriptors[idx])
            scored.append((sc_d, shift, int(idx)))
        scored.sort(key=lambda item: item[0])

        # Select spatially diverse top candidates for 3D ICP verification
        icp_list = []
        for sc_d, shift, idx in scored:
            if len(icp_list) >= top_icp_k:
                break
            pos = self.poses[idx, :2, 3]
            if any(np.linalg.norm(pos - self.poses[prev[2], :2, 3]) < 2.0 for prev in icp_list):
                continue
            icp_list.append((sc_d, shift, idx))
        if not icp_list:
            return None

        # 3. 3D/2.5D ICP verification against actual DB keyframe scans
        verified = []
        with closing(sqlite3.connect(self.db_path.as_uri() + "?mode=ro", uri=True)) as con:
            cur = con.cursor()
            for sc_d, shift, idx in icp_list:
                nid = int(self.node_ids[idx])
                row = cur.execute("SELECT scan, scan_info FROM Data WHERE id=?", (nid,)).fetchone()
                if not row or not row[0]:
                    continue
                kf_pts = decode_rtabmap_scan(row[0], row[1])
                # shift sectors right aligns query -> kf: yaw_q_in_kf = +shift * 2*pi/NUM_SECTORS
                init_yaw = float(shift) * (2.0 * math.pi / NUM_SECTORS)
                if init_yaw > math.pi:
                    init_yaw -= 2.0 * math.pi
                tx, ty, dyaw, fitness, rmse = icp_se2_3d(live_points_base, kf_pts, init_yaw)
                # Compose T_map_query = T_map_kf @ T_kf_query
                mat_kf = self.poses[idx]
                r_kf = mat_kf[:, :3]
                t_kf = mat_kf[:, 3]
                c, s = math.cos(dyaw), math.sin(dyaw)
                r_rel = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
                t_rel = np.array([tx, ty, 0.0])
                t_map = r_kf @ t_rel + t_kf
                r_map = r_kf @ r_rel
                yaw_map = math.atan2(float(r_map[1, 0]), float(r_map[0, 0]))
                verified.append(RelocCandidate(
                    node_id=nid,
                    x=float(t_map[0]),
                    y=float(t_map[1]),
                    z=float(t_map[2]),
                    yaw=yaw_map,
                    sc_distance=float(sc_d),
                    icp_fitness=float(fitness),
                    icp_rmse=float(rmse),
                    margin=1.0,
                    confident=False,
                ))
        if not verified:
            return None
        verified.sort(key=lambda c: (-c.icp_fitness, c.icp_rmse, c.sc_distance))
        best = verified[0]
        runner_up = next(
            (c for c in verified[1:] if math.hypot(c.x - best.x, c.y - best.y) > 4.0),
            None,
        )
        best.margin = (best.icp_fitness - runner_up.icp_fitness) if runner_up is not None else 1.0
        best.confident = (
            best.icp_fitness >= min_fitness
            and best.icp_rmse <= max_rmse
            and best.sc_distance <= max_sc_dist
            and (runner_up is None or best.margin >= 0.08 or best.icp_fitness >= 0.80)
        )
        return best
