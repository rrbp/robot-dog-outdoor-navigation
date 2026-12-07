"""Estimate a camera-to-body transform from recorded depth/LiDAR geometry only.

The CAD origin is an initial guess, never an asserted optical centre. Training
and held-out observations are saved separately so a fit is not its own evidence.
"""
import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

PROJECT = Path('/home/zhaolab/outdoor_navigation')
DATASET = Path('/home/zhaolab/Data/benchmark_data/20261102_195714_927669_outdoor_walk01')
SCANS = PROJECT / 'tests/output/outdoor_walk01_full_v2/decoded'
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_initial_stationary'
START_UTC_NS = 1793620672000000000
TRAIN_SECONDS = [1., 3., 5.]
HOLDOUT_SECONDS = [2., 4., 6.]
DEPTH_STRIDE = 4
DEPTH_RANGE_M = [.5, 8.]
VOXEL_M = .05
MATCH_DISTANCE_M = .15
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])


def load_pairs(seconds, scan_rows, depth_rows, calibration):
    """Pair independently stamped observations and build local LiDAR surface normals."""
    k = calibration['depth']['intrinsic']
    factory = calibration['depth_to_rgb']
    r_color_depth = np.array(factory['rotation']).reshape(3, 3)
    t_color_depth = np.array(factory['translation_mm']) * .001
    r_body_lidar = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    t_body_lidar = np.array([.10011, 0, .09874])
    pairs = []
    for second in seconds:
        desired_ns = START_UTC_NS + int(second * 1e9)
        depth_row = min(depth_rows, key=lambda row: abs(int(row['global_us']) * 1000 - desired_ns))
        depth_ns = int(depth_row['global_us']) * 1000
        scan_row = min(scan_rows, key=lambda row: abs((int(row['start_utc_ns']) + int(row['end_utc_ns'])) // 2 - depth_ns))
        z = np.asarray(Image.open(DATASET / depth_row['path'])) * float(depth_row['depth_scale_mm']) * .001
        v, u = np.indices(z.shape)
        selected = (z >= DEPTH_RANGE_M[0]) & (z <= DEPTH_RANGE_M[1]) & (u % DEPTH_STRIDE == 0) & (v % DEPTH_STRIDE == 0)
        source = np.column_stack(((u[selected] - k['cx']) * z[selected] / k['fx'],
                                  (v[selected] - k['cy']) * z[selected] / k['fy'], z[selected]))
        source = source @ r_color_depth.T + t_color_depth
        _, first = np.unique(np.floor(source / VOXEL_M), axis=0, return_index=True)
        source = source[np.sort(first)]
        raw = np.fromfile(SCANS / scan_row['path'], dtype=POINT_DTYPE)
        target = np.column_stack((raw['x'], raw['y'], raw['z'])) @ r_body_lidar.T + t_body_lidar
        target = target[(target[:, 0] > .3) & (np.linalg.norm(target, axis=1) < 10.)]
        _, first = np.unique(np.floor(target / VOXEL_M), axis=0, return_index=True)
        target = target[np.sort(first)]
        tree = cKDTree(target)
        distances, neighbors = tree.query(target, k=20)
        patch = target[neighbors] - target[neighbors].mean(axis=1, keepdims=True)
        values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', patch, patch) / 20)
        # A local plane needs small thickness and nearby support. These are
        # geometric correspondence criteria, not data-recovery fallbacks.
        planar = (values[:, 0] / values.sum(axis=1) < .03) & (distances[:, -1] < .35)
        target, normals = target[planar], vectors[planar, :, 0]
        pairs.append(dict(source=source, target=target, normals=normals, tree=cKDTree(target),
                          depth_frame=int(depth_row['frame_id']), depth_utc_ns=depth_ns,
                          lidar_frame=int(scan_row['frame_index']),
                          lidar_start_utc_ns=int(scan_row['start_utc_ns']),
                          lidar_end_utc_ns=int(scan_row['end_utc_ns'])))
    return pairs


def correspondences(pairs, transform):
    rotation = Rotation.from_rotvec(transform[:3]).as_matrix()
    source_points, surface_points, normals = [], [], []
    for pair in pairs:
        predicted = pair['source'] @ rotation.T + transform[3:]
        distance, ids = pair['tree'].query(predicted)
        matched = distance < MATCH_DISTANCE_M
        source_points.append(pair['source'][matched])
        surface_points.append(pair['target'][ids[matched]])
        normals.append(pair['normals'][ids[matched]])
    return np.concatenate(source_points), np.concatenate(surface_points), np.concatenate(normals)


def residual(transform, source, target, normals):
    predicted = source @ Rotation.from_rotvec(transform[:3]).as_matrix().T + transform[3:]
    return np.einsum('ij,ij->i', predicted - target, normals)


def metrics(pairs, transform):
    rotation = Rotation.from_rotvec(transform[:3]).as_matrix()
    report = []
    for pair in pairs:
        predicted = pair['source'] @ rotation.T + transform[3:]
        distance, ids = pair['tree'].query(predicted)
        matched = distance < MATCH_DISTANCE_M
        errors = np.einsum('ij,ij->i', predicted[matched] - pair['target'][ids[matched]], pair['normals'][ids[matched]])
        report.append(dict(depth_frame=pair['depth_frame'], depth_utc_ns=pair['depth_utc_ns'],
                           lidar_frame=pair['lidar_frame'], lidar_start_utc_ns=pair['lidar_start_utc_ns'],
                           lidar_end_utc_ns=pair['lidar_end_utc_ns'], source_points=len(predicted),
                           matched_points=int(matched.sum()), match_fraction=float(matched.mean()),
                           point_plane_rmse_m=float(np.sqrt(np.mean(errors ** 2))),
                           point_plane_abs_p50_m=float(np.percentile(np.abs(errors), 50)),
                           point_plane_abs_p90_m=float(np.percentile(np.abs(errors), 90)),
                           nearest_surface_p50_m=float(np.percentile(distance, 50)),
                           nearest_surface_p90_m=float(np.percentile(distance, 90))))
    return report


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    calibration = json.loads((DATASET / 'calibration/camera.json').read_text())
    with (SCANS / 'scans.csv').open() as file:
        scan_rows = list(csv.DictReader(file))
    with (DATASET / 'depth.csv').open() as file:
        depth_rows = list(csv.DictReader(file))
    train = load_pairs(TRAIN_SECONDS, scan_rows, depth_rows, calibration)
    heldout = load_pairs(HOLDOUT_SECONDS, scan_rows, depth_rows, calibration)
    rotation = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    initial = np.r_[Rotation.from_matrix(rotation).as_rotvec(), [.19711, 0, .0658988]]
    fitted = initial.copy()
    trace = []
    for iteration in range(20):
        source, target, normals = correspondences(train, fitted)
        solution = least_squares(residual, fitted, args=(source, target, normals),
                                 loss='soft_l1', f_scale=.02, max_nfev=30)
        fitted = solution.x
        trace.append(dict(iteration=iteration, correspondences=len(source),
                          point_plane_rmse_m=float(np.sqrt(np.mean(solution.fun ** 2))),
                          parameters=fitted.tolist()))
    source, target, normals = correspondences(train, fitted)
    solution = least_squares(residual, fitted, args=(source, target, normals), max_nfev=1)
    singular_values = np.linalg.svd(solution.jac, compute_uv=False)
    # Independent initial offsets reveal local geometric ambiguity. Each fit
    # uses training frames only; held-out frames never enter the optimizer.
    starts = []
    for shift in [[.05, 0, 0], [-.05, 0, 0], [0, .05, 0], [0, -.05, 0], [0, 0, .05], [0, 0, -.05]]:
        candidate = initial.copy()
        candidate[3:] += shift
        for _ in range(20):
            source, target, normals = correspondences(train, candidate)
            candidate = least_squares(residual, candidate, args=(source, target, normals),
                                      loss='soft_l1', f_scale=.02, max_nfev=30).x
        starts.append(dict(initial_shift_m=shift, fitted_parameters=candidate.tolist(),
                           translation_from_primary_m=float(np.linalg.norm(candidate[3:] - fitted[3:])),
                           rotation_from_primary_deg=float(np.rad2deg((Rotation.from_rotvec(candidate[:3]) * Rotation.from_rotvec(fitted[:3]).inv()).magnitude()))))
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(fitted[:3]).as_matrix()
    matrix[:3, 3] = fitted[3:]
    report = dict(status='saved-data geometric estimate; review held-out residuals and ambiguity before runtime use',
                  dataset=str(DATASET), base_frame='body IMU bounding-box proxy, nominal body axes',
                  source_frame='Gemini color optical frame', convention='p_base = R @ p_color + t; metres',
                  initial_guess='CAD origin used only as translation seed, ideal forward optical axes; not factory optical extrinsics',
                  base_from_camera_color_optical=matrix.tolist(),
                  initial_parameters=initial.tolist(), fitted_parameters=fitted.tolist(),
                  training_seconds=TRAIN_SECONDS, heldout_seconds=HOLDOUT_SECONDS,
                  training_initial=metrics(train, initial), training_fitted=metrics(train, fitted),
                  heldout_initial=metrics(heldout, initial), heldout_fitted=metrics(heldout, fitted),
                  jacobian_singular_values=singular_values.tolist(),
                  jacobian_condition=float(singular_values[0] / singular_values[-1]),
                  independent_initial_offsets=starts, iterations=trace,
                  limitations=['low-motion segments selected from recorded IMU; no moving-scan deskew used',
                               'held-out frames share the selected viewpoint; they test repeatability, not cross-scene accuracy',
                               'body IMU reference and lidar mounting remain nominal mechanical values',
                               'no measured ground-truth extrinsics or cross-sensor acquisition delay'])
    (OUTPUT / 'extrinsic_estimate.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: report[key] for key in ['status', 'base_from_camera_color_optical', 'heldout_fitted', 'jacobian_condition']}, indent=2))


if __name__ == '__main__':
    main()
