"""Limited multi-view rigid calibration/time profiles with LIO point deskew.

Positive offset means camera exposure is evaluated later than recorded global_us.
Depth scale, intrinsics, factory depth-to-colour and nominal I<-L stay fixed.
"""
import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

import estimate_camera_extrinsic as calibration

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_dynamic_audit'
INPUT = OUTPUT / 'input'
GROUP_A = [20., 30., 40., 122., 145.]
GROUP_B = [25., 38., 77., 105., 173.]
OFFSETS = [-.1, -.05, -.02, 0., .02, .05, .1]
START_NS = 1793620672000000000
NOMINAL_R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def fit(pairs, initial):
    fitted = initial.copy()
    for _ in range(20):
        source, target, normals = calibration.correspondences(pairs, fitted)
        fitted = least_squares(calibration.residual, fitted, args=(source, target, normals),
                               loss='soft_l1', f_scale=.02, max_nfev=30).x
    source, target, normals = calibration.correspondences(pairs, fitted)
    errors = calibration.residual(fitted, source, target, normals)
    rotated = source @ Rotation.from_rotvec(fitted[:3]).as_matrix().T
    jr = np.cross(rotated, normals)
    jt = normals - jr @ np.linalg.lstsq(jr, normals, rcond=None)[0]
    _, singular, direction = np.linalg.svd(jt / np.sqrt(len(jt)), full_matrices=False)
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(fitted[:3]).as_matrix()
    matrix[:3, 3] = fitted[3:]
    info = dict(base_from_color_optical=matrix.tolist(), parameters=fitted.tolist(),
                rotation_delta_from_nominal_body_deg=np.rad2deg(Rotation.from_matrix(matrix[:3, :3] @ NOMINAL_R.T).as_rotvec()).tolist(),
                robust_loss_mean=float(np.mean(2 * .02 ** 2 * (np.sqrt(1 + (errors / .02) ** 2) - 1))),
                translation_information_singular_values=singular.tolist(),
                translation_information_directions_body=direction.tolist())
    return fitted, info


factory = json.loads((PROJECT / 'tests/recording_metadata/camera.json').read_text())
selection = json.loads((INPUT / 'selection.json').read_text())
k = factory['depth']['intrinsic']
rd = np.array(factory['depth_to_rgb']['rotation']).reshape(3, 3)
td = np.array(factory['depth_to_rgb']['translation_mm']) * .001
rl = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
tl = np.array([.10011, 0, .09874])
with (PROJECT / 'tests/output/lio_full192s_reliable/trajectory.csv').open() as file:
    poses = list(csv.DictReader(file))
times = (np.array([int(row['utc_ns']) for row in poses]) - START_NS) * 1e-9
positions = np.array([[float(row[key]) for key in ['x_m', 'y_m', 'z_m']] for row in poses])
rotations = Rotation.from_quat([[float(row[key]) for key in ['qx', 'qy', 'qz', 'qw']] for row in poses])
slerp = Slerp(times, rotations)
pairs_by_offset = {delta: [] for delta in OFFSETS}
geometry = []
for second in GROUP_A + GROUP_B:
    entry = next(row for row in selection if row['second'] == second)
    depth_row, scan_row = entry['depth'], entry['scan']
    depth_ns = int(depth_row['global_us']) * 1000
    camera_time = (depth_ns - START_NS) * 1e-9
    depth = np.asarray(Image.open(INPUT / depth_row['path'])) * float(depth_row['depth_scale_mm']) * .001
    v, u = np.indices(depth.shape)
    selected = ((depth >= .5) & (depth <= 8.) & (u % 4 == 0) & (v % 4 == 0) &
                (u >= 32) & (u < 608) & (v >= 16) & (v < 464))
    source = np.column_stack(((u[selected] - k['cx']) * depth[selected] / k['fx'],
                              (v[selected] - k['cy']) * depth[selected] / k['fy'], depth[selected]))
    source = source @ rd.T + td
    _, first = np.unique(np.floor(source / .05), axis=0, return_index=True)
    source = source[np.sort(first)]
    raw = np.fromfile(INPUT / 'decoded' / scan_row['path'], dtype=calibration.POINT_DTYPE)
    body = np.column_stack((raw['x'], raw['y'], raw['z'])) @ rl.T + tl
    point_times = raw['timestamp'] - START_NS * 1e-9
    point_position = np.column_stack([np.interp(point_times, times, positions[:, axis]) for axis in range(3)])
    world = slerp(point_times).apply(body) + point_position
    camera_position = np.array([np.interp(camera_time, times, positions[:, axis]) for axis in range(3)])
    nominal_body = slerp(camera_time).inv().apply(world - camera_position)
    selected = (nominal_body[:, 0] > .3) & (np.linalg.norm(nominal_body, axis=1) < 10.)
    # Voxel selection is fixed in the nominal camera-time body frame for every
    # offset, so clock profiles compare the same observed LiDAR surface samples.
    _, first = np.unique(np.floor(nominal_body[selected] / .05), axis=0, return_index=True)
    target = world[selected][np.sort(first)]
    tree = cKDTree(target)
    distances, neighbors = tree.query(target, k=20)
    patch = target[neighbors] - target[neighbors].mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', patch, patch) / 20)
    planar = (values[:, 0] / values.sum(axis=1) < .03) & (distances[:, -1] < .35)
    target, world_normals = target[planar], vectors[planar, :, 0]
    normal_body = slerp(camera_time).inv().apply(world_normals)
    normal_axis = np.argmax(np.abs(normal_body), axis=1)
    normal_axis[np.max(np.abs(normal_body), axis=1) < .8] = 3
    index = np.argmin(np.abs(times - camera_time))
    dt = times[index + 1] - times[index - 1]
    speed = np.linalg.norm(positions[index + 1] - positions[index - 1]) / dt
    omega = (rotations[index - 1].inv() * rotations[index + 1]).magnitude() / dt
    geometry.append(dict(second=second, source_count=len(source), target_count=len(target),
                         target_normal_counts=np.bincount(normal_axis, minlength=4).tolist(),
                         raw_to_camera_time_deskew_p50_p99_max_m=np.percentile(np.linalg.norm(nominal_body[selected] - body[selected], axis=1), [50, 99, 100]).tolist(),
                         lio_speed_m_s=float(speed), lio_angular_speed_rad_s=float(omega)))
    for delta in OFFSETS:
        position = np.array([np.interp(camera_time + delta, times, positions[:, axis]) for axis in range(3)])
        rotation = slerp(camera_time + delta).inv()
        target_body = rotation.apply(target - position)
        pairs_by_offset[delta].append(dict(source=source, target=target_body,
            normals=rotation.apply(world_normals), tree=cKDTree(target_body),
            depth_frame=int(depth_row['frame_id']), depth_utc_ns=depth_ns,
            lidar_frame=int(scan_row['frame_index']), lidar_start_utc_ns=int(scan_row['start_utc_ns']),
            lidar_end_utc_ns=int(scan_row['end_utc_ns'])))
    print('loaded', geometry[-1], flush=True)

report = dict(status='DIAGNOSTIC ONLY; no application transform or time correction',
    group_a_seconds=GROUP_A, group_b_seconds=GROUP_B,
    excluded_seconds={75: 'near moving person dominates view', 147: 'near moving person and strong RGB blur'},
    method='Fixed per-point world reconstruction from 10 Hz LIO poses, linear position and quaternion SLERP; re-express at depth global_us plus offset',
    fixed='factory depth scale/intrinsics/internal transform and nominal body<-lidar',
    geometry=geometry, profiles=[])
initial = np.r_[Rotation.from_matrix(NOMINAL_R).as_rotvec(), [.19711, 0, .0658988]]
for delta in OFFSETS:
    pairs = pairs_by_offset[delta]
    for name, training, heldout in [('a', pairs[:5], pairs[5:]), ('b', pairs[5:], pairs[:5])]:
        fitted, info = fit(training, initial)
        info.update(offset_s=delta, fit_group=name,
                    training=calibration.metrics(training, fitted), heldout=calibration.metrics(heldout, fitted))
        report['profiles'].append(info)
        print('profile', delta, name, 't', np.round(fitted[3:], 5).tolist(),
              'loss', round(info['robust_loss_mean'], 8),
              'train_rmse', np.round([r['point_plane_rmse_m'] for r in info['training']], 4).tolist(),
              'hold_rmse', np.round([r['point_plane_rmse_m'] for r in info['heldout']], 4).tolist(), flush=True)
for name in ['a', 'b']:
    best = min([row for row in report['profiles'] if row['fit_group'] == name], key=lambda row: row['robust_loss_mean'])
    report['best_training_' + name] = dict(offset_s=best['offset_s'], base_from_color_optical=best['base_from_color_optical'],
                                          robust_loss_mean=best['robust_loss_mean'], heldout=best['heldout'])
    matrix = np.array(best['base_from_color_optical'])
    groups = []
    for second, pair in zip(GROUP_A + GROUP_B, pairs_by_offset[best['offset_s']]):
        predicted = pair['source'] @ matrix[:3, :3].T + matrix[:3, 3]
        distance, ids = pair['tree'].query(predicted)
        matched = distance < calibration.MATCH_DISTANCE_M
        normal = pair['normals'][ids[matched]].copy()
        surface = pair['target'][ids[matched]]
        normal *= np.sign(np.einsum('ij,ij->i', normal, surface - matrix[:3, 3]))[:, None]
        residual = np.einsum('ij,ij->i', predicted[matched] - surface, normal)
        axis = np.argmax(np.abs(normal), axis=1)
        axis[np.max(np.abs(normal), axis=1) < .8] = 3
        depth_z = ((pair['source'][matched] - td) @ rd)[:, 2]
        bucket = np.digitize(depth_z, [.5, 2., 3., 4., 5., 6., 8.])
        for direction in np.unique(axis):
            for band in np.unique(bucket[axis == direction]):
                chosen = (axis == direction) & (bucket == band)
                errors = residual[chosen]
                groups.append(dict(second=second, axis=['front_x', 'side_y', 'floor_z', 'oblique'][direction],
                                   depth_bin=int(band), count=int(chosen.sum()),
                                   signed_median_m=float(np.median(errors)), rmse_m=float(np.sqrt(np.mean(errors ** 2)))))
    report['best_training_' + name]['residual_groups_all_views'] = groups
report['limitations'] = ['LIO is not independent truth; interpolation between roughly 100 ms poses does not reproduce all gait motion',
                        'nearest-plane matches change with transform; score must be read together with coverage and independent-view consistency',
                        'fixed rigid transform and a constant time offset cannot absorb range bias or time-varying clock errors',
                        'exposure-centre convention is not confirmed by recorded mode readback',
                        'no depth scale correction, dynamic object model, or formal TF is introduced']
(OUTPUT / 'dynamic_diagnostics.json').write_text(json.dumps(report, indent=2) + '\n')
