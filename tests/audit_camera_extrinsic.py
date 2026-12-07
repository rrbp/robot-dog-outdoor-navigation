"""Diagnose view/range dependence with saved RGB-D and raw LiDAR scans.

Six rigid-transform parameters are fitted. Factory depth scale and internal
depth-to-colour calibration remain fixed. Results are diagnostics, not a TF.
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import estimate_camera_extrinsic as calibration

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_joint_audit'
INPUT = OUTPUT / 'input'
TRAIN = [1., 3., 5., 180., 184., 188.]
HOLDOUT = [2., 4., 6., 181., 185., 189.]
NOMINAL_R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def fit(pairs, start):
    parameters = start.copy()
    for _ in range(20):
        source, target, normals = calibration.correspondences(pairs, parameters)
        parameters = least_squares(calibration.residual, parameters,
                                   args=(source, target, normals), loss='soft_l1',
                                   f_scale=.02, max_nfev=30).x
    source, target, normals = calibration.correspondences(pairs, parameters)
    rotated = source @ Rotation.from_rotvec(parameters[:3]).as_matrix().T
    # Small body-axis rotation gives n dot (delta_angle cross rotated_point).
    jr = np.cross(rotated, normals)
    jt = normals - jr @ np.linalg.lstsq(jr, normals, rcond=None)[0]
    _, singular, directions = np.linalg.svd(jt / np.sqrt(len(jt)), full_matrices=False)
    return parameters, dict(translation_information_singular_values=singular.tolist(),
                            translation_information_directions_body= directions.tolist())


def grouped_residuals(pairs, parameters, factory):
    rotation = Rotation.from_rotvec(parameters[:3]).as_matrix()
    rd = np.array(factory['depth_to_rgb']['rotation']).reshape(3, 3)
    td = np.array(factory['depth_to_rgb']['translation_mm']) * .001
    rows = []
    for view, observations in [('initial', pairs[:3]), ('final', pairs[3:])]:
        bins = []
        for pair in observations:
            predicted = pair['source'] @ rotation.T + parameters[3:]
            distance, ids = pair['tree'].query(predicted)
            matched = distance < calibration.MATCH_DISTANCE_M
            source = pair['source'][matched]
            surface = pair['target'][ids[matched]]
            normal = pair['normals'][ids[matched]].copy()
            # Point each normal away from the camera. Positive residual means
            # the depth-derived point lies beyond the matched LiDAR surface.
            normal *= np.sign(np.einsum('ij,ij->i', normal, surface - parameters[3:]))[:, None]
            error = np.einsum('ij,ij->i', predicted[matched] - surface, normal)
            depth = (source - td) @ rd
            dominant = np.argmax(np.abs(normal), axis=1)
            dominant[np.max(np.abs(normal), axis=1) < .8] = 3
            bins.append(np.column_stack((depth[:, 2], dominant, error)))
        values = np.concatenate(bins)
        depth_bin = np.digitize(values[:, 0], [.5, 2., 3., 4., 5., 6., 8.])
        for axis in np.unique(values[:, 1]).astype(int):
            for bucket in np.unique(depth_bin[values[:, 1] == axis]):
                selected = values[(values[:, 1] == axis) & (depth_bin == bucket), 2]
                rows.append(dict(view=view, normal_axis=['front_x', 'side_y', 'floor_z', 'oblique'][axis],
                                 depth_bin=int(bucket), count=len(selected),
                                 median_m=float(np.median(selected)), mean_m=float(np.mean(selected)),
                                 rmse_m=float(np.sqrt(np.mean(selected ** 2))),
                                 p10_m=float(np.percentile(selected, 10)), p90_m=float(np.percentile(selected, 90))))
    return rows


factory = json.loads((PROJECT / 'tests/recording_metadata/camera.json').read_text())
selection = json.loads((INPUT / 'selection.json').read_text())
scan_rows = [entry['scan'] for entry in selection]
depth_rows = [entry['depth'] for entry in selection]
calibration.DATASET = INPUT
calibration.SCANS = INPUT / 'decoded'
train = calibration.load_pairs(TRAIN, scan_rows, depth_rows, factory)
heldout = calibration.load_pairs(HOLDOUT, scan_rows, depth_rows, factory)
initial = np.r_[Rotation.from_matrix(NOMINAL_R).as_rotvec(), [.19711, 0, .0658988]]
old = json.loads((PROJECT / 'tests/recording_metadata/calibration_estimates.json').read_text())
candidates = {}
for name, record in old['candidates'].items():
    matrix = np.array(record['base_from_camera_color_optical'])
    candidates['previous_' + name] = np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]
results = {}
rd = np.array(factory['depth_to_rgb']['rotation']).reshape(3, 3)
td = np.array(factory['depth_to_rgb']['translation_mm']) * .001
for name, indices, lower, upper in [('joint_all', range(6), .5, 8.),
                                    ('initial_all', range(3), .5, 8.),
                                    ('final_all', range(3, 6), .5, 8.),
                                    ('joint_near', range(6), .5, 3.),
                                    ('joint_mid', range(6), 2., 5.),
                                    ('joint_far', range(6), 4., 8.)]:
    selected = []
    for i in indices:
        pair = train[i].copy()
        depth_z = ((pair['source'] - td) @ rd)[:, 2]
        pair['source'] = pair['source'][(depth_z >= lower) & (depth_z < upper)]
        selected.append(pair)
    parameters, information = fit(selected, initial)
    candidates[name] = parameters
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(parameters[:3]).as_matrix()
    matrix[:3, 3] = parameters[3:]
    results[name] = dict(base_from_color_optical=matrix.tolist(), information=information,
                         rotation_delta_from_nominal_body_deg=Rotation.from_matrix(matrix[:3, :3] @ NOMINAL_R.T).as_rotvec().tolist(),
                         training=calibration.metrics(selected, parameters),
                         holdout=calibration.metrics(heldout, parameters),
                         residual_groups=grouped_residuals(heldout, parameters, factory))
    results[name]['rotation_delta_from_nominal_body_deg'] = np.rad2deg(results[name]['rotation_delta_from_nominal_body_deg']).tolist()
    print(name, np.round(parameters[3:], 6).tolist(),
          np.round([row['point_plane_rmse_m'] for row in results[name]['holdout']], 5).tolist(), flush=True)
for name in ['previous_initial', 'previous_final']:
    results[name] = dict(holdout=calibration.metrics(heldout, candidates[name]),
                         residual_groups=grouped_residuals(heldout, candidates[name], factory))
with (INPUT / 'imu.csv').open() as file:
    imu = list(csv.DictReader(file))
motion = []
for second in TRAIN + HOLDOUT:
    stamp = calibration.START_UTC_NS + int(second * 1e9)
    rows = [r for r in imu if r['mapping_valid'] == '1' and abs(int(r['mapped_utc_ns']) - stamp) < 150000000]
    gyro = np.array([[float(r[k]) for k in ['gx_raw', 'gy_raw', 'gz_raw']] for r in rows])
    motion.append(dict(second=second, gyro_rms_rad_s=float(np.sqrt(np.mean(np.sum(gyro ** 2, axis=1)))),
                       gyro_peak_rad_s=float(np.linalg.norm(gyro, axis=1).max())))
report = dict(status='DIAGNOSTIC_ONLY; no application TF changed', train_seconds=TRAIN,
              holdout_seconds=HOLDOUT, depth_bin_edges_m=[.5, 2., 3., 4., 5., 6., 8.],
              fixed_parameters='factory internal transform/intrinsics/depth_scale_mm and nominal I<-L',
              imu_window_halfwidth_s=.15, motion=motion, fits=results,
              limitations=['raw scans; no translation stationarity established by gyro alone',
                           'same-scene correlated pixels and repeated frames; singular values are geometric sensitivity, not calibrated covariance',
                           'range subsets constrain different surfaces; a fitted rigid transform can absorb depth or correspondence bias'])
(OUTPUT / 'diagnostics.json').write_text(json.dumps(report, indent=2) + '\n')
fig, axes = plt.subplots(2, 3, figsize=(12, 7), sharex=True, sharey=True)
for row, view in enumerate(['initial', 'final']):
    for col, axis_name in enumerate(['front_x', 'side_y', 'floor_z']):
        ax = axes[row, col]
        for name in ['previous_initial', 'previous_final', 'joint_all']:
            rows = [r for r in results[name]['residual_groups'] if r['view'] == view and r['normal_axis'] == axis_name and r['count'] >= 30]
            ax.plot([r['depth_bin'] for r in rows], [100 * r['median_m'] for r in rows], 'o-', label=name)
        ax.axhline(0, color='k', linewidth=.5)
        ax.set_title(view + ' / ' + axis_name)
        ax.set_xticks(range(1, 7), ['.5-2', '2-3', '3-4', '4-5', '5-6', '6-8'])
        ax.grid(alpha=.3)
axes[0, 0].set_ylabel('Median signed residual (cm)')
axes[1, 0].set_ylabel('Median signed residual (cm)')
axes[1, 1].set_xlabel('Recorded depth Z bin (m)')
axes[0, 2].legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUTPUT / 'residuals_by_range_normal.png', dpi=150)
