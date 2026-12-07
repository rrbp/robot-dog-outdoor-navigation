"""Show the two fitted transforms on a trained and an unseen frontal-wall view."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

import estimate_camera_extrinsic as calibration

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_dynamic_audit'
INPUT = OUTPUT / 'input'
report = json.loads((OUTPUT / 'dynamic_diagnostics.json').read_text())
selection = json.loads((INPUT / 'selection.json').read_text())
factory = json.loads((PROJECT / 'tests/recording_metadata/camera.json').read_text())
k = factory['depth']['intrinsic']
rd = np.array(factory['depth_to_rgb']['rotation']).reshape(3, 3)
td = np.array(factory['depth_to_rgb']['translation_mm']) * .001
rl = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
tl = np.array([.10011, 0, .09874])
with (PROJECT / 'tests/output/lio_full192s_reliable/trajectory.csv').open() as file:
    poses = list(csv.DictReader(file))
times = (np.array([int(r['utc_ns']) for r in poses]) - 1793620672000000000) * 1e-9
positions = np.array([[float(r[key]) for key in ['x_m', 'y_m', 'z_m']] for r in poses])
slerp = Slerp(times, Rotation.from_quat([[float(r[key]) for key in ['qx', 'qy', 'qz', 'qw']] for r in poses]))
fig, axes = plt.subplots(2, 2, figsize=(12, 9))
evidence = []
for column, second in enumerate([20., 25.]):
    entry = next(row for row in selection if row['second'] == second)
    camera_time = (int(entry['depth']['global_us']) * 1000 - 1793620672000000000) * 1e-9
    depth = np.array(Image.open(INPUT / entry['depth']['path'])) * .001
    v, u = np.indices(depth.shape)
    keep = (depth >= .5) & (depth <= 8.) & (u % 4 == 0) & (v % 4 == 0) & (u >= 32) & (u < 608) & (v >= 16) & (v < 464)
    source = np.column_stack(((u[keep] - k['cx']) * depth[keep] / k['fx'], (v[keep] - k['cy']) * depth[keep] / k['fy'], depth[keep])) @ rd.T + td
    pixel = np.column_stack((u[keep], v[keep]))
    _, first = np.unique(np.floor(source / .05), axis=0, return_index=True)
    source, pixel = source[np.sort(first)], pixel[np.sort(first)]
    raw = np.fromfile(INPUT / 'decoded' / entry['scan']['path'], dtype=calibration.POINT_DTYPE)
    body = np.column_stack((raw['x'], raw['y'], raw['z'])) @ rl.T + tl
    point_time = raw['timestamp'] - 1793620672.
    world = slerp(point_time).apply(body) + np.column_stack([np.interp(point_time, times, positions[:, i]) for i in range(3)])
    position = np.array([np.interp(camera_time, times, positions[:, i]) for i in range(3)])
    nominal = slerp(camera_time).inv().apply(world - position)
    keep = (nominal[:, 0] > .3) & (np.linalg.norm(nominal, axis=1) < 10.)
    _, first = np.unique(np.floor(nominal[keep] / .05), axis=0, return_index=True)
    target = world[keep][np.sort(first)]
    distance, ids = cKDTree(target).query(target, k=20)
    patch = target[ids] - target[ids].mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', patch, patch) / 20)
    keep = (values[:, 0] / values.sum(axis=1) < .03) & (distance[:, -1] < .35)
    target, normals = target[keep], vectors[keep, :, 0]
    for row, name in enumerate(['a', 'b']):
        fit = report['best_training_' + name]
        delta = fit['offset_s']
        matrix = np.array(fit['base_from_color_optical'])
        position = np.array([np.interp(camera_time + delta, times, positions[:, i]) for i in range(3)])
        rotation = slerp(camera_time + delta).inv()
        local_target, local_normal = rotation.apply(target - position), rotation.apply(normals)
        predicted = source @ matrix[:3, :3].T + matrix[:3, 3]
        distance, ids = cKDTree(local_target).query(predicted)
        matched = distance < .15
        normal = local_normal[ids[matched]].copy()
        surface = local_target[ids[matched]]
        normal *= np.sign(np.einsum('ij,ij->i', normal, surface - matrix[:3, 3]))[:, None]
        error = np.einsum('ij,ij->i', predicted[matched] - surface, normal)
        rmse = float(np.sqrt(np.mean(error ** 2)))
        ax = axes[row, column]
        ax.imshow(depth, cmap='gray', vmin=0, vmax=8)
        dots = ax.scatter(pixel[matched, 0], pixel[matched, 1], c=error * 100, s=3, cmap='coolwarm', vmin=-10, vmax=10)
        role = 'training' if (name == 'a' and second == 20.) or (name == 'b' and second == 25.) else 'held out'
        ax.set_title(f'Fit {name.upper()}, offset {delta * 1000:.0f} ms | {second:.0f} s {role}\nRMSE {rmse * 100:.2f} cm; match {matched.mean() * 100:.1f}%')
        ax.set_xlabel('Native depth pixel u'); ax.set_ylabel('Native depth pixel v')
        evidence.append(dict(fit=name, second=second, role=role, rmse_m=rmse, match_fraction=float(matched.mean())))
fig.suptitle('Signed depth-to-LiDAR plane residual after per-point LIO motion compensation\nRed: depth point beyond matched LiDAR plane; grey: no retained match', fontsize=12)
fig.subplots_adjust(top=.88, bottom=.09, left=.06, right=.90, hspace=.30)
bar = fig.colorbar(dots, cax=fig.add_axes([.92, .15, .015, .65]))
bar.set_label('Signed plane residual (cm)')
fig.savefig(OUTPUT / 'cross_view_residual_evidence.png', dpi=150)
(OUTPUT / 'visual_evidence.json').write_text(json.dumps(evidence, indent=2) + '\n')
