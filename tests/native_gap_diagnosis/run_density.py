"""Two-frame native density or dense-angle evidence; source /opt/ros/jazzy first."""
from pathlib import Path
import csv
import hashlib
import json
import os
import subprocess

import numpy as np
import pandas as pd
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
GAPS = ROOT / 'tests/output/navigation_obstacles/gaps'
STUDY = 'angle45'  # density or angle45; angle45 reuses existing dense 10-degree data.
ANGLE = 45 if STUDY == 'angle45' else 10
OUTPUT = GAPS / ('dense_angle_data' if STUDY == 'angle45' else 'density_data')
GROUPS = [(1, 'free_support_16_dense_angle45')] if STUDY == 'angle45' else [(4, 'free_support_16'), (1, 'free_support_16_dense')]
SHARED = ROOT / 'tests/output/terrain_sampling/shared'
APP = ROOT / 'application/config/nav_grid.yaml'
NODES = [1654, 3633]
REGIONS = [('start', [-5, 5, -5, 5]), ('bottom', [-45, -36, -104, -99])]

OUTPUT.mkdir(exist_ok=True)
protected = [APP, ROOT / 'application/config/rtabmap_b.yaml', SHARED / 'optimized_poses.txt']
for folder in ['free_support_16', 'free_support_16_dense']:
    protected += [GAPS.parent / folder / name for name in ['nav_grid.pgm', 'nav_grid.yaml']]
before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_before = (SHARED / 'rtabmap.db').stat()
poses = np.loadtxt(SHARED / 'optimized_poses.txt')
np.savetxt(OUTPUT / 'selected_poses.txt', poses[np.isin(poses[:, 0], NODES)], fmt='%.17g',
           header='id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz')
settings = yaml.safe_load((GAPS / 'diagnostic_config.yaml').read_text())
settings.update(trace_native_flat=True, ground_angles=[ANGLE], regions=[{'name': name, 'bbox': bbox} for name, bbox in REGIONS])
with (OUTPUT / 'build.log').open('w') as log:
    subprocess.run(['cmake', '--build', str(GAPS / 'build'), '--target', 'diagnose', '-j2'],
                   check=True, stdout=log, stderr=subprocess.STDOUT)

results = []
columns = ['node_id', 'sensor', 'point_index', 'col', 'row', 'map_x', 'map_y', 'map_z', 'base_x', 'base_y', 'base_z']
for stride, baseline in GROUPS:
    folder = OUTPUT / f'stride_{stride}'
    folder.mkdir(exist_ok=True)
    settings['depth_stride'] = stride
    (folder / 'diagnostic_config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
    with (folder / 'native.log').open('w') as log:
        subprocess.run([str(GAPS / 'build/diagnose'), str(SHARED / 'rtabmap.db'), str(APP),
                        str(OUTPUT / 'selected_poses.txt'), str(folder / 'diagnostic_config.yaml'), str(folder)],
                       check=True, stdout=log, stderr=subprocess.STDOUT)
    # Only the two displayed RGB-D frames' ROI points are retained. The actual
    # classifications above used complete views of both sensors before cropping.
    for stem, width in [('roi_prevoxel', 11), ('roi_voxels', 14)]:
        points = np.fromfile(folder / f'{stem}.bin', dtype=np.float32).reshape(-1, width)
        points = points[points[:, 1] == 1, :12]
        np.savez_compressed(folder / f'{stem}.npz', points=points,
                            columns=np.array(columns + ([f'flags{ANGLE}'] if width == 14 else [])))
        (folder / f'{stem}.bin').unlink()
    trace = pd.read_csv(folder / 'trace_points.csv')
    trace[trace.sensor == 1].to_csv(folder / 'trace_points.csv.gz', index=False)
    (folder / 'trace_points.csv').unlink()
    for name in ['node_cell_support.csv', 'trace_clusters.csv']:
        (folder / name).unlink()
    with (GAPS.parent / baseline / 'node_nav.csv').open() as stream:
        expected = {int(r['id']): [int(r[k]) for k in ['ground_points', 'obstacle_points', 'empty_points']] for r in csv.DictReader(stream)}
    counts = pd.read_csv(folder / 'node_counts.csv').groupby('node_id')[['ground_points', 'obstacle_points', 'empty_points']].sum()
    differences = [{'node_id': int(node), 'expected': expected[node], 'actual': row.tolist()}
                   for node, row in counts.iterrows() if row.tolist() != expected[node]]
    results.append({'stride': stride, 'full_frame_counts_vs_completed_map_mismatches': differences,
                    'native_metrics': json.loads((folder / 'native_metrics.json').read_text())})
after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_after = (SHARED / 'rtabmap.db').stat()
audit = {'study': STUDY, 'nodes': NODES, 'strides': [group[0] for group in GROUPS], 'angles': [ANGLE], 'regions': REGIONS,
         'angle10_reference_data': str(GAPS / 'density_data/stride_1'),
         'actual_cpu_affinity': sorted(os.sched_getaffinity(0)), 'results': results,
         'protected_hashes_before': before, 'protected_hashes_after': after, 'protected_files_unchanged': before == after,
         'database_stat_before': {'bytes': db_before.st_size, 'mtime_ns': db_before.st_mtime_ns},
         'database_stat_after': {'bytes': db_after.st_size, 'mtime_ns': db_after.st_mtime_ns},
         'source_sha256': hashlib.sha256((ROOT / 'tests/native_gap_diagnosis/diagnose.cpp').read_bytes()).hexdigest(),
         'native_classification': f'Full-view LocalGridMaker segmentation; 5cm voxel, normal{ANGLE}deg, radius0.1m/min10, height0; crop only output.',
         'display_components': 'Extra native extractClusters radius0.1m/min1 enumerates small flat components; it does not change min10 classification.',
         'point_index_scope': 'Only within one node/sensor/stride; voxel identities differ between strides.',
         'no_map_generation_or_ros_replay_or_database_write': True}
(OUTPUT / 'audit.json').write_text(json.dumps(audit, indent=2))
print(json.dumps({'complete': True, 'results': results, 'protected_files_unchanged': before == after}), flush=True)
