"""Inspect native flat candidates and cluster gates in four gap-support frames.

Run after: source /opt/ros/jazzy/setup.bash
"""
from pathlib import Path
import csv
import gzip
import hashlib
import json
import shutil
import subprocess

import numpy as np
import yaml

WORKSPACE = Path('/home/zhaolab/outdoor_navigation')
GAPS = WORKSPACE / 'tests/output/navigation_obstacles/gaps'
OUTPUT = GAPS / 'traces'
SOURCE = WORKSPACE / 'tests/native_gap_diagnosis'
SHARED = WORKSPACE / 'tests/output/terrain_sampling/shared'
FIXED_GRID = WORKSPACE / 'tests/output/navigation_obstacles/free_support_16'
APP_CONFIG = WORKSPACE / 'application/config/nav_grid.yaml'
NODES = [3622, 3634, 1654, 1644]

OUTPUT.mkdir(parents=True, exist_ok=True)
protected = [APP_CONFIG, SHARED / 'optimized_poses.txt', FIXED_GRID / 'nav_grid.pgm', FIXED_GRID / 'nav_grid.yaml']
before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_before = (SHARED / 'rtabmap.db').stat()
poses = np.loadtxt(SHARED / 'optimized_poses.txt')
np.savetxt(OUTPUT / 'selected_poses.txt', poses[np.isin(poses[:, 0], NODES)], fmt='%.17g',
           header='id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz')
settings = yaml.safe_load((GAPS / 'diagnostic_config.yaml').read_text())
settings['trace_native_flat'] = True
(OUTPUT / 'diagnostic_config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
with (OUTPUT / 'build.log').open('w') as log:
    subprocess.run(['cmake', '--build', str(GAPS / 'build'), '--target', 'diagnose', '-j2'],
                   check=True, stdout=log, stderr=subprocess.STDOUT)
with (OUTPUT / 'native.log').open('w') as log:
    subprocess.run([str(GAPS / 'build/diagnose'), str(SHARED / 'rtabmap.db'), str(APP_CONFIG),
                    str(OUTPUT / 'selected_poses.txt'), str(OUTPUT / 'diagnostic_config.yaml'), str(OUTPUT)],
                   check=True, stdout=log, stderr=subprocess.STDOUT)

# Keep complete ROI points for these four frames, without another sampling step.
columns = ['node_id', 'sensor', 'point_index', 'col', 'row', 'map_x', 'map_y', 'map_z', 'base_x', 'base_y', 'base_z']
for stem, fields in [('roi_prevoxel', columns), ('roi_voxels', columns + ['flags10', 'flags20', 'flags35'])]:
    points = np.fromfile(OUTPUT / f'{stem}.bin', dtype=np.float32).reshape(-1, len(fields))
    np.savez_compressed(OUTPUT / f'{stem}.npz', points=points, columns=np.array(fields))
    (OUTPUT / f'{stem}.bin').unlink()
for stem in ['node_cell_support', 'trace_points']:
    with (OUTPUT / f'{stem}.csv').open('rb') as source, gzip.open(OUTPUT / f'{stem}.csv.gz', 'wb') as target:
        shutil.copyfileobj(source, target)
    (OUTPUT / f'{stem}.csv').unlink()

fields = ['prevoxel_points', 'input_points', 'ground_points', 'obstacle_points', 'empty_points', 'flat_obstacle_points']
with (GAPS / 'node_counts.csv').open() as stream:
    prior = {(int(r['node_id']), int(r['sensor']), int(r['angle'])): [int(r[k]) for k in fields]
             for r in csv.DictReader(stream)}
with (OUTPUT / 'node_counts.csv').open() as stream:
    current = {(int(r['node_id']), int(r['sensor']), int(r['angle'])): [int(r[k]) for k in fields]
               for r in csv.DictReader(stream)}
differences = [{'node_sensor_angle': key, 'stage1': prior[key], 'trace': value}
               for key, value in current.items() if value != prior[key]]
after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_after = (SHARED / 'rtabmap.db').stat()
audit = {'node_ids': NODES, 'exit_code': 0, 'database_read_only': True,
         'stage1_full_frame_counts_mismatch_count': len(differences), 'stage1_count_mismatches': differences,
         'protected_sha256_before': before, 'protected_sha256_after': after, 'protected_files_unchanged': before == after,
         'database_stat_before': {'bytes': db_before.st_size, 'mtime_ns': db_before.st_mtime_ns},
         'database_stat_after': {'bytes': db_after.st_size, 'mtime_ns': db_after.st_mtime_ns},
         'classification': 'unchanged whole-view native segmentCloud at 10/20/35 degrees',
         'trace': 'native normalFiltering flags; native extractClusters radius .1m, min1 diagnostic sizes and original min10 accepted clusters',
         'min1_components_are_diagnostic_only': True, 'no_generated_occupancy_map': True,
         'no_ros_replay_sensor_motion_or_binding': True}
(OUTPUT / 'audit.json').write_text(json.dumps(audit, indent=2))
print(json.dumps({'complete': True, 'nodes': NODES, 'stage1_count_mismatches': len(differences),
                  'native_metrics': json.loads((OUTPUT / 'native_metrics.json').read_text())}), flush=True)
