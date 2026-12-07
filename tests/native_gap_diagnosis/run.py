"""Native 10/20/35-degree diagnostics on two fixed navigation-grid regions."""
from pathlib import Path
import csv
import gzip
import hashlib
import json
import math
import shutil
import subprocess

import numpy as np
import yaml

WORKSPACE = Path('/home/zhaolab/outdoor_navigation')
SHARED = WORKSPACE / 'tests/output/terrain_sampling/shared'
BASELINE = WORKSPACE / 'tests/output/terrain_sampling/grid_coarse/navigation'
FIXED_GRID = WORKSPACE / 'tests/output/navigation_obstacles/free_support_16'
OUTPUT = WORKSPACE / 'tests/output/navigation_obstacles/gaps'
SOURCE = WORKSPACE / 'tests/native_gap_diagnosis'
APP_CONFIG = WORKSPACE / 'application/config/nav_grid.yaml'
REGIONS = [('start', [-5, 5, -5, 5]), ('bottom', [-53, -33, -107, -96])]
REPRESENTATIVES = [1, 19, 3625, 3633, 3642, 1638, 1654, 1672, 1690]
TARGET_NODES = [1, 3642, 1672]

OUTPUT.mkdir(parents=True, exist_ok=True)
protected = [APP_CONFIG, SHARED / 'optimized_poses.txt', FIXED_GRID / 'nav_grid.pgm', FIXED_GRID / 'nav_grid.yaml']
before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_before = (SHARED / 'rtabmap.db').stat()
poses = np.loadtxt(SHARED / 'optimized_poses.txt')
xy = poses[:, [6, 10]]
grid = yaml.safe_load((FIXED_GRID / 'nav_grid.yaml').read_text())
metrics = json.loads((FIXED_GRID / 'native_nav_metrics.json').read_text())

with (OUTPUT / 'build.log').open('w') as log:
    subprocess.run(['cmake', '-S', str(SOURCE), '-B', str(OUTPUT / 'build'), '-DCMAKE_BUILD_TYPE=Release'], check=True, stdout=log, stderr=subprocess.STDOUT)
    subprocess.run(['cmake', '--build', str(OUTPUT / 'build'), '-j2'], check=True, stdout=log, stderr=subprocess.STDOUT)
subprocess.run([str(OUTPUT / 'build/camera_bounds'), str(SHARED / 'rtabmap.db'),
                str(SHARED / 'optimized_poses.txt'), str(OUTPUT / 'calibration_bounds.csv')], check=True)

# Native depth clipping uses optical Z, not Euclidean range. Bound every image
# corner ray in every saved calibration; saved local camera transforms vary.
with (OUTPUT / 'calibration_bounds.csv').open() as stream:
    calibrations = list(csv.DictReader(stream))
largest_bound = max(calibrations, key=lambda row: float(row['radial_bound_m']))
camera_bound = float(largest_bound['radial_bound_m'])
radius = math.ceil(camera_bound)
(OUTPUT / 'calibration_summary.json').write_text(json.dumps({'calibration_rows': len(calibrations),
    'maximum_bound': largest_bound, 'selection_radius_m': radius,
    'scan_formats': sorted({row['scan_format'] for row in calibrations}),
    'scan_has_normals': sorted({row['scan_has_normals'] for row in calibrations}),
    'max_scan_local_translation_norm': max(float(row['scan_translation_norm']) for row in calibrations)}, indent=2))
selected = np.zeros(len(poses), dtype=bool)
region_metadata = []
origin = np.asarray(grid['origin'][:2], dtype=np.float32)
resolution = np.float32(grid['resolution'])
for name, bbox in REGIONS:
    x0, x1, y0, y1 = bbox
    lower = ((np.array([x0, y0], dtype=np.float32)-origin)/resolution).astype(np.int32)
    upper = ((np.array([x1, y1], dtype=np.float32)-origin)/resolution).astype(np.int32)
    extent = [float(origin[0]+lower[0]*resolution), float(origin[0]+(upper[0]+1)*resolution),
              float(origin[1]+lower[1]*resolution), float(origin[1]+(upper[1]+1)*resolution)]
    delta = np.maximum(np.maximum([extent[0], extent[2]]-xy, xy-[extent[1], extent[3]]), 0)
    mask = np.linalg.norm(delta, axis=1) <= radius
    selected |= mask
    region_metadata.append({'name': name, 'bbox': bbox, 'candidate_nodes': int(mask.sum()),
                            'cols_inclusive': [int(lower[0]), int(upper[0])],
                            'rows_inclusive': [int(lower[1]), int(upper[1])],
                            'cell_aligned_extent': extent})
np.savetxt(OUTPUT / 'selected_poses.txt', poses[selected], fmt='%.17g',
           header='id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz')
settings = {'origin': grid['origin'], 'resolution': grid['resolution'], 'width': metrics['size_xy_cells'][0],
            'regions': [{'name': name, 'bbox': bbox} for name, bbox in REGIONS]}
(OUTPUT / 'diagnostic_config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
(OUTPUT / 'selection.json').write_text(json.dumps({'camera_metadata_source': 'calibration_bounds.csv: every source node',
    'camera_depth_20m_radial_bound_with_translation_and_cell_allowance_m': float(camera_bound),
    'selection_radius_m': radius, 'nodes': int(selected.sum()), 'source_node_ids': poses[selected, 0].astype(int).tolist(),
    'regions': region_metadata, 'selection': 'distance from node base XY to complete ROI-aligned cell rectangle <= conservative radial bound',
    'whole_sensor_view_is_segmented_before_cell_roi_selection': True}, indent=2))
print(json.dumps({'nodes': int(selected.sum()), 'selection_radius_m': radius, 'regions': region_metadata}), flush=True)

with (OUTPUT / 'native.log').open('w') as log:
    subprocess.run([str(OUTPUT / 'build/diagnose'), str(SHARED / 'rtabmap.db'), str(APP_CONFIG),
                    str(OUTPUT / 'selected_poses.txt'), str(OUTPUT / 'diagnostic_config.yaml'), str(OUTPUT)],
                   check=True, stdout=log, stderr=subprocess.STDOUT)

# The small support table becomes available before the larger point archives.
with (OUTPUT / 'node_cell_support.csv').open('rb') as source, gzip.open(OUTPUT / 'node_cell_support.csv.gz', 'wb') as target:
    shutil.copyfileobj(source, target)
(OUTPUT / 'node_cell_support.csv').unlink()

# Keep complete ROI evidence compressed; representative files retain all their
# points too. Prevoxel input and voxel-centroid input are distinct observations.
columns = ['node_id', 'sensor', 'point_index', 'col', 'row', 'map_x', 'map_y', 'map_z', 'base_x', 'base_y', 'base_z']
targets = poses[np.isin(poses[:, 0], TARGET_NODES)]
target_cells = ((targets[:, [6, 10]].astype(np.float32)-origin)/resolution).astype(int)
target_centers = origin+(target_cells+0.5)*resolution
for stem, point_columns in [('roi_prevoxel', columns), ('roi_voxels', columns + ['flags10', 'flags20', 'flags35'])]:
    points = np.fromfile(OUTPUT / f'{stem}.bin', dtype=np.float32).reshape(-1, len(point_columns))
    np.savez_compressed(OUTPUT / f'{stem}.npz', points=points, columns=np.array(point_columns))
    np.savez_compressed(OUTPUT / f'representative_{stem}.npz', points=points[np.isin(points[:, 0], REPRESENTATIVES)], columns=np.array(point_columns))
    in_target = np.zeros(len(points), dtype=bool)
    for col, row in target_cells:
        in_target |= (points[:, 3] == col) & (points[:, 4] == row)
    np.savez_compressed(OUTPUT / f'target_{stem}.npz', points=points[in_target], columns=np.array(point_columns),
                        target_node_ids=targets[:, 0].astype(int), target_cells=target_cells)
    if stem == 'roi_voxels':
        near_target = np.zeros(len(points), dtype=bool)
        for center in target_centers:
            near_target |= ((points[:, 5:7]-center)**2).sum(axis=1) <= 1.5**2
        mask = near_target & (points[:, 1] == 1) & ((points[:, 11].astype(np.int32) & 1) > 0)
        np.savez_compressed(OUTPUT / 'photos_ground10.npz', points=points[mask], columns=np.array(point_columns), reference_cell_centers=target_centers)
    (OUTPUT / f'{stem}.bin').unlink()
with (BASELINE / 'node_nav.csv').open() as stream:
    baseline_counts = {int(row['id']): [int(row[k]) for k in ['ground_points', 'obstacle_points', 'empty_points']] for row in csv.DictReader(stream)}
native_counts = {}
with (OUTPUT / 'node_counts.csv').open() as stream:
    for row in csv.DictReader(stream):
        if int(row['angle']) == 10:
            node = int(row['node_id'])
            native_counts.setdefault(node, np.zeros(3, dtype=np.int64))
            native_counts[node] += [int(row[k]) for k in ['ground_points', 'obstacle_points', 'empty_points']]
differences = [{'node_id': node, 'baseline': baseline_counts[node], 'diagnostic': counts.tolist()}
               for node, counts in native_counts.items() if not np.array_equal(counts, baseline_counts[node])]
after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
db_after = (SHARED / 'rtabmap.db').stat()
(OUTPUT / 'schema.json').write_text(json.dumps({'support_file': 'node_cell_support.csv.gz',
    'support_row': 'one source node / sensor / angle / fixed global cell; point counts are not votes',
    'ground_vote': 'ground_points > 0; union both sensors once per node and cell before summing nodes',
    'input_points': 'native 5cm prevoxel-filtered cloud returned by segmentCloud; includes ignored points',
    'prevoxel_points': 'valid input after configured range clipping / depth stride4, before native 5cm voxelization',
    'z_columns': 'map-coordinate metres; an input hit at this XY may be overhead, not road visibility',
    'flags': {'1': 'native ground', '2': 'native obstacle', '4': 'native flat-obstacle intermediate'},
    'ignored': 'neither native ground nor native obstacle; not Free',
    'sensors': {'0': 'LiDAR', '1': 'RGB-D'}, 'angles_degrees': [10, 20, 35],
    'grid_origin': grid['origin'], 'grid_resolution': grid['resolution'], 'regions': region_metadata,
    'point_sampling': 'all points in ROI-aligned cells; no random or stride subsampling beyond configured native input/voxel filters',
    'representative_node_ids': REPRESENTATIVES, 'normal_or_cluster_trace_included': False,
    'classification': 'full-view native LocalGridMaker::segmentCloud; height0, angle only differs; no generated occupancy map'}, indent=2))
(OUTPUT / 'audit.json').write_text(json.dumps({'exit_code': 0, 'candidate_nodes': int(selected.sum()),
    'baseline_10deg_full_frame_counts_mismatch_count': len(differences), 'baseline_10deg_full_frame_counts_mismatches': differences,
    'protected_file_sha256_before': before, 'protected_file_sha256_after': after, 'protected_files_unchanged': before == after,
    'database_read_only': True, 'database_stat_before': {'bytes': db_before.st_size, 'mtime_ns': db_before.st_mtime_ns},
    'database_stat_after': {'bytes': db_after.st_size, 'mtime_ns': db_after.st_mtime_ns},
    'no_ros_replay_sensor_motion_or_binding': True}, indent=2))
print(json.dumps({'complete': True, 'nodes': int(selected.sum()), 'baseline_full_frame_count_mismatches': len(differences),
                  'protected_files_unchanged': before == after, 'native_metrics': json.loads((OUTPUT / 'native_metrics.json').read_text())}), flush=True)
