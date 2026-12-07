"""Summarize existing native trace labels; no new classification or map generation."""
from pathlib import Path
import json

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

OUTPUT = Path(__file__).parents[1] / 'output/navigation_obstacles/gaps/traces'
TARGETS = [(3622, 244, 435), (3634, 244, 435), (1654, 115, 93), (1644, 115, 93)]
trace = pd.read_csv(OUTPUT / 'trace_points.csv.gz')
summary = {'target_cells': [], 'roi_recovered_ground20': [],
           'geometry_note': 'Distances use saved map-frame voxel XYZ. Components below are an auxiliary 0.1m radius graph of ROI flat10 points; agreement with native full-view component sizes is recorded, not assumed.'}
target_rows = []
for node, col, row in TARGETS:
    sensor = trace[(trace.node_id == node) & (trace.sensor == 1)]
    target = sensor[(sensor.col == col) & (sensor.row == row)]
    target_rows.append(target)
    target_xyz = target[target.angle == 10][['map_x', 'map_y', 'map_z']].to_numpy()
    record = {'node_id': node, 'sensor': 'RGB-D', 'cell_col_row': [col, row], 'angles': [],
              'target_points_map_xyz_min_m': target_xyz.min(axis=0).tolist(),
              'target_points_map_xyz_max_m': target_xyz.max(axis=0).tolist(),
              'target_points_map_xyz_span_m': np.ptp(target_xyz, axis=0).tolist()}
    for angle in [10, 20, 35]:
        subset = target[target.angle == angle]
        record['angles'].append({'angle': angle, 'points': len(subset),
            'flat': int(subset.flat_candidate.sum()), 'ground': int(subset.ground.sum()),
            'obstacle': int(subset.obstacle.sum()),
            'ignored': int(((subset.ground == 0) & (subset.obstacle == 0)).sum()),
            'native_flat_component_size_point_histogram': {int(k): int(v) for k, v in subset.flat_component_size_min1.value_counts().items()},
            'native_nonground_component_size_point_histogram': {int(k): int(v) for k, v in subset.nonground_component_size_min1.value_counts().items()}})

    # These small components are far inside the ROI. Compare their point counts
    # to the native full-view labels before interpreting auxiliary distances.
    flat = sensor[(sensor.angle == 10) & (sensor.flat_candidate == 1)].reset_index(drop=True)
    xyz = flat[['map_x', 'map_y', 'map_z']].to_numpy()
    tree = cKDTree(xyz)
    target_flat = flat.index[(flat.col == col) & (flat.row == row)]
    visited = set()
    components = []
    component_xyz = []
    for seed in target_flat:
        if int(seed) in visited:
            continue
        component, pending = set(), [int(seed)]
        while pending:
            point = pending.pop()
            if point in component:
                continue
            component.add(point)
            pending.extend(k for k in tree.query_ball_point(xyz[point], .1) if k not in component)
        visited.update(component)
        indices = np.array(sorted(component))
        part = flat.iloc[indices]
        remaining = np.ones(len(flat), dtype=bool)
        remaining[indices] = False
        nearest = float(cKDTree(xyz[remaining]).query(xyz[indices], k=1)[0].min())
        native_sizes = sorted(int(n) for n in part.flat_component_size_min1.unique())
        component_xyz.append(xyz[indices])
        components.append({'diagnostic_component_id': len(components), 'points': len(part), 'point_indices': part.point_index.astype(int).tolist(),
            'native_full_view_sizes': native_sizes, 'native_size_matches': native_sizes == [len(part)],
            'map_xyz_span_m': np.ptp(xyz[indices], axis=0).tolist(),
            'nearest_other_flat10_roi_point_m': nearest})
    record['flat10_target_components_geometry'] = components
    record['target_component_pair_minimum_distance_m'] = [
        {'component_ids': [a, b], 'distance': float(cKDTree(component_xyz[a]).query(component_xyz[b], k=1)[0].min())}
        for a in range(len(component_xyz)) for b in range(a + 1, len(component_xyz))]
    summary['target_cells'].append(record)

    ten = sensor[sensor.angle == 10].set_index('point_index')
    twenty = sensor[sensor.angle == 20].set_index('point_index')
    recovered = (ten.ground == 0) & (twenty.ground == 1)
    summary['roi_recovered_ground20'].append({'node_id': node, 'sensor': 'RGB-D',
        'points': int(recovered.sum()), 'flat10_failed_flat20_passed': int((recovered & (ten.flat_candidate == 0) & (twenty.flat_candidate == 1)).sum()),
        'already_flat10_but_not_ground10': int((recovered & (ten.flat_candidate == 1)).sum())})

pd.concat(target_rows).to_csv(OUTPUT / 'target_trace.csv', index=False)
(OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
