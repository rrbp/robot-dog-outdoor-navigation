"""Summarize this recorded-data experiment, keeping acquisition and terrain costs separate."""
from pathlib import Path
import csv
import hashlib
import json
import sqlite3

import numpy as np

ROOT = Path(__file__).parent.parent
OUTPUT = ROOT / 'tests/output/terrain_sampling'
SHARED = OUTPUT / 'shared'

# Inspect the closed database without changing either its observations or graph.
db = sqlite3.connect(f'file:{(SHARED / "rtabmap.db").as_posix()}?mode=ro&immutable=1', uri=True)
stored = db.execute('''SELECT n.weight, COUNT(*), SUM(length(d.image)>0),
    SUM(length(d.depth)>0), SUM(length(d.scan)>0)
    FROM Node n JOIN Data d ON n.id=d.id GROUP BY n.weight''').fetchall()
db.close()
graph = json.loads((SHARED / 'optimized_poses.json').read_text())
graph_hash = hashlib.sha256((SHARED / 'optimized_poses.txt').read_bytes()).hexdigest()
graph_json_hash = hashlib.sha256((SHARED / 'optimized_poses.json').read_bytes()).hexdigest()
probe = json.loads((SHARED / 'summary.json').read_text())
odometry = np.asarray(json.loads((SHARED / 'odometry.json').read_text()))
with (ROOT / 'tests/output/lite3_480s_input/decoded/scans.csv').open() as stream:
    source = list(csv.DictReader(stream))
scan_ends = np.array([int(row['end_utc_ns']) for row in source], dtype=np.int64)
indices = np.searchsorted(scan_ends, np.rint(odometry[:, 0] * 1e9).astype(np.int64))
normal = sorted(node['stamp'] for node in graph['nodes'] if node['weight'] >= 0)
all_stamps = sorted(node['stamp'] for node in graph['nodes'])
info = json.loads((SHARED / 'info.json').read_text())
internal_ms = np.array([row['stats']['Timing/Total/ms'] for row in info])
resources = json.loads((OUTPUT / 'acquisition/resources.json').read_text())
acquisition = {
    'settings': json.loads((SHARED / 'acquisition.json').read_text()),
    'resources': {key: value for key, value in resources.items() if key != 'samples'},
    'stored_by_weight': [dict(zip(['weight', 'nodes', 'with_rgb', 'with_depth', 'with_scan'], row)) for row in stored],
    'fixed_graph_nodes': graph['node_count'], 'fixed_graph_intermediate_nodes': graph['intermediate_count'],
    'fixed_graph_normal_nodes': len(normal), 'fixed_graph_sha256': graph_hash,
    'fixed_graph_json_sha256': graph_json_hash,
    'database_bytes': (SHARED / 'rtabmap.db').stat().st_size,
    'all_graph_node_interval_min_median_p95_max_s': np.percentile(np.diff(all_stamps), [0, 50, 95, 100]).tolist(),
    'all_graph_node_average_hz': (len(all_stamps) - 1) / (all_stamps[-1] - all_stamps[0]),
    'lio_observations': len(odometry), 'source_scan_first_last': [int(indices[0]), int(indices[-1])],
    'source_scan_missing_between': sorted(set(range(int(indices[0]), int(indices[-1]) + 1)) - set(indices.tolist())),
    'source_scan_duplicates': int(len(indices) - len(set(indices.tolist()))),
    'source_scan_end_minus_lio_stamp_us_min_max': np.percentile(
        (scan_ends[indices] - np.rint(odometry[:, 0] * 1e9).astype(np.int64)) / 1000, [0, 100]).tolist(),
    'normal_node_source_interval_min_median_max_s': np.percentile(np.diff(normal), [0, 50, 100]).tolist(),
    'published_info_internal_ms_min_median_p95_max': np.percentile(internal_ms, [0, 50, 95, 100]).tolist(),
    'accepted_visual_loops': len(probe['visual_loops']), 'proximity_count': probe['proximity_count'],
    'max_clock_minus_lio_s': probe['clock_minus_lio_max_s'],
}

# Both terrain passes must use the one saved graph, while the control reuses B's PCD.
cases, node_rows = {}, {}
graph_observations = [(node['id'], node['stamp'], node['weight']) for node in graph['nodes']]
for case in ['depth_full', 'grid_coarse']:
    directory = OUTPUT / case
    with (directory / 'node_terrain.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    node_rows[case] = rows
    elapsed = np.array([float(row['grid_wall_seconds']) for row in rows])
    cases[case] = {
        'native_terrain': json.loads((directory / 'native_terrain_metrics.json').read_text()),
        'native_pcl': json.loads((directory / 'native_pcl_metrics.json').read_text()),
        'audited_nodes': len(rows),
        'ordered_observations_match_fixed_graph': [
            (int(row['id']), float(row['source_stamp']), int(row['weight'])) for row in rows
        ] == graph_observations,
        'nodes_with_depth': sum(int(row['depth_width']) > 0 for row in rows),
        'nodes_with_scan': sum(int(row['scan_points']) > 0 for row in rows),
        'per_node_grid_wall_s_min_median_p95_max': np.percentile(elapsed, [0, 50, 95, 100]).tolist(),
        'per_node_grid_cumulative_seconds': float(elapsed.sum()),
        'same_fixed_graph_sha256': graph_hash,
    }
keys = ['id', 'source_stamp', 'weight', 'rgb_width', 'rgb_height', 'depth_width', 'depth_height', 'scan_points']
same_observations = [[row[key] for key in keys] for row in node_rows['depth_full']] == [
    [row[key] for key in keys] for row in node_rows['grid_coarse']]
cases['matched_control'] = {'ground_source': 'grid_coarse/global_ground.pcd',
    'native_pcl': json.loads((OUTPUT / 'matched_control/native_pcl_metrics.json').read_text())}
stages = {}
for path in sorted((OUTPUT / 'stages').glob('*/resources.json')):
    measured = json.loads(path.read_text())
    stages[path.parent.name] = {key: value for key, value in measured.items() if key != 'samples'}
report = {'acquisition': acquisition, 'cases': cases, 'stage_resources': stages,
          'same_ordered_observations_for_depth_variants': same_observations,
          'timing_contract': {
              'native_terrain': 'wall_seconds is real stage elapsed time; native_grid_cumulative_seconds sums overlapping per-node LocalGridMaker calls and is not elapsed time or CPU time. worker_threads, opencv_threads and openmp_max_active_levels record concurrency.',
              'native_pcl': 'total_wall_seconds is real native PCL stage elapsed time; CPU time and peak process RSS are separate fields.',
              'wrapper': 'Stage wall_s includes subprocess startup and up to one polling interval at completion. Sampled process-tree RSS may double-count shared pages.',
              'graph_hash': 'fixed_graph_sha256 hashes optimized_poses.txt; fixed_graph_json_sha256 hashes the JSON representation.',
          },
          'interpretation': 'Single recorded-data run per variant, not repeated performance benchmarks. Finite height and larger cells do not establish free space or terrain accuracy. Full depth still undergoes native 5cm voxel filtering.',
          'initial_incomplete_acquisition': json.loads((OUTPUT / 'acquisition_failure.json').read_text())}
(OUTPUT / 'results.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report, indent=2))
