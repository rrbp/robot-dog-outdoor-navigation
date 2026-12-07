"""Saved raw720 views through native diagnostics; SAMPLE_PROFILE=curb or lidar."""
from pathlib import Path
import json
import os
import subprocess

import numpy as np
import pandas as pd
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
RUN = ROOT / 'tests/output/raw_720_20261113/lio_rtab_crop8_online'
PROFILE = os.environ.get('SAMPLE_PROFILE', 'curb')
TARGET_SECONDS = [15, 60, 100, 150, 190, 200, 260, 300, 330, 400, 470, 500, 550, 600, 650, 700]
SOURCE_START = int((RUN / 'source_start_ns').read_text()) / 1e9
poses = np.loadtxt(RUN / 'localization/optimized_poses.txt')
profiles = {
    'curb': ('curb_geometry_720', [1546, 2510, 3008], True),
    'lidar': ('lidar_classification_720',
              [int(poses[np.argmin(abs(poses[:, 1] - SOURCE_START - t)), 0]) for t in TARGET_SECONDS], False),
}
folder, NODES, TRACE = profiles[PROFILE]
OUT = ROOT / 'tests/output' / folder
OUT.mkdir(exist_ok=True)
np.savetxt(OUT / 'selected_optimized_poses.txt', poses[np.isin(poses[:, 0], NODES)],
           fmt='%.17g', header='id stamp weight optimized_map_from_base_3x4')
metrics = json.loads((RUN / 'native_nav_metrics.json').read_text())
config = {'local_grid': metrics['native_parameters']['local'],
          'global_grid': metrics['native_parameters']['global']}
(OUT / 'effective_nav_grid.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
settings = {'origin': [-500, -500], 'resolution': .3, 'width': 3334,
            'trace_native_flat': TRACE, 'ground_angles': [45], 'depth_stride': 2,
            'regions': [{'name': 'whole_view', 'bbox': [-500, 500, -500, 500]}]}
(OUT / 'diagnostic_config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
database = str(RUN / 'localization/rtabmap.db')
with (OUT / 'native.log').open('w') as log:
    subprocess.run([str(ROOT / 'tests/output/navigation_obstacles/gaps/photo_build/export_gap_images'),
                    database, str(OUT / 'selected_optimized_poses.txt'), str(OUT), '--all'],
                   check=True, stdout=log, stderr=subprocess.STDOUT)
    # Raw odometry roll/pitch, as in the current online worker. "map_xyz" columns
    # from this historical tool consequently mean raw-odom XYZ in this run.
    subprocess.run([str(ROOT / 'tests/output/navigation_obstacles/gaps/build/diagnose'),
                    database, str(OUT / 'effective_nav_grid.yaml'), str(OUT / 'raw_poses.txt'),
                    str(OUT / 'diagnostic_config.yaml'), str(OUT)],
                   check=True, stdout=log, stderr=subprocess.STDOUT)
for stem, width in [('roi_prevoxel', 11), ('roi_voxels', 14)]:
    data = np.fromfile(OUT / (stem + '.bin'), dtype=np.float32).reshape(-1, width)
    if PROFILE == 'lidar':
        # Native classification already ran on both complete views. Export only
        # LiDAR for visualization; no extra point sampling or relabeling.
        np.savez_compressed(OUT / (stem.replace('roi_', 'lidar_') + '.npz'), points=data[data[:, 1] == 0])
    else:
        np.savez_compressed(OUT / (stem + '.npz'), points=data)

original = pd.read_csv(RUN / 'node_nav.csv').set_index('id')
repeated = pd.read_csv(OUT / 'node_counts.csv').groupby('node_id')[['ground_points', 'obstacle_points']].sum()
comparison = {'nodes': NODES, 'repeated_native_counts': repeated.to_dict('index'),
              'original_online_counts': original.loc[NODES, ['ground_points', 'obstacle_points']].to_dict('index'),
              'all_counts_match': bool((repeated == original.loc[repeated.index, repeated.columns]).to_numpy().all())}
(OUT / 'online_count_comparison.json').write_text(json.dumps(comparison, indent=2))
audit = {'source_run': str(RUN), 'nodes': NODES, 'classification': 'native segmentCloud; full view',
         'classification_pose': 'raw DB odometry, not optimized map pose',
         'map_overlay_pose': 'saved final optimized pose', 'native_trace': '45deg, NormalK20, radius0.1m, min10',
         'parameters': config, 'global_fusion_rerun': False,
         'historical_column_names': 'map_x/y/z in trace are raw odometry here; use exported base_xyz for RGB/map projection',
         'scope': 'selected saved views; read-only DB; no ROS/replay/model/default changes',
         'profile': PROFILE, 'source_start_seconds': SOURCE_START,
         'target_seconds': TARGET_SECONDS if PROFILE == 'lidar' else [],
         'source_lio_parameters': yaml.safe_load((RUN / 'parameters.yaml').read_text())}
(OUT / 'audit.json').write_text(json.dumps(audit, indent=2))
print((OUT / 'native_metrics.json').read_text())
