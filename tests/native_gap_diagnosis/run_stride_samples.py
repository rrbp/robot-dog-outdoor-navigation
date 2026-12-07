"""Two saved views, current native settings, depth stride 1/2/4; no map export."""
from pathlib import Path
import hashlib
import json
import os
import sqlite3
import subprocess

import numpy as np
import pandas as pd
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUTPUT = ROOT / 'tests/output/depth_stride_samples'
GAPS = ROOT / 'tests/output/navigation_obstacles/gaps'
B = ROOT / 'maps/lite3_480s_b'
C = ROOT / 'maps/lite3_480s_stride4'
NODES = [1654, 3633]
OUTPUT.mkdir(exist_ok=True)

# Read-only DB handles and compact hashes protect production artifacts.
protected = [ROOT / 'application/config' / n for n in ['nav_grid.yaml', 'rtabmap_b.yaml']]
for bundle in [B, C]:
    protected += [bundle / n for n in ['nav_grid.pgm', 'nav_grid.yaml', 'map_meta.yaml',
                  'annotations/annotations.yaml', 'localization/optimized_poses.txt',
                  'config/nav_grid.yaml', 'config/rtabmap_b.yaml']]
def fingerprints():
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
def db_stats():
    return {str(p.relative_to(ROOT)): {'bytes': p.stat().st_size, 'mtime_ns': p.stat().st_mtime_ns,
            'inode': p.stat().st_ino} for p in [B/'localization/rtabmap.db', C/'localization/rtabmap.db']}
before, stats_before = fingerprints(), db_stats()
db_b = sqlite3.connect('file:'+str(B/'localization/rtabmap.db')+'?mode=ro', uri=True)
db_c = sqlite3.connect('file:'+str(C/'localization/rtabmap.db')+'?mode=ro', uri=True)
identity = []
for node in [1644, 1654, 1672, 3633]:
    stamp = db_b.execute('select stamp from Node where id=?', (node,)).fetchone()[0]
    cid, cstamp, delta = db_c.execute('select id,stamp,abs(stamp-?) d from Node order by d limit 1', (stamp,)).fetchone()
    item = {'B_node': node, 'B_stamp': stamp, 'C_nearest_node': cid, 'C_stamp': cstamp, 'absolute_seconds': delta}
    for name, conn, nid in [('B', db_b, node), ('C', db_c, cid)]:
        blobs = conn.execute('select image,depth,calibration from Data where id=?', (nid,)).fetchone()
        item[name+'_sha256'] = {key: hashlib.sha256(blob).hexdigest() for key, blob in zip(['image','depth','calibration'], blobs)}
    identity.append(item)
db_b.close(); db_c.close()

# All strides share the exact B observations and full optimized pose (roll/pitch included).
poses = np.loadtxt(B/'localization/optimized_poses.txt')
np.savetxt(OUTPUT/'selected_poses.txt', poses[np.isin(poses[:,0], NODES)], fmt='%.17g',
           header='id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz')
app = yaml.safe_load((ROOT/'application/config/nav_grid.yaml').read_text())
app['local_grid'].update({'Grid/ClusterRadius':'0.1', 'Grid/MinClusterSize':'10', 'Grid/NormalK':'20'})
(OUTPUT/'effective_nav_grid.yaml').write_text(yaml.safe_dump(app, sort_keys=False))
settings = yaml.safe_load((GAPS/'diagnostic_config.yaml').read_text())
settings.update(trace_native_flat=True, ground_angles=[45], regions=[{'name':'start','bbox':[-5,5,-5,5]},
                         {'name':'bottom','bbox':[-45,-36,-104,-99]}])
results = []
for stride in [1,2,4]:
    folder = OUTPUT/f'stride_{stride}'
    folder.mkdir(exist_ok=True)
    settings['depth_stride'] = stride
    (folder/'diagnostic_config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
    with (folder/'native.log').open('w') as log:
        subprocess.run([str(GAPS/'build/diagnose'), str(B/'localization/rtabmap.db'),
                        str(OUTPUT/'effective_nav_grid.yaml'), str(OUTPUT/'selected_poses.txt'),
                        str(folder/'diagnostic_config.yaml'), str(folder)], check=True, stdout=log, stderr=subprocess.STDOUT)
    for stem,width in [('roi_prevoxel',11),('roi_voxels',14)]:
        points = np.fromfile(folder/f'{stem}.bin',dtype=np.float32).reshape(-1,width)
        np.savez_compressed(folder/f'{stem}.npz',points=points)
        (folder/f'{stem}.bin').unlink()
    for name in ['trace_points','node_cell_support','trace_clusters','trace_components']:
        pd.read_csv(folder/f'{name}.csv').to_csv(folder/f'{name}.csv.gz',index=False)
        (folder/f'{name}.csv').unlink()
    counts = pd.read_csv(folder/'node_counts.csv')
    counts['ignored_points'] = counts.input_points-counts.ground_points-counts.obstacle_points
    counts.to_csv(folder/'node_counts.csv',index=False)
    results.append({'stride':stride,'native_metrics':json.loads((folder/'native_metrics.json').read_text()),
                    'full_frame_counts':counts.to_dict('records')})

after, stats_after = fingerprints(), db_stats()
audit = {'nodes':NODES,'strides':[1,2,4],'source_bundle':'B','identity_audit':identity,
         'source_selection':'C lacks exact B3633 timestamp; B1654/C1408 stamps match but compressed RGB/depth/calibration differ. Use B consistently; no C-equivalence claim.',
         'actual_cpu_affinity':sorted(os.sched_getaffinity(0)),'results':results,
         'protected_hashes_before':before,'protected_hashes_after':after,'protected_files_unchanged':before==after,
         'database_stat_before':stats_before,'database_stat_after':stats_after,'database_stats_unchanged':stats_before==stats_after,
         'diagnose_source_sha256':hashlib.sha256((ROOT/'tests/native_gap_diagnosis/diagnose.cpp').read_bytes()).hexdigest(),
         'diagnose_binary_sha256':hashlib.sha256((GAPS/'build/diagnose').read_bytes()).hexdigest(),
         'full_view_segmentation_before_roi_crop':True,'sensor_0':'LiDAR unchanged control','sensor_1':'RGB-D',
         'roi_binary_columns':['node_id','sensor','point_index','col','row','map_x','map_y','map_z','base_x','base_y','base_z','flags45','unused_flag','unused_flag'],
         'global_fusion':'0.3m/8 supports recorded only; no global grid built',
         'normals_trace':'Exact native normalFiltering pass/fail, not normal vectors. Min1 components are diagnostic only; classification retains min10.',
         'no_ros_replay_map_export_default_change_or_service_restart':True}
(OUTPUT/'audit.json').write_text(json.dumps(audit,indent=2))
print(json.dumps({'complete':True,'protected_files_unchanged':before==after,'database_stats_unchanged':stats_before==stats_after,'results':results}),flush=True)
