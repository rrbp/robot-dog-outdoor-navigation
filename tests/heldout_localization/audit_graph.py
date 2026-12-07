"""Timing-excluded cold-load cache audit; no observations or optimization service."""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rtabmap_msgs.srv import GetNodesInRadius

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUTPUT = ROOT / 'tests/output/heldout_localization'
SHARED = ROOT / 'tests/output/terrain_sampling/shared'
os.environ.update(ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1')
reference = np.loadtxt(SHARED / 'optimized_poses.txt')
expected = {int(row[0]): row[3:15].reshape(3, 4) for row in reference}
rclpy.init()
node = rclpy.create_node('heldout_cache_audit')
client = node.create_client(GetNodesInRadius, '/rtabmap/rtabmap/get_nodes_in_radius')
log = (OUTPUT / 'cache_audit_launch.log').open('w')
process = subprocess.Popen(['ros2', 'launch', 'outdoor_navigation', 'saved_map_localization.launch.py',
    'map_meta:=' + str(OUTPUT / 'map_meta_test.yaml'), 'use_sim_time:=true', 'lio:=false'],
    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
try:
    client.wait_for_service()
    # This service copies _optimizedPoses through findNearestNodes. Unlike
    # GetMap(optimized=true), it does not call optimizeCurrentMap or write DB.
    future = client.call_async(GetNodesInRadius.Request(node_id=1, radius=1000.0, k=0))
    rclpy.spin_until_future_complete(node, future)
    response = future.result()
    rows = []
    for node_id, pose in zip(response.ids, response.poses):
        p, q = pose.position, pose.orientation
        actual_r = Rotation.from_quat([q.x, q.y, q.z, q.w])
        matrix = expected[node_id]
        rows.append({'node_id': node_id, 'position': [p.x, p.y, p.z], 'quaternion': [q.x, q.y, q.z, q.w],
                     'translation_error_m': float(np.linalg.norm(matrix[:, 3] - [p.x, p.y, p.z])),
                     'rotation_error_rad': float((Rotation.from_matrix(matrix[:, :3]).inv() * actual_r).magnitude())})
    result = {'scope': 'Extra cold startup after all three timed tests; no query observations. Initial runtime cached graph only.',
              'service': '/rtabmap/rtabmap/get_nodes_in_radius', 'request': {'node_id': 1, 'radius': 1000.0, 'k': 0},
              'canonical_nodes': len(expected), 'returned_nodes': len(rows),
              'missing_canonical_ids': sorted(set(expected) - set(response.ids)),
              'max_translation_error_m': max(row['translation_error_m'] for row in rows),
              'max_rotation_error_rad': max(row['rotation_error_rad'] for row in rows), 'poses': rows}
    (OUTPUT / 'runtime_graph_audit.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({key: value for key, value in result.items() if key != 'poses'}), flush=True)
finally:
    os.killpg(process.pid, signal.SIGINT)
    process.wait(timeout=30)
    log.close()
    node.destroy_node()
    rclpy.shutdown()
with (SHARED / 'rtabmap.db').open('rb') as stream:
    digest = hashlib.file_digest(stream, 'sha256').hexdigest()
result['database_sha256_after'] = digest
result['database_unchanged'] = digest == json.loads((OUTPUT / 'run_audit.json').read_text())['database_sha256_after']
(OUTPUT / 'runtime_graph_audit.json').write_text(json.dumps(result, indent=2))
