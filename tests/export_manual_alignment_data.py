"""Export real observations for manual reference-map / query-odom alignment.

This diagnostic export never estimates or installs a map<-odom transform.
Positions are body-datum meters; quaternions are xyzw. RGB comes from the
rectified replay bag, including times with no baseline RTAB observation.
"""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
import json
import sqlite3

import numpy as np
from PIL import Image as PILImage
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import Image
import yaml


ROOT = Path('/home/zhaolab/outdoor_navigation')
RUN = ROOT / 'tests/output/cross_session_480map_300query'
REFERENCE = ROOT / 'maps/lite3_480s_frozen'
BAG = ROOT / 'tests/output/lite3_300s_input/bag'
OUTPUT = RUN / 'alignment'
QUERY_SAMPLE_PERIOD_S = 1.0
JPEG_QUALITY = 90

OUTPUT.mkdir(parents=True, exist_ok=True)
(OUTPUT / 'images').mkdir(exist_ok=True)
odometry = np.asarray(json.loads((RUN / 'odometry.json').read_text()))
poses = {int(key): np.asarray(value) for key, value in
         json.loads((RUN / 'reference_poses.json').read_text()).items()}
extrinsics = yaml.safe_load((REFERENCE / 'extrinsics.yaml').read_text())
camera = next(item for item in extrinsics['transforms'] if item['child'] == 'camera_color_optical_frame')
base_from_camera = np.eye(4)
base_from_camera[:3, :3] = Rotation.from_quat(camera['quaternion']).as_matrix()
base_from_camera[:3, 3] = camera['translation']

# Reference photos retain their original compressed bytes. Use final optimized
# map<-base poses, not Node.pose, which stores the original odometry estimate.
database = sqlite3.connect('file:' + (REFERENCE / 'rtabmap.db').as_posix() + '?mode=ro&immutable=1', uri=True)
reference_nodes = []
for node_id, stamp, compressed in database.execute('SELECT Node.id,Node.stamp,Data.image FROM Node JOIN Data ON Node.id=Data.id ORDER BY Node.stamp'):
    if node_id not in poses:
        continue
    relative = f'images/ref_{node_id}.jpg'
    (OUTPUT / relative).write_bytes(compressed)
    pose = poses[node_id]
    reference_nodes.append({'id': node_id, 'stamp': stamp, 'position': pose[:3, 3].tolist(),
                            'quaternion': Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
                            'image': relative, 'timestamp_kind': 'RTAB Node stamp; RGB synchronized near this stamp'})
database.close()
for node in reference_nodes:
    node['elapsed_s'] = node['stamp'] - reference_nodes[0]['stamp']

# Read only RGB from the actual corrected bag. Select the first observed image
# at or after each 1 s target; no fabricated/mirrored/reversed camera views.
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='sqlite3'),
            rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/camera/color/image_raw']))
start, end = odometry[0, 0], odometry[-1, 0]
target = start
query_nodes = []
while reader.has_next():
    topic, serialized, record_ns = reader.read_next()
    message = deserialize_message(serialized, Image)
    stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
    stamp = stamp_ns / 1e9
    if stamp < target:
        continue
    if stamp > end:
        break
    pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = pixels[:, :message.width * 3].reshape(message.height, message.width, 3)
    node_id = f'q{len(query_nodes):04d}'
    relative = f'images/{node_id}.jpg'
    PILImage.fromarray(pixels).save(OUTPUT / relative, quality=JPEG_QUALITY)
    query_nodes.append({'id': node_id, 'stamp': stamp, 'stamp_ns': stamp_ns,
                        'bag_record_ns': record_ns, 'elapsed_s': stamp - start,
                        'image': relative, 'timestamp_kind': 'actual corrected RGB header',
                        'encoding': message.encoding, 'width': message.width, 'height': message.height})
    target += QUERY_SAMPLE_PERIOD_S

# Interpolate the baseline's measured LIO only within its time support. The
# shortest rotation interpolation preserves the full 3D body orientation.
stamps = np.asarray([node['stamp'] for node in query_nodes])
positions = np.column_stack([np.interp(stamps, odometry[:, 0], odometry[:, axis]) for axis in [1, 2, 3]])
quaternions = Slerp(odometry[:, 0], Rotation.from_quat(odometry[:, 4:8]))(stamps).as_quat()
right = np.searchsorted(odometry[:, 0], stamps, side='right')
right = np.minimum(right, len(odometry) - 1)
left = np.maximum(right - 1, 0)
for node, xyz, quat, lower, upper in zip(query_nodes, positions, quaternions, left, right):
    node.update(position=xyz.tolist(), quaternion=quat.tolist(),
                pose_bracket_s=[float(odometry[lower, 0]), float(odometry[upper, 0])],
                pose_bracket_span_s=float(odometry[upper, 0] - odometry[lower, 0]))

baseline_info = json.loads((RUN / 'info.json').read_text())
info_stamps = np.asarray([row['stamp'] for row in baseline_info])
for node in query_nodes:
    index = int(np.abs(info_stamps - node['stamp']).argmin())
    node['nearest_baseline_info_stamp'] = float(info_stamps[index])
    node['nearest_baseline_info_offset_s'] = float(info_stamps[index] - node['stamp'])

source_paths = [RUN / 'odometry.json', RUN / 'reference_poses.json', REFERENCE / 'extrinsics.yaml', BAG / 'metadata.yaml', Path(__file__)]
data = {
    'schema': 1,
    'reference': {'name': '480 秒冻结地图 · 顺时针', 'frame': 'map', 'base_from_camera': base_from_camera.tolist(),
                  'extrinsics_note': extrinsics['status'], 'elapsed_origin': 'first retained optimized reference node'},
    'query': {'name': '300 秒查询 LIO · 逆时针', 'frame': 'odom', 'base_from_camera': base_from_camera.tolist(),
              'extrinsics_note': extrinsics['status'], 'elapsed_origin': 'first baseline LIO output'},
    'reference_nodes': reference_nodes,
    'query_nodes': query_nodes,
    'query_trajectory': odometry[:, :4].tolist(),
    'provenance': {'exported_utc': datetime.now(timezone.utc).isoformat(), 'reference_directory': str(REFERENCE),
                   'query_bag': str(BAG), 'query_pose_source': str(RUN / 'odometry.json'),
                   'reference_pose_source': str(RUN / 'reference_poses.json'),
                   'reference_db_baseline_sha256_manifest': (RUN / 'reference_sha256_before.txt').read_text(),
                   'source_sha256': {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in source_paths},
                   'query_sampling': f'first actual RGB at/after each {QUERY_SAMPLE_PERIOD_S} s target inside LIO support',
                   'query_rgb': f'actual rectified rgb8 bag image, JPEG quality {JPEG_QUALITY}; no geometric augmentation',
                   'reference_rgb': 'original Data.image bytes; Node timestamp is not claimed to be exact RGB exposure timestamp',
                   'user_direction_statement': '480 s clockwise, 300 s counter-clockwise; user supplied',
                   'manual_only': True, 'external_pose_ground_truth': False,
                   'scope': 'Read-only inputs. Never imports the separate 300 s map or baseline startup map<-odom. No transform is inferred here.'}
}
(OUTPUT / 'data.json').write_text(json.dumps(data, ensure_ascii=False, separators=(',', ':')), encoding='utf-8')
summary = {'reference_nodes': len(reference_nodes), 'query_nodes': len(query_nodes), 'query_lio_points': len(odometry),
           'query_elapsed_first_last_s': [query_nodes[0]['elapsed_s'], query_nodes[-1]['elapsed_s']],
           'query_nodes_inside_baseline_info_gap': int(sum(172.94759726524353 < node['elapsed_s'] < 216.68575596809387 for node in query_nodes)),
           'max_pose_bracket_span_s': max(node['pose_bracket_span_s'] for node in query_nodes),
           'image_bytes': sum(path.stat().st_size for path in (OUTPUT / 'images').iterdir()),
           'data_sha256': hashlib.sha256((OUTPUT / 'data.json').read_bytes()).hexdigest()}
(OUTPUT / 'export_summary.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
