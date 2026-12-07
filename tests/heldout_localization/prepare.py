"""Identify genuinely absent RGB observations before a same-recording localization test."""
from collections import defaultdict
from pathlib import Path
import hashlib
import json
import sqlite3

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUTPUT = ROOT / 'tests/output/heldout_localization'
BAG = ROOT / 'tests/output/lite3_480s_input/bag/bag_0.db3'
META = ROOT / 'tests/output/terrain_sampling/grid_coarse/navigation/map_meta.yaml'
OFFSETS = [80, 220, 360]
DURATION = 25

OUTPUT.mkdir(parents=True, exist_ok=True)
meta = yaml.safe_load(META.read_text())
database = META.parent / meta['source_database']
with sqlite3.connect('file:' + str(database) + '?mode=ro', uri=True) as db:
    stored = [{'node_id': row[0], 'node_stamp': row[1], 'weight': row[2],
               'image_sha256': hashlib.sha256(row[3]).hexdigest(), 'image_bytes': len(row[3])}
              for row in db.execute('SELECT Node.id,Node.stamp,Node.weight,Data.image FROM Node JOIN Data ON Node.id=Data.id ORDER BY Node.id')]
by_hash = defaultdict(list)
for row in stored:
    by_hash[row['image_sha256']].append(row['node_id'])

# Use the existing converted RGB bytes, not another undistortion of the raw PNG.
# RTAB compressImage2 calls default cv::imencode; RGB8 is converted to BGR first.
source = []
with sqlite3.connect('file:' + str(BAG) + '?mode=ro', uri=True) as bag:
    topics = dict(bag.execute('SELECT name,id FROM topics'))
    for message_id, receive_stamp, data in bag.execute(
            'SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/camera/color/image_raw'],)):
        msg = deserialize_message(data, Image)
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        compressed = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))[1]
        digest = hashlib.sha256(compressed).hexdigest()
        source.append({'bag_message_id': message_id, 'bag_stamp_ns': receive_stamp,
                       'rgb_stamp_ns': msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                       'jpeg_sha256': digest, 'reference_node_ids': by_hash[digest]})
        if len(source) % 1000 == 0:
            print('RGB encoded', len(source), flush=True)

source_by_hash = defaultdict(list)
for row in source:
    source_by_hash[row['jpeg_sha256']].append(row['rgb_stamp_ns'])
unmatched = [row['node_id'] for row in stored if not source_by_hash[row['image_sha256']]]
for row in stored:
    row['source_rgb_stamps_ns'] = source_by_hash[row['image_sha256']]
conversion = json.loads((ROOT / 'tests/output/lite3_480s_input/conversion.json').read_text())
begin_ns = conversion['first_message_utc_ns']
windows = []
for offset in OFFSETS:
    start = begin_ns + offset * 10**9
    candidates = [row for row in source if start <= row['rgb_stamp_ns'] < start + DURATION * 10**9]
    # Equal compressed observations, including any duplicates, are all excluded.
    selected = [row for row in candidates if not row['reference_node_ids']]
    windows.append({'offset_s': offset, 'start_ns': start, 'duration_s': DURATION,
                    'all_rgb_count': len(candidates), 'heldout_rgb_count': len(selected), 'rgb': selected})
identity = {'opencv_python_version': cv2.__version__, 'method': 'Exact SHA256 equality of RTAB default JPEG bytes from existing bag RGB8 converted to BGR; unmatched reference images are recorded without blocking execution.',
            'database': str(database), 'database_sha256': meta['source_database_sha256'], 'map_version': meta['map_version'],
            'stored_images': len(stored), 'ordinary_nodes': sum(row['weight'] >= 0 for row in stored),
            'intermediate_nodes': sum(row['weight'] < 0 for row in stored), 'source_rgb_count': len(source),
            'source_rgb_matching_reference': sum(bool(row['reference_node_ids']) for row in source),
            'reference_nodes_not_matched': unmatched,
            'duplicate_source_jpeg_hashes': sum(len(rows) > 1 for rows in source_by_hash.values()),
            'heldout_count': sum(not row['reference_node_ids'] for row in source),
            'heldout_is_same_recording_not_cross_session': True,
            'node_stamp_is_not_assumed_rgb_stamp': True, 'stored': stored, 'source': source}
(OUTPUT / 'image_identity.json').write_text(json.dumps(identity))
(OUTPUT / 'windows.json').write_text(json.dumps(windows))
# Describe the visual-only experiment without runtime fingerprint rejection.
# DB/map/graph files remain the original files, not copies.
formal_text = (META.parent / meta['rtabmap_config']).read_text()
config = yaml.safe_load(formal_text)
config['/rtabmap/rtabmap']['ros__parameters'].update({'Reg/Strategy': '0', 'subscribe_scan_cloud': False})
test_config = OUTPUT / 'rtabmap_visual_test.yaml'
test_config.write_text(yaml.safe_dump(config, sort_keys=False))
for key in ['source_database', 'optimized_poses', 'extrinsics', 'nav_grid_image', 'nav_grid', 'rtabmap_config']:
    meta[key] = str(META.parent / meta[key])
meta['rtabmap_config'] = str(test_config)
meta['rtabmap_config_sha256'] = hashlib.sha256(test_config.read_bytes()).hexdigest()
meta['test_scope'] = 'Same-recording heldout RGB-D visual-only Reg0; no scan/ICP, no FAST, no movement; formal profile unchanged.'
(OUTPUT / 'map_meta_test.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
print(json.dumps({key: value for key, value in identity.items() if key not in ['stored', 'source']}), flush=True)
print(json.dumps([{key: value for key, value in window.items() if key != 'rgb'} for window in windows]), flush=True)
