"""Read the written bag back and report the actual sensor message contract."""
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RUN = Path('/home/zhaolab/outdoor_navigation/tests/output/outdoor_walk01_full_v2')
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(RUN / 'bag'), storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('', ''))
types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
counts = {topic: 0 for topic in types}
first_stamp, last_stamp, frames, schema = {}, {}, {}, {}
nonincreasing = {topic: 0 for topic in types}
record_vs_header_ns = 0
point_count = 0
header_vs_first_point_ns = 0.
longest_scan_seconds = 0.
ring_min, ring_max = 65535, 0
while reader.has_next():
    topic, serialized, recorded_ns = reader.read_next()
    msg = deserialize_message(serialized, types[topic])
    header_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    if counts[topic] == 0:
        first_stamp[topic] = header_ns
        frames[topic] = msg.header.frame_id
        if 'Image' in types[topic].__name__:
            schema[topic] = dict(encoding=msg.encoding, width=msg.width, height=msg.height)
        elif 'PointCloud2' in types[topic].__name__:
            schema[topic] = dict(point_step=msg.point_step,
                                 fields=[dict(name=f.name, offset=f.offset, datatype=f.datatype) for f in msg.fields])
        elif types[topic].__name__ == 'CameraInfo':
            schema[topic] = dict(width=msg.width, height=msg.height, k=list(msg.k), d=list(msg.d))
        elif types[topic].__name__ == 'Imu':
            schema[topic] = dict(orientation_covariance=list(msg.orientation_covariance),
                                 first_angular_velocity=[msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z],
                                 first_linear_acceleration=[msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
    elif header_ns <= last_stamp[topic]:
        nonincreasing[topic] += 1
    counts[topic] += 1
    last_stamp[topic] = header_ns
    record_vs_header_ns = max(record_vs_header_ns, abs(recorded_ns - header_ns))
    if topic == '/sensors/lidar/points':
        points = np.frombuffer(msg.data, dtype=POINT_DTYPE)
        point_count += len(points)
        first_time, last_time = points['timestamp'].min(), points['timestamp'].max()
        # float64 absolute seconds have ~0.24 us quantization at this epoch.
        header_vs_first_point_ns = max(header_vs_first_point_ns, abs(first_time - header_ns / 1e9) * 1e9)
        longest_scan_seconds = max(longest_scan_seconds, float(last_time - first_time))
        ring_min, ring_max = min(ring_min, int(points['ring'].min())), max(ring_max, int(points['ring'].max()))
report = dict(bag=str(RUN / 'bag'), message_counts=counts, frame_ids=frames, schemas=schema,
              first_header_utc_ns=first_stamp, last_header_utc_ns=last_stamp,
              nonincreasing_headers=nonincreasing, max_record_vs_header_ns=record_vs_header_ns,
              lidar_point_count=point_count, ring_range=[ring_min, ring_max],
              max_header_vs_first_point_ns=header_vs_first_point_ns, longest_scan_seconds=longest_scan_seconds)
(RUN / 'bag_readback.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
