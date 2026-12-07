"""Header-only saved-data observation; no gating or point payload decoding."""
import csv
import json
import os
import signal
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data


def main():
    output = Path(os.environ['LIO_RUN_OUTPUT'])
    rclpy.init()
    node = rclpy.create_node('adaptive_lio_probe')
    clock_ns = 0
    running = True
    streams = {}
    writers = {}
    counts = dict.fromkeys(('clock', 'input', 'odom', 'body', 'world'), 0)
    for name in counts:
        streams[name] = (output / (name + '.csv')).open('w', newline='')
        writers[name] = csv.writer(streams[name])
        header = ['source_ns', 'recv_monotonic_ns', 'recv_wall_ns', 'latest_clock_ns', 'source_age_s']
        if name == 'odom':
            header += ['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'frame', 'child_frame', 'pose_covariance', 'twist_covariance']
        elif name != 'clock':
            header += ['points', 'frame']
        writers[name].writerow(header)

    def stop(*_):
        nonlocal running
        running = False

    def record(msg, name):
        nonlocal clock_ns
        stamp = msg.clock if name == 'clock' else msg.header.stamp
        source_ns = stamp.sec * 10**9 + stamp.nanosec
        if name == 'clock':
            clock_ns = source_ns
        row = [source_ns, time.monotonic_ns(), time.time_ns(), clock_ns, (clock_ns - source_ns) / 1e9]
        if name == 'odom':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            row += [p.x, p.y, p.z, q.x, q.y, q.z, q.w, msg.header.frame_id, msg.child_frame_id,
                    json.dumps(list(msg.pose.covariance)), json.dumps(list(msg.twist.covariance))]
        elif name != 'clock':
            row += [msg.width * msg.height, msg.header.frame_id]
        writers[name].writerow(row)
        counts[name] += 1
        if counts[name] % 100 == 0:
            streams[name].flush()

    signal.signal(signal.SIGUSR1, stop)
    signal.signal(signal.SIGTERM, stop)
    node.create_subscription(Clock, '/clock', lambda m: record(m, 'clock'), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/sensors/lidar/points', lambda m: record(m, 'input'), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/lio/odom', lambda m: record(m, 'odom'), 1000)
    node.create_subscription(PointCloud2, '/lio/cloud_deskewed', lambda m: record(m, 'body'), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/lio/cloud_registered', lambda m: record(m, 'world'), qos_profile_sensor_data)
    (output / 'probe_ready').write_text(str(os.getpid()) + '\n')
    while running:
        rclpy.spin_once(node, timeout_sec=0.1)
    for stream in streams.values():
        stream.close()
    (output / 'probe_counts.json').write_text(json.dumps(counts, indent=2) + '\n')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
