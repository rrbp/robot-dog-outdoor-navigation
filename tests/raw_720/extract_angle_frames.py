"""Decode two short raw-PCAP windows through the existing live SDK, without LIO."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

ROOT = Path('/home/zhaolab/outdoor_navigation')
BASE = ROOT / 'tests/output/raw_720_20261113'
OUT = BASE / 'angle_frames'
TARGETS = [200., 500.]
HALF_WINDOW = .7
PORT = 23681
sys.path.insert(0, str(ROOT / 'tests'))
from replay_lio_inputs import lidar_packets

OUT.mkdir(parents=True, exist_ok=True)
replay = json.loads((BASE / 'lio_iter3_stride6_40k_clean/raw_replay.json').read_text())
dataset = Path(replay['dataset'])
origin_ns = replay['source_start_ns']
windows = [[] for _ in TARGETS]
index = 0
packets = lidar_packets(dataset, replay['lidar_ip'])
for ns, payload, truncated in packets:
    relative = (ns - origin_ns) / 1e9
    while index < len(TARGETS) and relative > TARGETS[index] + HALF_WINDOW:
        print(f'PCAP window {TARGETS[index]:g}s: {len(windows[index])} packets', flush=True)
        index += 1
    if index == len(TARGETS):
        break
    if relative >= TARGETS[index] - HALF_WINDOW:
        windows[index].append((ns, payload))
packets.close()

# Mirror the packed output of application/native_sensors/live_lidar.cpp.
dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                  ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])
clouds = []
def receive(msg):
    assert msg.point_step == dtype.itemsize and msg.height == 1
    stamp = int(msg.header.stamp.sec) * 1_000_000_000 + msg.header.stamp.nanosec
    clouds.append((stamp, np.frombuffer(msg.data, dtype=dtype).copy()))

rclpy.init()
node = rclpy.create_node('raw_angle_frame_capture')
sub = node.create_subscription(PointCloud2, '/sensors/lidar/points', receive,
                               QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
spin = threading.Thread(target=rclpy.spin, args=(node,))
log = (OUT / 'decoder.log').open('w')
bridge = subprocess.Popen([
    str(ROOT / 'build/native_sensors/nonmotion_lidar_bridge'), '--ros-args',
    '-p', 'host_ip:=127.0.0.1', '-p', 'device_ip:=127.0.0.1',
    '-p', f'udp_port:={PORT}', '-p', f'correction_file:={dataset}/calibration/lidar_angles.csv',
    '-p', f'sdk_log:={OUT}/sdk.log'], stdout=log, stderr=subprocess.STDOUT)
spin.start()
try:
    deadline = time.monotonic() + 10
    while node.count_publishers('/sensors/lidar/points') == 0:
        if time.monotonic() > deadline or bridge.poll() is not None:
            raise RuntimeError('Isolated SDK publisher did not start; inspect decoder.log')
        time.sleep(.1)
    time.sleep(1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        for window in windows:
            wall = time.monotonic_ns()
            first_ns = window[0][0]
            for ns, payload in window:
                remaining = (wall + ns - first_ns - time.monotonic_ns()) / 1e9
                if remaining > 0:
                    time.sleep(remaining)
                udp.sendto(payload, ('127.0.0.1', PORT))
            time.sleep(.5)
    time.sleep(1)
finally:
    bridge.send_signal(signal.SIGINT)
    bridge.wait(timeout=20)
    rclpy.shutdown()
    spin.join()
    node.destroy_node()
    log.close()

rows = []
for target in TARGETS:
    stamp, points = min(clouds, key=lambda item: abs((item[0]-origin_ns)/1e9-target))
    actual = (stamp-origin_ns)/1e9
    assert abs(actual-target) < .1
    filename = f'cloud_{int(target)}s.npy'
    np.save(OUT / filename, points)
    row = dict(target_s=target, scan_start_s=actual, scan_start_utc_ns=stamp,
               scan_end_s=float(points['timestamp'].max() - origin_ns/1e9),
               sdk_points=len(points), file=filename)
    rows.append(row)
    print(json.dumps(row), flush=True)
(OUT / 'frames.json').write_text(json.dumps(dict(
    dataset=str(dataset), source_start_ns=origin_ns, frames=rows,
    decoder='Existing live Hesai SDK bridge; original PCAP UDP over isolated loopback',
    coordinates='Original LiDAR XYZ; nominal robot direction is (-y, x, z)',
    preprocessing='No stride, angular crop, voxel sampling, or IMU deskew applied',
    ros_domain=os.environ['ROS_DOMAIN_ID'], udp_port=PORT,
    observed_clouds=[dict(scan_start_s=(stamp-origin_ns)/1e9, points=len(p)) for stamp,p in clouds]), indent=2)+'\n')
