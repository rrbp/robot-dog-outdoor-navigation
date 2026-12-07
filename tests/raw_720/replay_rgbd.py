"""Recorded camera arrivals -> native SDK D2C -> live rectification -> ROS.

Use .venv_camera/bin/python after sourcing ROS. No camera/device is opened.
The raw LIO replay controller owns the common source/monotonic clock schedule.
"""
import csv
import heapq
import json
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

from rgbd_geometry import RecordedCameraGeometry


def rows(path, name):
    with path.open() as source:
        for row in csv.DictReader(source):
            yield int(row['receive_monotonic_ns']), name, row


def main():
    dataset, output = Path(os.environ['LIO_DATASET']), Path(os.environ['LIO_RUN_OUTPUT'])
    calibration = json.loads((dataset / 'calibration/camera.json').read_text())
    geometry = RecordedCameraGeometry(dataset, calibration)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, lambda *_: exit(143))
    node = rclpy.create_node('recorded_camera_bridge')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    publishers = {name: node.create_publisher(Image, topic, qos) for name, topic in [
        ('rgb', '/camera/color/image_raw'), ('depth', '/camera/aligned_depth_to_color/image_raw')]}
    info_publisher = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos)
    (output / 'rgbd_ready').touch()
    while not (output / 'raw_replay.json').exists():
        time.sleep(.01)
    settings = json.loads((output / 'raw_replay.json').read_text())
    source_start = settings['source_start_ns']
    wall_start = settings['wall_start_mono_ns']
    offset = settings['receive_epoch_offset_ns']
    rate = settings['rate']
    q = geometry.color
    counts = dict(rgb=0, depth=0)
    framesets = missing_outputs = 0
    from itertools import groupby
    events = heapq.merge(rows(dataset / 'rgb.csv', 'rgb'), rows(dataset / 'depth.csv', 'depth'))
    try:
        with (output / 'rgbd_input.csv').open('w', newline='', buffering=1) as log:
            writer = csv.writer(log)
            writer.writerow(['receive_ns', 'rgb_frame_id', 'depth_frame_id', 'rgb_source_ns',
                             'depth_source_ns', 'schedule_lateness_ms', 'png_load_ms',
                             'sdk_and_rectify_ms', 'ros_publish_ms', 'rgb_published', 'depth_published'])
            for received, grouped in groupby(events, key=lambda event: event[0]):
                group = {name: row for _, name, row in grouped}
                # Reconstruct the recorded frameset, not nearest-image pairing.
                load_start = time.monotonic_ns()
                frames = geometry.frameset(group)
                loaded = time.monotonic_ns()
                deadline = wall_start + round((received + offset - source_start) / rate)
                remaining = deadline - loaded
                if remaining > 0:
                    time.sleep(remaining / 1e9)
                process_start = time.monotonic_ns()
                arrays = geometry.process(frames)
                processed = time.monotonic_ns()
                for name, pixels in arrays.items():
                    stamp = int(group[name]['global_us']) * 1000
                    header = Header(stamp=Time(sec=stamp // 10**9, nanosec=stamp % 10**9),
                                    frame_id='camera_color_optical_frame')
                    height, width = pixels.shape[:2]
                    if name == 'rgb':
                        info_publisher.publish(CameraInfo(
                            header=header, height=height, width=width, distortion_model='plumb_bob',
                            d=[0.]*5, k=geometry.k.flatten().tolist(),
                            r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                            p=[q['fx'], 0., q['cx'], 0., 0., q['fy'], q['cy'], 0., 0., 0., 1., 0.]))
                    publishers[name].publish(Image(
                        header=header, height=height, width=width,
                        encoding='rgb8' if name == 'rgb' else '32FC1', is_bigendian=False,
                        step=width * (3 if name == 'rgb' else 4), data=pixels.tobytes()))
                    counts[name] += 1
                done = time.monotonic_ns()
                framesets += 1
                missing_outputs += len(group.keys() - arrays.keys())
                writer.writerow([received + offset,
                                 *(group.get(name, {}).get('frame_id', '') for name in ['rgb', 'depth']),
                                 *(int(group[name]['global_us']) * 1000 if name in group else ''
                                   for name in ['rgb', 'depth']),
                                 max(0, process_start - deadline) / 1e6, (loaded - load_start) / 1e6,
                                 (processed - process_start) / 1e6, (done - processed) / 1e6,
                                 int('rgb' in arrays), int('depth' in arrays)])
        (output / 'rgbd_sender.json').write_text(json.dumps(dict(
            framesets=framesets, published=counts, native_missing_outputs=missing_outputs,
            alignment='Installed live Orbbec SDK AlignFilter(COLOR_STREAM)',
            rectification='Live RGB K/D; RGB INTER_LINEAR; aligned depth INTER_NEAREST; no added filtering',
            timing='Recorded global_us ROS stamps; recorded receive_monotonic_ns dispatch schedule',
            pairing='Exact saved frameset receive time, no nearest-neighbour pairing',
            limitations=['No USB transport/camera exposure/global-clock estimator recreation',
                         'Recorded frame index/global time carried outside factory-created SDK frames',
                         'PNG loading is replay overhead, measured separately']), indent=2) + '\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
