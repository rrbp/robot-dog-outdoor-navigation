"""Record message-header/arrival times only; do not reconstruct RTAB's synchronizer."""
from collections import Counter
from pathlib import Path
import json
import os
import signal
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rtabmap_msgs.msg import RGBDImage
from sensor_msgs.msg import Image, PointCloud2


def main():
    output = Path(os.environ['MAP_RUN_OUTPUT'])
    rclpy.init()
    node = rclpy.create_node('recovery_input_probe')
    # Diagnostic subscribers must not add reliable-ACK backpressure to the data path.
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    stream = (output / 'input_arrivals.jsonl').open('w', buffering=1)
    counts, max_age, latest = Counter(), {}, {}
    running = [True]
    signal.signal(signal.SIGUSR1, lambda *_: running.__setitem__(0, False))

    def observation(message, topic):
        clock_ns = node.get_clock().now().nanoseconds
        stamp_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        age = (clock_ns - stamp_ns) / 1e9
        row = {'topic': topic, 'stamp_ns': stamp_ns, 'clock_ns': clock_ns,
               'wall_ns': time.time_ns(), 'age_s': age, 'frame': message.header.frame_id}
        stream.write(json.dumps(row) + '\n')
        counts[topic] += 1
        latest[topic] = row
        max_age[topic] = max(max_age.get(topic, age), age)

    for message_type, topic in [(Image, '/camera/color/image_raw'),
                                 (Image, '/camera/aligned_depth_to_color/image_raw'),
                                 (RGBDImage, '/rtabmap/rgbd_image'),
                                 (PointCloud2, '/lio/cloud_deskewed'), (Odometry, '/lio/odom')]:
        node.create_subscription(message_type, topic, lambda message, name=topic: observation(message, name), qos)
    next_status = time.monotonic()
    while running[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() >= next_status:
            (output / 'input_progress.json').write_text(json.dumps(
                {'clock_ns': node.get_clock().now().nanoseconds, 'counts': counts,
                 'max_age_s': max_age, 'latest': latest}, indent=2))
            next_status = time.monotonic() + 10
    stream.close()
    node.destroy_node()
    rclpy.shutdown()
    (output / 'input_summary.json').write_text(json.dumps(
        {'counts': counts, 'max_age_s': max_age, 'diagnostic_qos': 'best_effort',
         'interpretation': 'Counts describe this observer, not internal RTAB delivery or synchronizer drops.'}, indent=2))


if __name__ == '__main__':
    main()
