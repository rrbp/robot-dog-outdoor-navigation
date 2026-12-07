"""Exercise the installed camera launch command and RGB-D sync in isolated ROS domain 86."""
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='86', ROS_LOCALHOST_ONLY='1')
import rclpy
from sensor_msgs.msg import Image, CameraInfo
from rtabmap_msgs.msg import RGBDImage
from launch import LaunchContext
from launch.utilities import perform_substitutions

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'runs/camera_runtime_check'
OUT.mkdir(exist_ok=True)
source = ROOT / 'install/outdoor_navigation/share/outdoor_navigation/launch/live_sensors.launch.py'
spec = importlib.util.spec_from_file_location('live_sensors_check', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
context = LaunchContext()
context.launch_configurations.update(workspace=str(ROOT), output_dir=str(OUT))
action = module.launch_sensors(context)[0]
command = [perform_substitutions(context, item) for item in action.cmd]
assert command[0] == str(ROOT / '.venv_camera/bin/python'), command
result = {'scope': 'camera + RGB-D synchronizer only; ROS domain86; no navigation/base nodes',
          'installed_launch': str(source), 'camera_command': command, 'topics': {}}
owned, logs = [], []
rclpy.init()
node = rclpy.create_node('camera_runtime_probe')
subs = []

def receive(key, msg):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
    data = result['topics'].setdefault(key, {'count': 0, 'backwards': 0})
    if data['count'] and stamp <= data['last_stamp']:
        data['backwards'] += 1
    data.setdefault('first_stamp', stamp)
    data.update(count=data['count'] + 1, last_stamp=stamp,
                age_s=time.time() - stamp, frame=msg.header.frame_id)
    if isinstance(msg, Image):
        data.update(width=msg.width, height=msg.height, encoding=msg.encoding)
    elif isinstance(msg, CameraInfo):
        data.update(width=msg.width, height=msg.height, fx=msg.k[0], fy=msg.k[4])

for key, topic, kind in [
    ('rgb', '/camera/color/image_raw', Image),
    ('depth', '/camera/aligned_depth_to_color/image_raw', Image),
    ('camera_info', '/camera/color/camera_info', CameraInfo),
    ('rgbd', '/rtabmap/rgbd_image', RGBDImage),
]:
    subs.append(node.create_subscription(kind, topic, lambda msg, key=key: receive(key, msg), 10))
try:
    for name, cmd in [
        ('camera', command),
        ('rgbd_sync', ['/opt/ros/jazzy/lib/rtabmap_sync/rgbd_sync', '--ros-args',
                       '-r', '__ns:=/rtabmap', '--params-file',
                       str(ROOT / 'application/config/rtabmap_b.yaml'),
                       '-r', 'rgb/image:=/camera/color/image_raw',
                       '-r', 'depth/image:=/camera/aligned_depth_to_color/image_raw',
                       '-r', 'rgb/camera_info:=/camera/color/camera_info']),
    ]:
        stream = (OUT / (name + '.log')).open('w')
        logs.append(stream)
        owned.append(subprocess.Popen(cmd, cwd=OUT, stdout=stream, stderr=subprocess.STDOUT,
                                      start_new_session=True))
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        assert all(p.poll() is None for p in owned), 'Camera/synchronizer exited early'
        rclpy.spin_once(node, timeout_sec=0.1)
    for key in ('rgb', 'depth', 'camera_info', 'rgbd'):
        item = result['topics'].get(key, {})
        assert item.get('count', 0) >= 30, (key, item)
        assert item['backwards'] == 0 and abs(item['age_s']) < 2, (key, item)
        item['hz'] = (item['count'] - 1) / (item['last_stamp'] - item['first_stamp'])
    result['passed'] = True
except Exception as exc:
    result.update(passed=False, error=repr(exc))
finally:
    for process in owned:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    for process in owned:
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)
    result['exit_codes'] = [p.returncode for p in owned]
    if result['exit_codes'] != [0, 0]:
        result['passed'] = False
    for stream in logs:
        stream.close()
    node.destroy_node()
    rclpy.shutdown()
    (OUT / 'verification.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(result, ensure_ascii=False, indent=2))
raise SystemExit(0 if result.get('passed') else 1)
