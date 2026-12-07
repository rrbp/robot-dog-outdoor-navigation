"""Three independent 1x RGB-D heldout localization clips; no FAST, scans or motion."""
from pathlib import Path
import hashlib
import json
import os
import signal
import sqlite3
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterEvent
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from rtabmap_msgs.msg import Info, RGBDImage
from dog_nav_interfaces.msg import LocalizationStatus
from std_msgs.msg import String

ROOT = Path('/home/zhaolab/outdoor_navigation')
INPUT = ROOT / 'tests/output/heldout_localization'
OUTPUT = INPUT / 'ungated_proximity'
BAG = ROOT / 'tests/output/lite3_480s_input/bag/bag_0.db3'
SHARED = ROOT / 'tests/output/terrain_sampling/shared'
DOMAIN = 87
DRAIN_SECONDS = 5
PARAMETERS = ['Mem/IncrementalMemory', 'Mem/LocalizationReadOnly', 'Mem/InitWMWithAllNodes', 'Mem/BadSignaturesIgnored',
              'Mem/LocalizationDataSaved', 'RGBD/StartAtOrigin', 'RGBD/ProximityBySpace',
              'RGBD/OptimizeFromGraphEnd', 'Reg/Strategy', 'subscribe_scan_cloud', 'Rtabmap/DetectionRate']

os.environ.update(ROS_DOMAIN_ID=str(DOMAIN), ROS_LOCALHOST_ONLY='1')
OUTPUT.mkdir(exist_ok=True)
windows = json.loads((INPUT / 'windows.json').read_text())
meta = yaml.safe_load((INPUT / 'map_meta_test.yaml').read_text())
protected = [path for path in INPUT.rglob('*') if path.is_file() and OUTPUT not in path.parents]
evidence_before = {str(path.relative_to(INPUT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in protected}
formal_meta_path = ROOT / 'tests/output/terrain_sampling/grid_coarse/navigation/map_meta.yaml'
formal_meta = yaml.safe_load(formal_meta_path.read_text())
db = Path(meta['source_database'])
with db.open('rb') as stream:
    before = hashlib.file_digest(stream, 'sha256').hexdigest()
raw_odom = np.asarray(json.loads((SHARED / 'odometry.json').read_text()))
raw_times = raw_odom[:, 0] - raw_odom[0, 0]
slerp = Slerp(raw_times, Rotation.from_quat(raw_odom[:, 4:8]))
bag = sqlite3.connect('file:' + str(BAG) + '?mode=ro', uri=True)
topics = dict(bag.execute('SELECT name,id FROM topics'))
rclpy.init()
results = []

for window in windows:
    folder = OUTPUT / f"offset_{window['offset_s']}"
    folder.mkdir(exist_ok=True)
    start_ns = window['start_ns']
    end_ns = start_ns + window['duration_s'] * 10**9
    selected = {row['bag_message_id'] for row in window['rgb']}
    selected_stamps = {row['rgb_stamp_ns'] for row in window['rgb']}
    events = []
    names = ['/camera/color/image_raw', '/camera/aligned_depth_to_color/image_raw', '/camera/color/camera_info']
    for topic in names:
        msg_type = CameraInfo if topic.endswith('camera_info') else Image
        for message_id, data in bag.execute(
                'SELECT id,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<? ORDER BY timestamp',
                (topics[topic], start_ns, end_ns)):
            if topic == names[0] and message_id not in selected:
                continue
            msg = deserialize_message(data, msg_type)
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if topic == names[2] and stamp not in selected_stamps:
                continue
            events.append((stamp, topic, msg, message_id))

    # Saved LIO poses, not optimized map poses, supply the query motion. The full
    # SE(3) rebase makes every clip start at an unrelated identity odom origin.
    t0 = start_ns / 1e9 - raw_odom[0, 0]
    origin_rotation = slerp(t0)
    origin_translation = np.array([np.interp(t0, raw_times, raw_odom[:, j]) for j in [1, 2, 3]])
    odom_stamps = [start_ns] + [round(row[0] * 1e9) for row in raw_odom if start_ns < round(row[0] * 1e9) < end_ns]
    for stamp in odom_stamps:
        relative_t = stamp / 1e9 - raw_odom[0, 0]
        p = np.array([np.interp(relative_t, raw_times, raw_odom[:, j]) for j in [1, 2, 3]])
        query_p = origin_rotation.inv().apply(p - origin_translation)
        query_q = (origin_rotation.inv() * slerp(relative_t)).as_quat()
        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=stamp).to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = query_p.tolist()
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = query_q.tolist()
        events.append((stamp, '/lio/odom', msg, None))
    events.sort(key=lambda event: (event[0], 0 if event[1] == '/lio/odom' else 1))
    (folder / 'rebase.json').write_text(json.dumps({'start_ns': start_ns,
        'old_odom_from_query_odom_translation': origin_translation.tolist(),
        'old_odom_from_query_odom_quaternion': origin_rotation.as_quat().tolist(),
        'pose_source': str(SHARED / 'odometry.json'),
        'odom_json_has_pose_only': True, 'twist_and_covariance_not_measured_by_this_test': True,
        'no_global_reference_pose_sent_to_algorithm': True}, indent=2))

    node = rclpy.create_node('heldout_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    clock_publisher = node.create_publisher(Clock, '/clock', 10)
    publishers = {name: node.create_publisher(CameraInfo if name == names[2] else Image, name, 30) for name in names}
    publishers['/lio/odom'] = node.create_publisher(Odometry, '/lio/odom', 30)
    broadcaster = TransformBroadcaster(node)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    rows = {key: [] for key in ['info', 'native_pose', 'pose', 'status', 'state', 'tf', 'rgbd_input', 'odom_relay', 'map', 'parameter_events']}
    source_log = (folder / 'published.jsonl').open('w', buffering=1)
    receive_log = (folder / 'received.jsonl').open('w', buffering=1)
    subscriptions = []

    def record(topic, msg):
        row = {'topic': topic, 'wall_ns': time.time_ns(), 'monotonic_ns': time.monotonic_ns(),
               'clock_ns': node.get_clock().now().nanoseconds}
        if topic == 'info':
            row.update(stamp_ns=Time.from_msg(msg.header.stamp).nanoseconds, ref_id=msg.ref_id,
                       loop_closure_id=msg.loop_closure_id, proximity_detection_id=msg.proximity_detection_id,
                       stats=dict(zip(msg.stats_keys, msg.stats_values)))
        elif topic == 'state':
            row['data'] = json.loads(msg.data)
        elif topic == 'rgbd_input':
            row.update(stamp_ns=Time.from_msg(msg.header.stamp).nanoseconds,
                       rgb_stamp_ns=Time.from_msg(msg.rgb.header.stamp).nanoseconds,
                       depth_stamp_ns=Time.from_msg(msg.depth.header.stamp).nanoseconds)
        elif topic == 'map':
            row.update(frame=msg.header.frame_id, width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution)
        elif topic == 'parameter_events':
            parameters_changed = [value for value in list(msg.new_parameters) + list(msg.changed_parameters)
                                  if value.name == 'RGBD/ProximityBySpace']
            if msg.node != '/rtabmap/rtabmap' or not parameters_changed:
                return
            row['parameters'] = [message_to_ordereddict(value) for value in parameters_changed]
        elif topic == 'tf':
            row['transforms'] = [message_to_ordereddict(t) for t in msg.transforms if t.header.frame_id == 'map' and t.child_frame_id == 'odom']
            if not row['transforms']:
                return
        else:
            row['message'] = message_to_ordereddict(msg)
            stamp = msg.stamp if topic == 'status' else msg.header.stamp
            row['stamp_ns'] = Time.from_msg(stamp).nanoseconds
            if topic in ['native_pose', 'pose'] and buffer.can_transform('map', 'base_link', Time.from_msg(stamp)):
                row['tf_map_from_base_at_source'] = message_to_ordereddict(buffer.lookup_transform('map', 'base_link', Time.from_msg(stamp)))
            if topic == 'status' and rows['odom_relay']:
                odom_time = Time(nanoseconds=rows['odom_relay'][-1]['stamp_ns'])
                if buffer.can_transform('map', 'base_link', odom_time):
                    row['tf_at_current_odom_stamp_ns'] = odom_time.nanoseconds
                    row['tf_map_from_odom'] = message_to_ordereddict(buffer.lookup_transform('map', 'odom', odom_time))
                    row['tf_odom_from_base'] = message_to_ordereddict(buffer.lookup_transform('odom', 'base_link', odom_time))
                    row['tf_map_from_base'] = message_to_ordereddict(buffer.lookup_transform('map', 'base_link', odom_time))
        rows[topic].append(row)
        receive_log.write(json.dumps(row) + '\n')

    for key, name, msg_type in [('info', '/rtabmap/info', Info), ('native_pose', '/rtabmap/localization_pose', PoseWithCovarianceStamped),
                               ('pose', '/localization/pose', PoseWithCovarianceStamped), ('status', '/localization/status', LocalizationStatus),
                               ('tf', '/tf', TFMessage), ('rgbd_input', '/rtabmap/rgbd_image', RGBDImage), ('odom_relay', '/odom', Odometry)]:
        subscriptions.append(node.create_subscription(msg_type, name, lambda msg, key=key: record(key, msg), 100))
    for key, name, msg_type in [('state', '/localization/state', String), ('map', '/map', OccupancyGrid)]:
        subscriptions.append(node.create_subscription(msg_type, name, lambda msg, key=key: record(key, msg),
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    subscriptions.append(node.create_subscription(ParameterEvent, '/parameter_events',
                         lambda msg: record('parameter_events', msg), 1000))
    parameters = node.create_client(GetParameters, '/rtabmap/rtabmap/get_parameters')
    launch_log = (folder / 'launch.log').open('w')
    launch_start = time.monotonic_ns()
    process = subprocess.Popen(['ros2', 'launch', 'outdoor_navigation', 'saved_map_localization.launch.py',
        'workspace:=' + str(ROOT), 'map_meta:=' + str(INPUT / 'map_meta_test.yaml'), 'use_sim_time:=true', 'lio:=false'],
        cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
    clock = Clock()
    clock.clock = Time(nanoseconds=start_ns).to_msg()
    try:
        # Wait only for the native service needed to record parameters.
        # No map-lifecycle/subscriber-count validation or startup deadline.
        clock_publisher.publish(clock)
        parameters.wait_for_service()
        future = parameters.call_async(GetParameters.Request(names=PARAMETERS))
        rclpy.spin_until_future_complete(node, future)
        ready_ns = time.monotonic_ns()
        (folder / 'parameters.json').write_text(json.dumps(dict(zip(PARAMETERS, [message_to_ordereddict(value) for value in future.result().values])), indent=2))
        play_start = time.monotonic_ns()
        event_index = 0
        print('Playing offset', window['offset_s'], 'heldout RGB', len(selected), flush=True)
        while time.monotonic_ns() - play_start < (window['duration_s'] + DRAIN_SECONDS) * 10**9:
            source_now = start_ns + time.monotonic_ns() - play_start
            clock.clock = Time(nanoseconds=source_now).to_msg()
            clock_publisher.publish(clock)
            while event_index < len(events) and events[event_index][0] <= source_now:
                stamp, topic, msg, message_id = events[event_index]
                before_publish = time.time_ns()
                before_publish_monotonic = time.monotonic_ns()
                if topic == '/lio/odom':
                    transform = TransformStamped()
                    transform.header, transform.child_frame_id = msg.header, msg.child_frame_id
                    p, q = msg.pose.pose.position, msg.pose.pose.orientation
                    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = p.x, p.y, p.z
                    transform.transform.rotation = q
                    broadcaster.sendTransform(transform)
                publishers[topic].publish(msg)
                source_row = {'topic': topic, 'stamp_ns': stamp, 'bag_message_id': message_id,
                    'wall_ns': before_publish, 'published_wall_ns': time.time_ns(),
                    'monotonic_ns': before_publish_monotonic, 'published_monotonic_ns': time.monotonic_ns(),
                    'source_lateness_s': (source_now - stamp) / 1e9}
                if topic == '/lio/odom':
                    source_row['message'] = message_to_ordereddict(msg)
                source_log.write(json.dumps(source_row) + '\n')
                event_index += 1
            rclpy.spin_once(node, timeout_sec=0.005)
        # Observe the final native search setting; never change it in this test.
        after_parameters = parameters.call_async(GetParameters.Request(names=PARAMETERS))
        rclpy.spin_until_future_complete(node, after_parameters)
        (folder / 'parameters_after.json').write_text(json.dumps(dict(zip(PARAMETERS,
            [message_to_ordereddict(value) for value in after_parameters.result().values])), indent=2))
        accepted = [row for row in rows['info'] if row['loop_closure_id'] > 0]
        ok = [row for row in rows['status'] if row['message']['state'] == 'OK']
        result = {'offset_s': window['offset_s'], 'duration_s': window['duration_s'], 'heldout_rgb_count': len(selected),
                  'cold_launch_to_ready_s': (ready_ns - launch_start) / 1e9,
                  'ready_definition': 'Native RTAB parameter response only; no lifecycle/subscriber-count gate.',
                  'play_start_monotonic_ns': play_start, 'events_published': event_index,
                  'counts': {key: len(value) for key, value in rows.items()},
                  'accepted_visual_count': len(accepted), 'accepted_proximity_count': sum(row['proximity_detection_id'] > 0 for row in rows['info']),
                  'first_visual': accepted[:1], 'first_adapter_ok': ok[:1]}
        (folder / 'summary.json').write_text(json.dumps(result, indent=2))
        results.append(result)
        print(json.dumps({key: value for key, value in result.items() if key not in ['first_visual', 'first_adapter_ok']}), flush=True)
    finally:
        # Stop only this launch's process group. No shared daemon/service is touched.
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=30)
        launch_log.close()
        source_log.close()
        receive_log.close()
        node.destroy_node()
        del events, rows, listener, buffer, subscriptions

bag.close()
rclpy.shutdown()
with db.open('rb') as stream:
    after = hashlib.file_digest(stream, 'sha256').hexdigest()
evidence_after = {str(path.relative_to(INPUT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in protected}
(OUTPUT / 'run_audit.json').write_text(json.dumps({'domain': DOMAIN, 'localhost_only': True,
    'database_sha256_before': before, 'database_sha256_after': after, 'database_unchanged': before == after,
    'map_version': meta['map_version'], 'test_overrides': {'Reg/Strategy': '0', 'subscribe_scan_cloud': False},
    'formal_profile_sha256': formal_meta['rtabmap_config_sha256'],
    'test_profile_sha256': meta['rtabmap_config_sha256'],
    'shared_input_directory': str(INPUT), 'output_directory': str(OUTPUT),
    'baseline_evidence_sha256_before': evidence_before, 'baseline_evidence_sha256_after': evidence_after,
    'baseline_evidence_unchanged': evidence_before == evidence_after,
    'proximity_policy': 'Native starts false; only loop_closure_id > 0 triggers async set true followed by async native update_parameters. Pose/odom remain ungated.',
    'cold_start_comparison_limit': 'This run waits only for the native parameter service; baseline also checked file hashes and map lifecycle.',
    'independent_cold_starts': 3, 'query_odom_rebased_full_se3': True,
    'input_rate': 1.0, 'drain_clock_continues_without_odom': DRAIN_SECONDS,
    'source_is_heldout_same_recording_rgb_not_cross_session': True, 'no_fast_or_scan_or_motion': True,
    'formal_reg2_not_validated': True, 'results': results}, indent=2))
