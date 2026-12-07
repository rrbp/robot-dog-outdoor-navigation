"""Convert the saved benchmark CSV/PCAP capture to ROS 2; never open sensor devices."""
import csv
import hashlib
import json
import os
import shutil
import subprocess
from array import array
from itertools import groupby, pairwise
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3
from PIL import Image as PilImage
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
from std_msgs.msg import Header

# Each dataset uses one stable output; environment values select saved recordings.
PROJECT = Path('/home/zhaolab/outdoor_navigation')
DATASET = Path(os.environ.get('DATASET', '/home/zhaolab/Data/benchmark_data/20261102_195714_927669_outdoor_walk01'))
RUN_NAME = os.environ.get('RUN_NAME', 'outdoor_walk01_full_new')
START_UTC_NS = int(os.environ.get('START_UTC_NS', '1793620671000000000'))
DURATION_SECONDS = float(os.environ.get('DURATION_SECONDS', '194'))
IMAGE_STRIDE = 1  # CSV order is authoritative; 1 retains every recorded image.
DEPTH_POINT_STRIDE = 4
CAMERA_IMU_RECEIVE_TIME = {
    'rgb': 'receive_monotonic_ns',
    'depth': 'receive_monotonic_ns',
    'imu': 'host_rx_mono_ns',
}
DECODE_PCAP = os.environ.get('DECODE_PCAP', 'true') == 'true'
DECODE_ONLY = os.environ.get('DECODE_ONLY', 'false') == 'true'
TIMING_FILES = {stream: os.environ.get(stream.upper() + '_TIMING_CSV', '')
                for stream in ['rgb', 'depth', 'imu']}
LIDAR_TIMING_CSV = os.environ.get('LIDAR_TIMING_CSV', '')

END_UTC_NS = START_UTC_NS + int(DURATION_SECONDS * 1e9)
OUTPUT = PROJECT / 'tests/output' / RUN_NAME
SCANS = OUTPUT / 'decoded'
SDK = PROJECT / 'third_party/hesai_sdk'
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])


def imu_timestamps(rows, corrected_ns=None):
    """Keep stored acquisition times; map legacy blank rows from device-clock anchors."""
    if corrected_ns is not None:
        return corrected_ns, []

    stamps = [int(row['mapped_utc_ns']) if row['mapped_utc_ns'] else None for row in rows]
    reconstructed = []
    for session, group in groupby(range(len(rows)), key=lambda index: rows[index]['session']):
        indices = list(group)
        anchors = [index for index in indices if stamps[index] is not None]
        if len(anchors) == len(indices):
            continue
        if not anchors:
            raise ValueError(f'IMU session {session} has no stored acquisition time anchors; '
                             'provide an audited IMU_TIMING_CSV')
        ticks = {index: int(rows[index]['extended_ms']) for index in indices}
        for left, right in pairwise([indices[0] - 1, *anchors, indices[-1] + 1]):
            if right == left + 1:
                continue
            # Use interpolation only between distinct device ticks. At edges (or
            # equal ticks), use the nominal ms period from the nearest stored anchor.
            anchor = right if left < indices[0] else left
            tick_delta = ticks[right] - ticks[left] if left in ticks and right in ticks else 0
            numerator = stamps[right] - stamps[left] if tick_delta else 1_000_000
            denominator = tick_delta or 1
            for index in range(left + 1, right):
                stamps[index] = stamps[anchor] + round(
                    (ticks[index] - ticks[anchor]) * numerator / denominator)
            reconstructed.append(dict(session=session, first_row_index=left + 1, row_count=right - left - 1,
                                      method='affine_between_anchors' if tick_delta else 'nominal_device_period',
                                      anchor_row_index=anchor, second_anchor_row_index=right if tick_delta else None,
                                      ns_per_device_ms=numerator / denominator))
    return stamps, reconstructed


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    pcaps = sorted((DATASET / 'lidar').glob('packets.pcap*'),
                   key=lambda path: int(path.name.removeprefix('packets.pcap') or '0'))
    if DECODE_PCAP:
        pcap = pcaps[0]
        if len(pcaps) > 1:
            pcap = OUTPUT / 'merged.pcap'
            # tcpdump rotation preserves packet records. One SDK instance must
            # retain its azimuth/frame state across file boundaries.
            with pcap.open('wb') as merged:
                for index, part in enumerate(pcaps):
                    with part.open('rb') as source:
                        header = source.read(24)
                        if index == 0:
                            merged.write(header)
                        shutil.copyfileobj(source, merged)
        subprocess.run([str(SDK / 'build/outdoor_decode'), str(pcap),
                        str(DATASET / 'calibration/lidar_angles.csv'),
                        str(SDK / 'correction/firetime_correction/JT128_Firetime Correction File.csv'),
                        str(SCANS), str(END_UTC_NS)], check=True)
        if len(pcaps) > 1:
            pcap.unlink()
    if DECODE_ONLY:
        return

    calibration = json.loads((DATASET / 'calibration/camera.json').read_text())
    color = calibration['rgb']['intrinsic']
    depth = calibration['depth']['intrinsic']
    width, height = color['width'], color['height']
    k = np.array([[color['fx'], 0, color['cx']], [0, color['fy'], color['cy']], [0, 0, 1]])
    distortion = [calibration['rgb']['distortion'][x] for x in ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6']]
    map_x, map_y = cv2.initUndistortRectifyMap(k, np.array(distortion), np.eye(3), k,
                                             (width, height), cv2.CV_32FC1)
    rotation = np.array(calibration['depth_to_rgb']['rotation']).reshape(3, 3)
    translation = np.array(calibration['depth_to_rgb']['translation_mm']) * .001
    v_depth, u_depth = np.indices((depth['height'], depth['width']))
    depth_rays = np.stack(((u_depth - depth['cx']) / depth['fx'],
                           (v_depth - depth['cy']) / depth['fy'], np.ones_like(u_depth)), axis=-1)

    # Merge streams by acquisition time; enumerate each complete CSV in stored order.
    events = []
    invalid_imu = []
    imu_timing = {}
    timing_provenance = {}
    with (DATASET / 'imu.csv').open() as handle:
        imu_rows = list(csv.DictReader(handle))
    # Camera and IMU are captured on the same host monotonic clock. Use one
    # epoch offset for replay; do not copy host wall-clock steps into scheduling.
    first_imu = imu_rows[0]
    receive_epoch_offset_ns = int(first_imu['host_rx_utc_ns']) - int(first_imu['host_rx_mono_ns'])
    for stream in ['rgb', 'depth', 'imu']:
        timing_path = TIMING_FILES[stream]
        if timing_path:
            with Path(timing_path).open() as handle:
                corrected_ns = [int(row['timestamp_ns']) for row in csv.DictReader(handle)]
            timing_provenance[stream] = dict(path=timing_path,
                sha256=hashlib.sha256(Path(timing_path).read_bytes()).hexdigest())
        if stream == 'imu':
            rows = imu_rows
            stamps, blocks = imu_timestamps(rows, corrected_ns if timing_path else None)
            invalid_imu = [int(row['seq']) for row in rows if row['mapping_valid'] != '1']
            delta = np.diff(stamps)
            imu_timing = dict(source_rows=len(rows),
                              blank_stored_times=sum(not row['mapped_utc_ns'] for row in rows),
                              reconstructed_rows=sum(block['row_count'] for block in blocks),
                              reconstruction_blocks=blocks,
                              equal_steps_in_source_order=int((delta == 0).sum()),
                              backward_steps_in_source_order=int((delta < 0).sum()))
        else:
            with (DATASET / f'{stream}.csv').open() as handle:
                rows = list(csv.DictReader(handle))
            stamps = corrected_ns if timing_path else [int(row['global_us']) * 1000 for row in rows]
        for index, row in enumerate(rows):
            if stream != 'imu' and index % IMAGE_STRIDE != 0:
                continue
            stamp = stamps[index]
            if START_UTC_NS <= stamp < END_UTC_NS:
                dispatch_ns = int(row[CAMERA_IMU_RECEIVE_TIME[stream]]) + receive_epoch_offset_ns
                events.append((dispatch_ns, stamp, stream, row))
    with (SCANS / 'scans.csv').open() as handle:
        scan_rows = list(csv.DictReader(handle))
    scan_index = SCANS / 'scans.csv'
    if LIDAR_TIMING_CSV:
        with Path(LIDAR_TIMING_CSV).open() as handle:
            segments = list(csv.DictReader(handle))
        packet_starts = np.array([int(row['row_index_start']) for row in segments])
        packet_offsets = np.array([int(row['offset_ns']) for row in segments])
        timing_provenance['lidar'] = dict(path=LIDAR_TIMING_CSV,
            sha256=hashlib.sha256(Path(LIDAR_TIMING_CSV).read_bytes()).hexdigest(),
            point_order='Audited unfiltered SDK packet/block/channel order, 256 points per recorded packet')
        first_packet = 0
        for row in scan_rows:
            row['source_start_utc_ns'], row['source_end_utc_ns'] = row['start_utc_ns'], row['end_utc_ns']
            row['first_packet_index'] = first_packet
            packet_ids = first_packet + np.arange(int(row['point_count']) // 256)
            offsets = np.repeat(packet_offsets[np.searchsorted(packet_starts, packet_ids, side='right') - 1], 256)
            points = np.fromfile(SCANS / row['path'], dtype=POINT_DTYPE)
            corrected_seconds = points['timestamp'] + offsets * 1e-9
            row['start_utc_ns'] = int(np.rint(corrected_seconds.min() * 1e9))
            row['end_utc_ns'] = int(np.rint(corrected_seconds.max() * 1e9))
            first_packet += len(packet_ids)
        scan_index = OUTPUT / 'corrected_scans.csv'
        with scan_index.open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(scan_rows[0]))
            writer.writeheader()
            writer.writerows(scan_rows)
    for row in scan_rows:
        stamp = int(row['start_utc_ns'])
        scan_end_ns = int(row['end_utc_ns'])
        if START_UTC_NS <= stamp and scan_end_ns < END_UTC_NS:
            events.append((scan_end_ns, stamp, 'lidar', row))
    # Stable ties retain CSV order within each stream.
    events.sort(key=lambda event: event[0])

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(OUTPUT / 'bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    topics = {
        '/sensors/lidar/points': 'sensor_msgs/msg/PointCloud2',
        '/sensors/imu/data': 'sensor_msgs/msg/Imu',
        '/camera/color/image_raw': 'sensor_msgs/msg/Image',
        '/camera/aligned_depth_to_color/image_raw': 'sensor_msgs/msg/Image',
        '/camera/color/camera_info': 'sensor_msgs/msg/CameraInfo',
        '/camera/depth/points': 'sensor_msgs/msg/PointCloud2',
    }
    for topic_id, (name, message_type) in enumerate(topics.items(), start=1):
        writer.create_topic(rosbag2_py.TopicMetadata(id=topic_id, name=name, type=message_type, serialization_format='cdr'))
    lidar_fields = [PointField(name=name, offset=offset, datatype=data_type, count=1)
                    for name, offset, data_type in [('x', 0, 7), ('y', 4, 7), ('z', 8, 7),
                                                   ('intensity', 12, 7), ('timestamp', 16, 8), ('ring', 24, 4)]]
    xyz_fields = [PointField(name=name, offset=i * 4, datatype=7, count=1) for i, name in enumerate(['x', 'y', 'z'])]
    counts = {name: 0 for name in topics}
    for event_index, (dispatch_ns, stamp, stream, row) in enumerate(events):
        frame = 'base_link' if stream == 'imu' else 'lidar' if stream == 'lidar' else 'camera_color_optical_frame'
        header = Header(stamp=Time(sec=stamp // 10**9, nanosec=stamp % 10**9), frame_id=frame)
        if stream == 'imu':
            # Raw body gyro is rad/s (see calibration_audit.md); attitude has no
            # measured global heading/covariance and is deliberately not asserted.
            msg = Imu(header=header,
                      angular_velocity=Vector3(**{axis: float(row[f'g{axis}_raw']) for axis in 'xyz'}),
                      linear_acceleration=Vector3(**{axis: float(row[f'a{axis}_raw']) for axis in 'xyz'}))
            msg.orientation_covariance[0] = -1.0
            messages = [('/sensors/imu/data', msg)]
        elif stream == 'lidar':
            points = np.fromfile(SCANS / row['path'], dtype=POINT_DTYPE)
            if LIDAR_TIMING_CSV:
                # Correct every firing time by its original packet ordinal;
                # coordinates and the retained decoded files stay unchanged.
                packet_ids = int(row['first_packet_index']) + np.arange(len(points) // 256)
                offsets = np.repeat(packet_offsets[np.searchsorted(packet_starts, packet_ids, side='right') - 1], 256)
                points['timestamp'] += offsets * 1e-9
            msg = PointCloud2(header=header, height=1, width=len(points), fields=lidar_fields,
                             is_bigendian=False, point_step=26, row_step=26 * len(points),
                             data=array('B', points.tobytes()), is_dense=True)
            messages = [('/sensors/lidar/points', msg)]
        elif stream == 'rgb':
            # The recorder used PIL on SDK RGB bytes. Rectification keeps RGB order.
            pixels = cv2.remap(np.asarray(PilImage.open(DATASET / row['path'])), map_x, map_y, cv2.INTER_LINEAR)
            msg = Image(header=header, height=height, width=width, encoding='rgb8',
                        is_bigendian=False, step=width * 3, data=array('B', pixels.tobytes()))
            info = CameraInfo(header=header, height=height, width=width, distortion_model='plumb_bob',
                              d=[0.] * 5, k=k.ravel().tolist(), r=np.eye(3).ravel().tolist(),
                              p=np.column_stack((k, np.zeros(3))).ravel().tolist())
            messages = [('/camera/color/image_raw', msg), ('/camera/color/camera_info', info)]
        else:
            depth_m = np.asarray(PilImage.open(DATASET / row['path'])) * float(row['depth_scale_mm']) * .001
            # Backproject valid depth, transform to RGB, then keep the nearest
            # surface per rectified RGB pixel. Zero remains unobserved; no filling.
            xyz = (depth_rays[depth_m > 0] * depth_m[depth_m > 0, None]) @ rotation.T + translation
            xyz = xyz[xyz[:, 2] > 0]
            u = np.rint(color['fx'] * xyz[:, 0] / xyz[:, 2] + color['cx']).astype(int)
            v = np.rint(color['fy'] * xyz[:, 1] / xyz[:, 2] + color['cy']).astype(int)
            in_image = (u >= 0) & (u < width) & (v >= 0) & (v < height)
            aligned = np.full(height * width, np.inf, dtype=np.float32)
            np.minimum.at(aligned, v[in_image] * width + u[in_image], xyz[in_image, 2])
            aligned[aligned == np.inf] = 0
            aligned = aligned.reshape(height, width)
            msg = Image(header=header, height=height, width=width, encoding='32FC1',
                        is_bigendian=False, step=width * 4, data=array('B', aligned.tobytes()))
            v, u = np.indices((height, width))
            selected = (aligned > 0) & (u % DEPTH_POINT_STRIDE == 0) & (v % DEPTH_POINT_STRIDE == 0)
            z = aligned[selected]
            points = np.column_stack(((u[selected] - color['cx']) * z / color['fx'],
                                      (v[selected] - color['cy']) * z / color['fy'], z)).astype('<f4')
            cloud = PointCloud2(header=header, height=1, width=len(points), fields=xyz_fields,
                               is_bigendian=False, point_step=12, row_step=12 * len(points),
                               data=array('B', points.tobytes()), is_dense=True)
            messages = [('/camera/aligned_depth_to_color/image_raw', msg), ('/camera/depth/points', cloud)]
        for topic, msg in messages:
            writer.write(topic, serialize_message(msg), dispatch_ns)
            counts[topic] += 1
        if (event_index + 1) % 10000 == 0:
            print(f'events={event_index + 1}/{len(events)} dispatch_seconds={(dispatch_ns - events[0][0]) / 1e9:.3f}', flush=True)
    del writer  # Close SQLite and write rosbag metadata before reporting completion.
    report = dict(dataset=str(DATASET), pcap_parts=[str(path) for path in pcaps],
                  pcap_merge='one global header, original packet records in numeric part order; one SDK decoder',
                  start_utc_ns=START_UTC_NS, end_utc_ns=END_UTC_NS,
                  first_message_utc_ns=events[0][0], last_message_utc_ns=events[-1][0],
                  bag_time_handling=dict(
                      camera_imu_receive_fields=CAMERA_IMU_RECEIVE_TIME,
                      receive_epoch_offset_ns=receive_epoch_offset_ns,
                      offset_anchor='first IMU CSV row: host_rx_utc_ns - host_rx_mono_ns',
                      lidar='scan end acquisition time, not a recorded host receive timestamp'),
                  image_stride=IMAGE_STRIDE, message_counts=counts, invalid_imu_sequences_in_source=invalid_imu,
                  skipped_imu_sequences=[], imu_timing=imu_timing, timing_sidecars=timing_provenance,
                  scan_index=str(scan_index), decoded_point_count=sum(int(row['point_count']) for row in scan_rows),
                  source_time_handling='Configured per-row audited timing sidecars, otherwise stored acquisition '
                  'timestamps; reconstruct legacy blank IMU timestamps from recorded device-clock anchors '
                  'within each session. No sensor-value interpolation.',
                  color_geometry='rectified at original K despite retained image_raw topic name',
                  depth_geometry='depth projected into rectified RGB; 32FC1 metres; no hole filling',
                  camera_external_transform='not included; separate calibration required')
    (OUTPUT / 'conversion.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
