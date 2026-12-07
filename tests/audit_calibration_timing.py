"""Read saved source clocks and LIO motion; quantify static timing sensitivity."""
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import estimate_camera_extrinsic as calibration

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_joint_audit'
INPUT = OUTPUT / 'input'
START_NS = 1793620672000000000
report = dict(status='TIMING_DIAGNOSTIC; no clock corrections applied', clock={})

for name in ['rgb', 'depth']:
    with (INPUT / (name + '.csv')).open() as file:
        rows = list(csv.DictReader(file))
    device = np.array([int(r['device_us']) for r in rows], dtype=np.int64)
    global_time = np.array([int(r['global_us']) for r in rows], dtype=np.int64)
    x = (device - device[0]) * 1e-6
    y = (global_time - global_time[0]) * 1e-6
    line = np.polyfit(x, y, 1)
    residual = (y - np.polyval(line, x)) * 1000
    receive_delay = np.array([int(r['receive_ns']) // 1000 - int(r['global_us']) for r in rows]) * .001
    sdk_delay = np.array([int(r['sdk_system_us']) - int(r['global_us']) for r in rows]) * .001
    clock_offset = global_time - device
    report['clock'][name] = dict(frames=len(rows),
        fitted_global_per_device_slope_ppm=float((line[0] - 1) * 1e6),
        affine_residual_p0_p50_p100_ms=np.percentile(residual, [0, 50, 100]).tolist(),
        global_minus_device_change_ms=float((clock_offset[-1] - clock_offset[0]) * .001),
        callback_minus_global_p0_p50_p95_p100_ms=np.percentile(receive_delay, [0, 50, 95, 100]).tolist(),
        sdk_system_minus_global_p0_p50_p95_p100_ms=np.percentile(sdk_delay, [0, 50, 95, 100]).tolist(),
        exposure_sdk_unique=np.unique([int(r['exposure_sdk']) for r in rows]).tolist())

with (INPUT / 'imu.csv').open() as file:
    imu = [r for r in csv.DictReader(file) if r['mapping_valid'] == '1']
device = np.array([int(r['extended_ms']) for r in imu], dtype=np.int64)
mapped = np.array([int(r['mapped_utc_ns']) for r in imu], dtype=np.int64)
x = (device - device[0]) * .001
y = (mapped - mapped[0]) * 1e-9
line = np.polyfit(x, y, 1)
residual = (y - np.polyval(line, x)) * 1000
report['clock']['imu'] = dict(valid_samples=len(imu),
    fitted_global_per_device_slope_ppm=float((line[0] - 1) * 1e6),
    affine_residual_p0_p50_p100_ms=np.percentile(residual, [0, 50, 100]).tolist(),
    stated_mapping_error_p0_p50_p95_p100_ms=np.percentile([int(r['mapping_error_est_ns']) * 1e-6 for r in imu], [0, 50, 95, 100]).tolist(),
    receive_minus_mapped_p0_p50_p95_p100_ms=np.percentile([(int(r['host_rx_utc_ns']) - int(r['mapped_utc_ns'])) * 1e-6 for r in imu], [0, 50, 95, 100]).tolist(),
    physical_limit='mapping uses packet receipt lower envelope; constant firmware/acquisition delay is not measured')
with (INPUT / 'imu_clock.csv').open() as file:
    probes = list(csv.DictReader(file))
report['clock']['imu_probes'] = dict(count=len(probes), accepted=sum(int(r['accepted']) for r in probes),
    rtt_p0_p50_p95_p100_ms=np.percentile([int(r['rtt_ns']) * 1e-6 for r in probes], [0, 50, 95, 100]).tolist())
sync = [json.loads(line) for line in (INPUT / 'sync.jsonl').read_text().splitlines()]
recorded = [r for r in sync if START_NS <= r['time_ns'] <= START_NS + int(192e9)]
report['clock']['recorded_sync'] = dict(samples=len(recorded),
    lidar_states={state: sum(r['lidar']['state'] == state for r in recorded) for state in set(r['lidar']['state'] for r in recorded)},
    lidar_reported_master_offset_p0_p50_p100_ms=np.percentile([r['lidar']['master_offset_ns'] * 1e-6 for r in recorded], [0, 50, 100]).tolist(),
    phc_reported_offset_p0_p50_p100_ms=np.percentile([r['phc']['offset_ns'] * 1e-6 for r in recorded], [0, 50, 100]).tolist())

with (PROJECT / 'tests/output/lio_full192s_reliable/trajectory.csv').open() as file:
    poses = list(csv.DictReader(file))
times = (np.array([int(r['utc_ns']) for r in poses]) - START_NS) * 1e-9
positions = np.array([[float(r[k]) for k in ['x_m', 'y_m', 'z_m']] for r in poses])
rotations = Rotation.from_quat([[float(r[k]) for k in ['qx', 'qy', 'qz', 'qw']] for r in poses])
slerp = Slerp(times, rotations)
report['lio'] = dict(first_second=float(times[0]), last_second=float(times[-1]), windows=[], timing_sensitivity=[])
speed = np.linalg.norm(np.diff(positions, axis=0), axis=1) / np.diff(times)
angular_speed = (rotations[:-1].inv() * rotations[1:]).magnitude() / np.diff(times)
low_motion = (speed < .03) & (angular_speed < .02)
edges = np.where(np.diff(np.r_[False, low_motion, False]))[0]
report['lio']['low_motion_selection'] = dict(max_speed_m_s=.03, max_angular_speed_rad_s=.02,
    minimum_duration_s=1.5, intervals_s=[[float(times[a]), float(times[b])] for a, b in zip(edges[::2], edges[1::2]) if times[b] - times[a] > 1.5])
for name, begin, end in [('initial_supported', 2.7, 6.5), ('final', 179., 191.)]:
    selected = (times >= begin) & (times <= end)
    p = positions[selected]
    r = rotations[selected]
    report['lio']['windows'].append(dict(name=name, begin_s=begin, end_s=end,
        position_axis_range_m=np.ptp(p, axis=0).tolist(),
        displacement_from_first_max_m=float(np.linalg.norm(p - p[0], axis=1).max()),
        orientation_from_first_max_deg=float(np.rad2deg((r[0].inv() * r).magnitude()).max())))

selection = json.loads((INPUT / 'selection.json').read_text())
rl = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
tl = np.array([.10011, 0, .09874])
for entry in selection:
    second = entry['second']
    # No LIO trajectory exists before initialization, so do not extrapolate it.
    if second < times[0] + .2:
        continue
    raw = np.fromfile(INPUT / 'decoded' / entry['scan']['path'], dtype=calibration.POINT_DTYPE)
    point = np.column_stack((raw['x'], raw['y'], raw['z'])) @ rl.T + tl
    selected = (point[:, 0] > .3) & (np.linalg.norm(point, axis=1) < 8.)
    point = point[selected]
    point_times = raw['timestamp'][selected] - START_NS * 1e-9
    point_positions = np.column_stack([np.interp(point_times, times, positions[:, axis]) for axis in range(3)])
    world_point = slerp(point_times).apply(point) + point_positions
    camera_time = (int(entry['depth']['global_us']) * 1000 - START_NS) * 1e-9
    shifts = []
    for delta in [-.2, -.1, 0., .1, .2]:
        p = np.array([np.interp(camera_time + delta, times, positions[:, axis]) for axis in range(3)])
        at_camera = slerp(camera_time + delta).inv().apply(world_point - p)
        distance = np.linalg.norm(at_camera - point, axis=1)
        shifts.append(dict(camera_offset_s=delta, raw_to_camera_time_displacement_p50_p99_max_m=np.percentile(distance, [50, 99, 100]).tolist()))
    report['lio']['timing_sensitivity'].append(dict(second=second, camera_second=camera_time,
        scan_start_second=float(point_times.min()), scan_end_second=float(point_times.max()),
        point_count=len(point), offsets=shifts))
report['limitations'] = ['LIO uses nominal lidar/IMU extrinsics and the recorded clocks; it is an estimated trajectory, not independent motion truth',
                        'initial 1/2 s have no LIO pose and are excluded from pose-based sensitivity',
                        'timestamp smoothness and PTP reported offsets do not establish exposure-to-firing alignment',
                        'static timing sensitivity cannot identify a delay; no offset is selected or corrected']
(OUTPUT / 'timing_diagnostics.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
