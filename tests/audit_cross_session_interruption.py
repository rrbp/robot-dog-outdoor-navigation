"""Read baseline timing, source headers and LIO stage costs; never run ROS."""
from pathlib import Path
import json
import re
import sqlite3
import struct

import numpy as np


ROOT = Path('/home/zhaolab/outdoor_navigation')
RUN = ROOT / 'tests/output/cross_session_480map_300query'
OUTPUT = RUN / 'recovery'
BAG = ROOT / 'tests/output/lite3_300s_input/bag/bag_0.db3'
OUTPUT.mkdir(exist_ok=True)

info = json.loads((RUN / 'info.json').read_text())
odom = np.asarray(json.loads((RUN / 'odometry.json').read_text()))
info_stamps = np.asarray([row['stamp'] for row in info])
gap_index = int(np.argmax(np.diff(info_stamps)))
gap_start, gap_end = info_stamps[gap_index:gap_index + 2]
origin = odom[0, 0]
log = (RUN / 'system.log').read_text()
progress = [json.loads(line) for line in (RUN / 'probe.log').read_text().splitlines() if line.startswith('{')]
progress = [row for row in progress if row.get('last_odom_stamp') is not None]
lag_rows = [{'clock': row['clock_ns'] * 1e-9, 'source_from_lio_start': row['clock_ns'] * 1e-9 - origin,
             'last_odom_stamp': row['last_odom_stamp'], 'last_info_stamp': row['last_info_stamp'],
             'clock_minus_latest_odom_s': row['clock_ns'] * 1e-9 - row['last_odom_stamp'],
             'odom_count': row['counts'].get('lio_odom', 0), 'info_count': row['counts'].get('info', 0)}
            for row in progress]

# Serialized Header begins after the four-byte CDR encapsulation for these topics.
headers = {}
source_summary = {}
with sqlite3.connect('file:' + str(BAG) + '?mode=ro&immutable=1', uri=True) as db:
    topics = db.execute('SELECT id,name,type FROM topics ORDER BY id').fetchall()
    for topic_id, name, message_type in topics:
        samples = db.execute('SELECT timestamp,substr(data,5,8) FROM messages WHERE topic_id=? ORDER BY timestamp', (topic_id,)).fetchall()
        storage = np.asarray([row[0] for row in samples], dtype=np.int64)
        stamps = np.asarray([sec * 1000000000 + nanosec for sec, nanosec in
                             [struct.unpack('<iI', row[1]) for row in samples]], dtype=np.int64)
        headers[name] = stamps * 1e-9
        inside = (stamps >= round(gap_start * 1e9)) & (stamps <= round(gap_end * 1e9))
        window = stamps[inside]
        source_summary[name] = {'count': len(samples), 'type': message_type,
                                'header_storage_max_abs_difference_ns': int(np.abs(storage - stamps).max()),
                                'max_header_interval_s': float(np.diff(stamps).max() * 1e-9),
                                'gap_window_count': int(inside.sum()),
                                'gap_window_max_header_interval_s': float(np.diff(window).max() * 1e-9)}

window_odom = odom[(odom[:, 0] >= gap_start) & (odom[:, 0] <= gap_end), 0]
nearest = {}
for name in ['/camera/color/image_raw', '/camera/aligned_depth_to_color/image_raw']:
    stamps = headers[name]
    index = np.searchsorted(stamps, window_odom)
    differences = np.minimum(np.abs(stamps[index] - window_odom), np.abs(stamps[index - 1] - window_odom))
    nearest[name] = {'max_nearest_source_difference_s': float(differences.max()),
                     'median_nearest_source_difference_s': float(np.median(differences)),
                     'scan_count': len(window_odom),
                     'meaning': 'Nearest source image availability, not the actual RTAB synchronized image/scan binding.'}

# One printed Current Total Time per completed LIO update, aligned in output order.
stage_times = {name: np.asarray([float(value) for value in re.findall(
    r'\|\s*' + re.escape(name) + r'\s*\|\s*([0-9.]+)', log)])
    for name in ['Current Total Time', 'ICP', 'updateVoxelMap', 'DownSample']}
costs = []
for begin, end in [(0, 140), (140, 173), (173, 217), (217, 301)]:
    selected = ((odom[:, 0] - origin) >= begin) & ((odom[:, 0] - origin) < end)
    costs.append({'source_seconds_from_lio_start': [begin, end], 'count': int(selected.sum()),
                  'stage_seconds_median_p95_max': {name: [float(np.median(values[selected])),
                    float(np.percentile(values[selected], 95)), float(values[selected].max())]
                    for name, values in stage_times.items()},
                  'current_total_over_0_2s_count': int((stage_times['Current Total Time'][selected] > .2).sum())})

no_data = [line for line in log.splitlines() if 'Did not receive data' in line]
tf_errors = [line for line in log.splitlines() if 'extrapolation' in line or 'Lookup would require' in line]
imu_warnings = [float(value) for value in re.findall(r'IMU and LiDAR not synced! delta time: ([\-0-9.]+)', log)]
result = {'baseline_info_count': len(info), 'baseline_odom_count': len(odom),
          'gap': {'before': {key:value for key,value in info[gap_index].items() if key != 'stats'},
                  'after': {key:value for key,value in info[gap_index + 1].items() if key != 'stats'},
                  'source_gap_s': float(gap_end - gap_start),
                  'source_from_lio_start_s': [float(gap_start - origin), float(gap_end - origin)],
                  'lio_outputs_inside_inclusive': len(window_odom),
                  'lio_max_source_interval_s': float(np.diff(window_odom).max())},
          'source_bag': str(BAG), 'source_header_evidence': source_summary,
          'nearest_source_images_to_lio_in_gap': nearest,
          'progress_lag_samples': lag_rows,
          'max_observed_clock_minus_latest_odom_s': max(row['clock_minus_latest_odom_s'] for row in lag_rows),
          'lio_stage_log_counts': {name:len(values) for name,values in stage_times.items()},
          'lio_cost_by_source_window': costs,
          'rtab_total_ms_max': max(row['stats']['Timing/Total/ms'] for row in info),
          'no_data_warnings': no_data, 'tf_errors': tf_errors,
          'imu_warning_count': len(imu_warnings), 'imu_warning_delta_min_max': [min(imu_warnings),max(imu_warnings)],
          'imu_timestamp_jump_count': log.count('imu time stamp Jumps'),
          'imu_loop_back_count': log.count('imu loop back'),
          'interpretation': 'Source headers and complete LIO sequences do not measure DDS delivery. Lag samples are wall-time probe observations; synchronization queue contents were not recorded in baseline.'}
(OUTPUT / 'baseline_interruption_audit.json').write_text(json.dumps(result, indent=2))
(OUTPUT / 'baseline_diagnostic_excerpt.txt').write_text('\n'.join(no_data + tf_errors))
print(json.dumps({key:value for key,value in result.items() if key not in ['progress_lag_samples','no_data_warnings','tf_errors']},indent=2))
