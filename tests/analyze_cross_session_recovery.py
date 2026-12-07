"""Compare recovery only over its recorded source-time overlap with the baseline."""
from pathlib import Path
import csv
import json
import re
import sqlite3

import numpy as np
import yaml


ROOT = Path('/home/zhaolab/outdoor_navigation')
BASE = ROOT / 'tests/output/cross_session_480map_300query'
RUN = BASE / 'recovery/run'
audit = json.loads((BASE / 'recovery/baseline_interruption_audit.json').read_text())
before = json.loads((BASE / 'info.json').read_text())
after = json.loads((RUN / 'info.json').read_text())
odom = np.asarray(json.loads((RUN / 'odometry.json').read_text()))
gap_start, gap_end = [audit['gap'][key]['stamp'] for key in ['before', 'after']]
info_stamps = np.asarray([row['stamp'] for row in after])
before_overlap = [row for row in before if info_stamps[0] <= row['stamp'] <= info_stamps[-1]]
gap_observations = [row for row in after if gap_start < row['stamp'] < gap_end]
near_gap_stamps = info_stamps[(info_stamps >= gap_start - 2) & (info_stamps <= gap_end + 2)]

arrivals = [json.loads(line) for line in (RUN / 'input_arrivals.jsonl').read_text().splitlines()]
arrival_summary = {}
for topic in sorted({row['topic'] for row in arrivals}):
    rows = [row for row in arrivals if row['topic'] == topic]
    window = [row for row in rows if gap_start * 1e9 <= row['stamp_ns'] <= gap_end * 1e9]
    ages = np.asarray([row['age_s'] for row in window])
    source = np.asarray([row['stamp_ns'] for row in window], dtype=np.int64)
    arrival_summary[topic] = {'count': len(rows), 'gap_window_count': len(window),
                              'gap_window_source_interval_max_s': float(np.diff(source).max() * 1e-9),
                              'gap_window_age_s_min_median_p95_max': [float(fn(ages)) for fn in
                                  [np.min, np.median, lambda a: np.percentile(a, 95), np.max]],
                              'gap_window_age_over_50_RGBD_frames_count': int((ages > 50 / 15).sum())}

with (ROOT / 'tests/output/lite3_300s_input/corrected_scans.csv').open() as handle:
    source_scans = list(csv.DictReader(handle))
source_end = np.asarray([int(row['end_utc_ns']) for row in source_scans], dtype=np.int64)
indices = np.searchsorted(source_end, np.rint(odom[:, 0] * 1e9).astype(np.int64))
bag = ROOT / 'tests/output/lite3_300s_input/bag/bag_0.db3'
connection = sqlite3.connect(f'file:{bag}?mode=ro&immutable=1', uri=True)
bag_start = connection.execute('SELECT min(timestamp) FROM messages').fetchone()[0]
cutoff = bag_start + 235000000000
topic_counts = {name: {'count_before_cutoff': count, 'first_ns': first, 'last_ns': last}
    for name, count, first, last in connection.execute(
        'SELECT topics.name,count(*),min(timestamp),max(timestamp) FROM messages '
        'JOIN topics ON topic_id=topics.id WHERE timestamp<? GROUP BY topic_id', (cutoff,))
    if name != '/camera/depth/points'}
connection.close()
bounded_input = {'bag_source_start_ns': bag_start, 'playback_cutoff_ns': cutoff,
    'sql_interval': 'timestamp < cutoff; source availability for the five played topics, not measured DDS delivery',
    'topics': topic_counts, 'lio_output_source_indices': indices[[0, -1]].tolist(),
    'lio_count': len(odom), 'first_unprocessed_scan': source_scans[int(indices[-1]) + 1],
    'last_imu_before_cutoff_ns': topic_counts['/sensors/imu/data']['last_ns'],
    'interpretation': 'Scan 2342 begins before the cutoff, but ends after both the cutoff and the last available IMU in this bounded playback; no interior LIO scan is missing.'}
(RUN / 'bounded_input_coverage.json').write_text(json.dumps(bounded_input, indent=2))
log = (RUN / 'system.log').read_text()
current_times = np.asarray([float(value) for value in re.findall(r'\|\s*Current Total Time\s*\|\s*([0-9.]+)', log)])
window_costs = current_times[(odom[:, 0] >= gap_start) & (odom[:, 0] <= gap_end)]
baseline_text = (BASE / 'parameters.yaml').read_text()
recovery_text = (RUN / 'parameters.yaml').read_text()
baseline_params = yaml.safe_load(baseline_text[baseline_text.index('/rtabmap/rtabmap:'):])['/rtabmap/rtabmap']['ros__parameters']
recovery_params = yaml.safe_load(recovery_text[recovery_text.index('/rtabmap/rtabmap:'):])['/rtabmap/rtabmap']['ros__parameters']
param_differences = {key: {'baseline': baseline_params[key], 'recovery': recovery_params[key]}
                     for key in baseline_params if baseline_params[key] != recovery_params[key]}
states = json.loads((RUN / 'states.json').read_text())
state_durations = {}
for row, following in zip(states[:-1], states[1:]):
    begin = max(gap_start, row['clock_ns'] * 1e-9)
    end = min(gap_end, following['clock_ns'] * 1e-9)
    state_durations[row['state']] = state_durations.get(row['state'], 0) + max(0, end - begin)

result = {
    'comparison_scope': 'Query offset 0 to 235 s; same initial interval and 500 IMU samples; no full-300-s recovery claim.',
    'rtab_actual_parameter_differences': param_differences,
    'parameter_difference_interpretation': 'database_path is an isolated output location; sync_queue_size is the intended sole algorithm parameter change.',
    'rtab_max_interval_parameter': {'baseline_declared': 'approx_sync_max_interval' in baseline_params,
        'recovery_declared': 'approx_sync_max_interval' in recovery_params,
        'effective': 'CommonDataSubscriber does not set a maximum interval; YAML 0.06 is ignored in both runs'},
    'baseline_gap': audit['gap'],
    'recovery_info_count': len(after), 'baseline_info_count_in_same_info_span': len(before_overlap),
    'recovery_info_utc_first_last': info_stamps[[0, -1]].tolist(),
    'recovery_max_info_interval_s': float(np.diff(info_stamps).max()),
    'recovery_observations_strictly_inside_baseline_gap': len(gap_observations),
    'recovery_max_info_interval_near_baseline_gap_s': float(np.diff(near_gap_stamps).max()),
    'recovery_state_duration_source_seconds_inside_gap': state_durations,
    'recovery_accepted_visual_count': sum(row['loop_closure_id'] > 0 for row in after),
    'recovery_accepted_proximity_count': sum(row['proximity_detection_id'] > 0 for row in after),
    'recovery_lio': {'count': len(odom), 'source_index_first_last': indices[[0, -1]].tolist(),
                      'missing_between': sorted(set(range(int(indices[0]), int(indices[-1]) + 1)) - set(indices.tolist())),
                      'duplicates': len(indices) - len(set(indices.tolist())),
                      'max_source_interval_s': float(np.diff(odom[:, 0]).max()),
                      'stage_log_count': len(current_times),
                      'gap_window_internal_t4_minus_t0_seconds_median_p95_max': [float(np.median(window_costs)),
                          float(np.percentile(window_costs, 95)), float(window_costs.max())]},
    'observed_input_arrivals': arrival_summary,
    'reference_sha_manifests_equal': (RUN / 'reference_sha256_before.txt').read_text() == (RUN / 'reference_sha256_after.txt').read_text(),
    'rtab_total_ms_max': max(row['stats']['Timing/Total/ms'] for row in after),
    'imu_timestamp_jump_count': log.count('imu time stamp Jumps'),
    'tf_extrapolation_lines': [line for line in log.splitlines() if 'Lookup would require' in line],
    'sync_diagnostic_lines': [line for line in log.splitlines() if 'Did not receive data' in line],
    'interpretation': 'Arrival trace is an extra best-effort observer with full payload deserialization overhead; it does not directly count RTAB internal deque drops. Info and saved query metadata use the scan stamp, not the original RGB exposure. Actual RGBD-to-scan pair assignments were not recorded; restored observations do not prove tighter pairing, or accepted visual localization.'}
(BASE / 'recovery/recovery_comparison.json').write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))
