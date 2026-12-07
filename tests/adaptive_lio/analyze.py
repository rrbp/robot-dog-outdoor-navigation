"""Reduce saved probe/process evidence; pose differences are not truth errors."""
import csv
import json
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).parents[1] / 'output/adaptive_lio'
SOURCE_INDEX = ROOT.parent / 'lite3_300s_input/corrected_scans.csv'
source_scans = list(csv.DictReader(SOURCE_INDEX.open()))
source_starts = np.array([int(row['start_utc_ns']) for row in source_scans], dtype=np.int64)
source_ends = np.array([int(row['end_utc_ns']) for row in source_scans], dtype=np.int64)


def stats(values):
    values = np.asarray(values, dtype=float)
    if not values.size:
        return {'count': 0}
    return {'count': int(values.size), 'min': float(values.min()), 'median': float(np.median(values)),
            'p95': float(np.percentile(values, 95)), 'max': float(values.max()), 'mean': float(values.mean())}


summary, trajectories, diagnostic_frames = {}, {}, {}
for mode in ('fixed', 'adaptive'):
    folder = ROOT / mode
    result = {}
    for name in ('clock', 'input', 'odom', 'body', 'world'):
        rows = list(csv.DictReader((folder / (name + '.csv')).open()))
        stamps = [int(row['source_ns']) for row in rows]
        result[name] = {'count': len(rows), 'first_source_ns': stamps[0] if stamps else None,
                        'last_source_ns': stamps[-1] if stamps else None,
                        'source_age_s': stats([row['source_age_s'] for row in rows if int(row['latest_clock_ns']) != 0]),
                        'nonincreasing_source_count': int(np.sum(np.diff(stamps) <= 0))}
        if name == 'odom':
            intervals = np.diff(stamps) / 1e9
            result[name]['source_intervals_s'] = stats(intervals)
            result[name]['source_gaps_gt_0_15_s'] = [{'previous_ns': stamps[i], 'next_ns': stamps[i + 1], 'interval_s': float(dt)} for i, dt in enumerate(intervals) if dt > 0.15]
            trajectories[mode] = {int(row['source_ns']): row for row in rows}
            end_wall = int((folder / 'play_end_wall_ns.txt').read_text())
            result[name]['outputs_after_playback'] = sum(int(row['recv_wall_ns']) > end_wall for row in rows)
            result[name]['last_recv_wall_ns'] = int(rows[-1]['recv_wall_ns']) if rows else None
            # The last retained point can precede the full raw scan end slightly.
            indices = np.searchsorted(source_ends, stamps)
            supported = [(int(index), stamp) for index, stamp in zip(indices, stamps)
                         if index < len(source_scans) and source_starts[index] <= stamp <= source_ends[index]]
            matched = [index for index, stamp in supported]
            result['source_index_coverage'] = {'index': str(SOURCE_INDEX), 'indexed_scans': len(source_scans),
                'supported_odom_count': len(supported), 'unsupported_odom_count': len(stamps) - len(supported),
                'duplicate_source_matches': len(matched) - len(set(matched)),
                'raw_scan_end_minus_retained_end_us': stats([(int(source_ends[index]) - stamp) / 1000 for index, stamp in supported])}
            if matched:
                result['source_index_coverage'].update({
                    'matched_first_last_index': [matched[0], matched[-1]],
                    'unmatched_prefix_indices': list(range(matched[0])),
                    'unmatched_tail_indices': list(range(matched[-1] + 1, len(source_scans))),
                    'unmatched_indices_between_first_last': sorted(set(range(matched[0], matched[-1] + 1)) - set(matched))})
        elif name in ('body', 'world', 'input'):
            result[name]['points'] = stats([row['points'] for row in rows])
    process = list(csv.DictReader((folder / 'process.csv').open()))
    result['lio_process'] = {key: stats([row[key] for row in process])
                             for key in ('rss_kib', 'cpu_percent', 'threads')}
    result['playback_exit_code'] = int((folder / 'player_exit_code.txt').read_text())
    # Native iteration counts and stage table are grouped per completed scan;
    # LIO_FRAME supplies the actual source stamp, not a guessed odometry index.
    frames, iterations, native, adaptive = [], [], {}, {}
    sliding_ms = 0.0
    feature_re = re.compile(r'Raw feature num:\s*(\d+),\s*downsampled feature num:\s*(\d+)\s*effective feature num:\s*(\d+)\s*average residual:\s*([\d.eE+\-]+)')
    log_lines = (folder / 'lio.log').read_text().splitlines()
    result['native_warning_counts'] = {
        'imu_jump_lines': sum('imu' in line.lower() and 'jump' in line.lower() for line in log_lines),
        'loopback_lines': sum('loopback' in line.lower() or 'loop back' in line.lower() for line in log_lines),
        'jump_or_loopback_lines': sum('jump' in line.lower() or 'loopback' in line.lower() or 'loop back' in line.lower() for line in log_lines)}
    for line in log_lines:
        sliding = re.search(r'Map sliding using\s+([\d.eE+\-]+)\s+secs', line)
        if sliding:
            sliding_ms += float(sliding.group(1)) * 1000
        feature = feature_re.search(line)
        if feature:
            raw, kept, effective, residual = feature.groups()
            iterations.append((int(raw), int(kept), int(effective), float(residual)))
        if 'Current Total Time' in line and iterations:
            raw, kept, effective, residual = iterations[-1]
            native = {'input': raw, 'kept': kept, 'effective_last': effective, 'residual_last_m': residual, 'iterations': len(iterations)}
            iterations = []
        if '[LIO_ADAPTIVE]' in line:
            adaptive = {key: float(value) for key, value in re.findall(r'(\w+)=([\d.eE+\-]+)', line)}
        if '[LIO_FRAME]' in line:
            frame = {key: float(value) for key, value in re.findall(r'(\w+)=([\d.eE+\-]+)', line)}
            frame['sliding_ms'] = sliding_ms
            sliding_ms = 0.0
            frame.update(native)
            if mode == 'adaptive' and adaptive.get('stamp') == frame['stamp']:
                frame.update({key: value for key, value in adaptive.items() if key != 'stamp'})
            frames.append(frame)
            native = {}
    diagnostic_frames[mode] = {frame['stamp']: frame for frame in frames}
    if frames:
        keys = sorted(set().union(*(frame.keys() for frame in frames)))
        with (folder / 'frames.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(frames)
        result['frame_diagnostics'] = {key: stats([frame[key] for frame in frames if key in frame]) for key in keys}
        slow = [frame for frame in frames if frame['total_ms'] > 100]
        result['sliding_contribution'] = {
            'all_frames_ms': stats([frame['sliding_ms'] for frame in frames]),
            'over_100ms_count': len(slow),
            'over_100ms_sliding_ms': stats([frame['sliding_ms'] for frame in slow]),
            'over_100ms_sliding_fraction': stats([frame['sliding_ms'] / frame['total_ms'] for frame in slow]),
            'over_100ms_frames': [{'stamp': frame['stamp'], 'total_ms': frame['total_ms'],
                'core_ms': frame['core_ms'], 'sliding_ms': frame['sliding_ms'],
                'outside_core_minus_sliding_ms': frame['total_ms'] - frame['core_ms'] - frame['sliding_ms']} for frame in slow],
            'interpretation': 'Sliding log duration bound to the following LIO_FRAME; absent logs mean zero. Outside-core time also contains sliding and other work, not only dense publication.'}
        bins = dict.fromkeys(range(int(frames[-1]['stamp'] - frames[0]['stamp']) + 1), 0)
        for frame in frames:
            if 'kept' not in frame:
                continue
            second = int(frame['stamp'] - frames[0]['stamp'])
            bins[second] = bins.get(second, 0) + frame['kept']
        result['registration_candidates_per_source_second'] = stats(list(bins.values()))
        result['registration_candidates_per_source_second']['edge_bins_included'] = True
        result['registration_candidates_per_complete_middle_second'] = stats([value for second, value in bins.items() if second > 0 and second < max(bins)])
        paired = [(frame['kept'], frame['dt']) for frame in frames if 'kept' in frame and 'dt' in frame] if mode == 'adaptive' else [(frame['kept'], frame['stamp'] - previous['stamp']) for previous, frame in zip(frames, frames[1:]) if 'kept' in frame]
        result['candidate_rate_sumN_over_sumdt'] = {'sum_candidates': sum(n for n, dt in paired), 'sum_source_dt_s': sum(dt for n, dt in paired), 'points_per_source_second': sum(n for n, dt in paired) / sum(dt for n, dt in paired), 'scope': 'adaptive includes its reported first span; fixed excludes first frame'} if paired else {'count': 0}
        result['diagnostic_vs_odom_count'] = {'diagnostic_frames': len(frames), 'odom_messages': result['odom']['count']}
        with (folder / 'candidates_per_source_second.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['relative_source_second', 'candidates'])
            writer.writerows(sorted(bins.items()))
    result['observed_last_input_start_minus_last_odom_end_s'] = (
        (result['input']['last_source_ns'] - result['odom']['last_source_ns']) / 1e9
        if result['odom']['count'] and result['input']['count'] else None)
    summary[mode] = result

# Whole-run coverage may differ (for example native IMU jump handling stalls one
# run). Compare costs only on exact native source timestamps shared by both runs.
common_frames = sorted(diagnostic_frames['fixed'].keys() & diagnostic_frames['adaptive'].keys())
metrics = ('total_ms', 'core_ms', 'downsample_ms', 'icp_ms', 'map_ms', 'sliding_ms', 'kept',
           'effective_last', 'residual_last_m', 'iterations')
matched_frame_rows = []
for stamp in common_frames:
    a, b = diagnostic_frames['fixed'][stamp], diagnostic_frames['adaptive'][stamp]
    row = {'stamp': stamp}
    for metric in metrics:
        for mode, frame in (('fixed', a), ('adaptive', b)):
            row[mode + '_' + metric] = frame.get(metric, '')
    row['adaptive_over_fixed_candidates'] = b['kept'] / a['kept'] if 'kept' in a and 'kept' in b else ''
    matched_frame_rows.append(row)
with (ROOT / 'matched_frame_metrics.csv').open('w', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=['stamp'] + [mode + '_' + metric for metric in metrics for mode in ('fixed', 'adaptive')] + ['adaptive_over_fixed_candidates'])
    writer.writeheader()
    writer.writerows(matched_frame_rows)
summary['same_source_frame_comparison'] = {
    'matched_count': len(common_frames),
    'first_last_source_stamp': [common_frames[0], common_frames[-1]] if common_frames else [],
    'distributions': {mode: {metric: stats([row[mode + '_' + metric] for row in matched_frame_rows if row[mode + '_' + metric] != '']) for metric in metrics} for mode in ('fixed', 'adaptive')},
    'adaptive_over_fixed_candidate_ratio': stats([row['adaptive_over_fixed_candidates'] for row in matched_frame_rows if row['adaptive_over_fixed_candidates'] != '']),
    'interpretation': 'Only shared native diagnostic source stamps. Whole-run distributions with unequal coverage are not a speedup comparison; no trajectory accuracy ground truth.'}

common = sorted(trajectories['fixed'].keys() & trajectories['adaptive'].keys())
differences = []
for stamp in common:
    a, b = trajectories['fixed'][stamp], trajectories['adaptive'][stamp]
    delta = np.array([float(b[key]) - float(a[key]) for key in ('x', 'y', 'z')])
    yaw = []
    for row in (a, b):
        x, y, z, w = [float(row[key]) for key in ('qx', 'qy', 'qz', 'qw')]
        yaw.append(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    dyaw = np.arctan2(np.sin(yaw[1] - yaw[0]), np.cos(yaw[1] - yaw[0]))
    differences.append([stamp, np.linalg.norm(delta[:2]), np.linalg.norm(delta), np.degrees(abs(dyaw))])
with (ROOT / 'matched_pose_differences.csv').open('w', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(['source_ns', 'xy_m', 'xyz_m', 'absolute_yaw_deg'])
    writer.writerows(differences)
summary['same_source_comparison'] = {'matched_count': len(common),
    **{key: stats([row[index] for row in differences]) for index, key in enumerate(('xy_m', 'xyz_m', 'absolute_yaw_deg'), 1)}}

# Historical output is a pose-consistency reference, never a new controlled
# timing baseline or ground truth. Pair the same ordered source scans directly.
historical_path = ROOT.parent / 'cross_session_480map_300query/odometry.json'
historical = np.asarray(json.loads(historical_path.read_text()), dtype=float)
historical = historical[np.argsort(historical[:, 0])]
current = [trajectories['adaptive'][stamp] for stamp in sorted(trajectories['adaptive'])]
historical_differences = []
for old, row in zip(historical, current):
    delta = np.array([float(row[key]) for key in ('x', 'y', 'z')]) - old[1:4]
    yaw = []
    for quaternion in (old[4:8], [float(row[key]) for key in ('qx', 'qy', 'qz', 'qw')]):
        x, y, z, w = quaternion
        yaw.append(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    dyaw = np.arctan2(np.sin(yaw[1] - yaw[0]), np.cos(yaw[1] - yaw[0]))
    historical_differences.append({'historical_stamp_s': old[0], 'adaptive_source_ns': int(row['source_ns']),
        'source_stamp_difference_us': (int(row['source_ns']) / 1e9 - old[0]) * 1e6,
        'dx_m': delta[0], 'dy_m': delta[1], 'dz_m': delta[2],
        'xy_m': np.linalg.norm(delta[:2]), 'xyz_m': np.linalg.norm(delta),
        'absolute_z_m': abs(delta[2]), 'absolute_yaw_deg': np.degrees(abs(dyaw))})
with (ROOT / 'historical_pose_differences.csv').open('w', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=['historical_stamp_s', 'adaptive_source_ns', 'source_stamp_difference_us',
        'dx_m', 'dy_m', 'dz_m', 'xy_m', 'xyz_m', 'absolute_z_m', 'absolute_yaw_deg'])
    writer.writeheader()
    writer.writerows(historical_differences)
summary['historical_comparison'] = {
    'reference': str(historical_path), 'historical_count': len(historical), 'adaptive_count': len(current),
    'ordered_source_scan_pairs': len(historical_differences),
    'source_stamp_max_abs_difference_us': max(abs(row['source_stamp_difference_us']) for row in historical_differences),
    'distributions': {key: stats([row[key] for row in historical_differences]) for key in ('xy_m', 'xyz_m', 'absolute_z_m', 'absolute_yaw_deg')},
    'endpoint_difference': historical_differences[-1],
    'interpretation': 'Historical 0.5x + RTAB run versus current 1x LIO-only, paired in source-scan order. Input, pre-adaptive configuration and LiDAR extrinsics were audited separately as matching. Historical trajectory is not truth, not a new controlled run and not a performance baseline. Full-run disagreements, including vertical drift, remain a quality risk; the first shared 75s do not establish full-run equivalence.'}
summary['interpretation'] = ('Exact-source-stamp comparisons are trajectory disagreement, not accuracy. '
    'Latest received /clock minus source time measures simulated source backlog, not wall latency. '
    'Input PointCloud headers denote scan start; odometry headers denote preprocessed scan end. Their final stamp difference is not a dropped-scan count. '
    'Best-effort pointcloud counts are probe observations, not completeness evidence. Candidate rate is a feedback target, not a hard upper bound. '
    'Unequal native source coverage prevents interpreting whole-run stage distributions as speedup. '
    'RSS peak can include queued inputs after a processing stall, so it is not isolated algorithm/map memory. '
    '20s drain and playback completion do not establish full LIO output coverage. RSS belongs only to the LIO PID.')
(ROOT / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps(summary, indent=2))
