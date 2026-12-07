"""Compare preserved gated/ungated evidence with ungated proximity restoration; no replay."""
from collections import Counter, defaultdict, deque
from pathlib import Path
import json

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path('/home/zhaolab/outdoor_navigation')
INPUT = ROOT / 'tests/output/heldout_localization'
OUTPUT = INPUT / 'ungated_proximity'
POSES = ROOT / 'tests/output/terrain_sampling/shared/optimized_poses.txt'
windows = json.loads((INPUT / 'windows.json').read_text())
poses = np.loadtxt(POSES)
poses = poses[np.argsort(poses[:, 1])]
ref_times = poses[:, 1] - poses[0, 1]
transforms = poses[:, 3:15].reshape(-1, 3, 4)
ref_slerp = Slerp(ref_times, Rotation.from_matrix(transforms[:, :, :3]))


def relay_evidence(source, destination):
    """Pair full payload occurrences; retain multiplicity, order and delay sign."""
    source_keys = [json.dumps(row['message'], sort_keys=True, separators=(',', ':')) for row in source]
    destination_keys = [json.dumps(row['message'], sort_keys=True, separators=(',', ':')) for row in destination]
    source_count, destination_count = Counter(source_keys), Counter(destination_keys)
    indices = defaultdict(deque)
    for index, key in enumerate(source_keys):
        indices[key].append(index)
    pairs, extra = [], []
    for index, key in enumerate(destination_keys):
        if indices[key]:
            source_index = indices[key].popleft()
            src, dst = source[source_index], destination[index]
            pairs.append({'source_index': source_index, 'destination_index': index, 'stamp_ns': src['stamp_ns'],
                          'probe_monotonic_delay_ms': (dst['monotonic_ns'] - src['monotonic_ns']) / 1e6})
        else:
            extra.append(index)
    missing = sorted(index for pending in indices.values() for index in pending)
    matched_order = [row['source_index'] for row in pairs]
    delays = [row['probe_monotonic_delay_ms'] for row in pairs]
    return {'source_count': len(source), 'destination_count': len(destination), 'matched_occurrences': len(pairs),
            'full_payload_multiset_equal': source_count == destination_count,
            'full_payload_sequence_equal': source_keys == destination_keys,
            'matched_source_order_preserved': matched_order == sorted(matched_order),
            'source_duplicate_payload_occurrences': sum(count - 1 for count in source_count.values()),
            'destination_duplicate_payload_occurrences': sum(count - 1 for count in destination_count.values()),
            'source_duplicate_stamp_occurrences': sum(count - 1 for count in Counter(row['stamp_ns'] for row in source).values()),
            'destination_duplicate_stamp_occurrences': sum(count - 1 for count in Counter(row['stamp_ns'] for row in destination).values()),
            'source_stamp_regressions': sum(a['stamp_ns'] > b['stamp_ns'] for a, b in zip(source, source[1:])),
            'destination_stamp_regressions': sum(a['stamp_ns'] > b['stamp_ns'] for a, b in zip(destination, destination[1:])),
            'missing_source_indices': missing, 'extra_destination_indices': extra,
            'negative_observed_delays': sum(delay < 0 for delay in delays),
            'probe_ms_percentiles': dict(zip(['min', 'median', 'p95', 'max'], np.percentile(delays, [0, 50, 95, 100]).tolist())) if delays else None,
            'pairs': pairs,
            'timing_meaning': 'Same-probe monotonic receipt difference; cross-topic DDS scheduling can make this negative. Not instrumented in-process relay time.'}


def summarize(folder, window, method):
    published = [json.loads(line) for line in (folder / 'published.jsonl').read_text().splitlines()]
    received = [json.loads(line) for line in (folder / 'received.jsonl').read_text().splitlines()]
    summary = json.loads((folder / 'summary.json').read_text())
    by_topic = {topic: [row for row in received if row['topic'] == topic]
                for topic in ['info', 'status', 'native_pose', 'pose', 'state', 'rgbd_input', 'odom_relay', 'parameter_events']}
    source_by_key = {(row['topic'], row['stamp_ns']): row for row in published}
    # RTAB uses the embedded RGB exposure stamp, not RGBDSync's outer header.
    rgbd_by_stamp = {row['rgb_stamp_ns']: row for row in by_topic['rgbd_input']}
    first_rgb = next(row for row in published if row['topic'] == '/camera/color/image_raw')
    visual = [row for row in by_topic['info'] if row['loop_closure_id'] > 0]
    latency, rgb_latency, unpaired = [], [], []
    for topic in ['info', 'native_pose', 'pose']:
        for index, row in enumerate(by_topic[topic]):
            # RGB alone remains exactly identifiable when the separate RGBD
            # probe missed a callback. Do not guess its depth partner.
            rgb_source = source_by_key[('/camera/color/image_raw', row['stamp_ns'])]
            rgb_item = {'topic': topic, 'topic_index': index, 'stamp_ns': row['stamp_ns'],
                        'source_rgb_to_callback_ms': (row['wall_ns'] - rgb_source['wall_ns']) / 1e6,
                        'source_age_at_callback_ms': (row['clock_ns'] - row['stamp_ns']) / 1e6}
            if topic == 'info':
                rgb_item['native_timing_total_ms'] = row['stats']['Timing/Total/ms']
            rgb_latency.append(rgb_item)
            if row['stamp_ns'] in rgbd_by_stamp:
                rgbd = rgbd_by_stamp[row['stamp_ns']]
                rgb = source_by_key[('/camera/color/image_raw', rgbd['rgb_stamp_ns'])]
                depth = source_by_key[('/camera/aligned_depth_to_color/image_raw', rgbd['depth_stamp_ns'])]
                item = {'topic': topic, 'topic_index': index, 'stamp_ns': row['stamp_ns'],
                        'source_pair_to_callback_ms': (row['wall_ns'] - max(rgb['wall_ns'], depth['wall_ns'])) / 1e6,
                        'rgbd_probe_to_callback_ms': (row['monotonic_ns'] - rgbd['monotonic_ns']) / 1e6,
                        'source_age_at_callback_ms': (row['clock_ns'] - row['stamp_ns']) / 1e6}
                if method != 'gated':
                    item['source_pair_to_callback_monotonic_ms'] = (row['monotonic_ns'] - max(rgb['monotonic_ns'], depth['monotonic_ns'])) / 1e6
                if topic == 'info':
                    item.update(loop_closure_id=row['loop_closure_id'], proximity_detection_id=row['proximity_detection_id'],
                                native_timing_total_ms=row['stats']['Timing/Total/ms'])
                latency.append(item)
            else:
                unpaired.append(rgb_item)
    residuals = {'native': [], 'adapter': []}
    for label, topic in [('native', 'native_pose'), ('adapter', 'pose')]:
        for index, row in enumerate(by_topic[topic]):
            t = row['stamp_ns'] / 1e9 - poses[0, 1]
            reference_p = np.array([np.interp(t, ref_times, transforms[:, axis, 3]) for axis in range(3)])
            reference_r = ref_slerp(t)
            pose = row['message']['pose']['pose']
            p = np.array([pose['position'][axis] for axis in 'xyz'])
            q = Rotation.from_quat([pose['orientation'][axis] for axis in 'xyzw'])
            residuals[label].append({'topic_index': index, 'stamp_ns': row['stamp_ns'],
                'translation_norm_m': float(np.linalg.norm(p - reference_p)),
                'xy_norm_m': float(np.linalg.norm((p - reference_p)[:2])),
                'rotation_angle_deg': float(np.degrees((reference_r.inv() * q).magnitude())),
                'estimated_position': p.tolist(), 'reference_interpolated_position': reference_p.tolist()})
    relay = relay_evidence(by_topic['native_pose'], by_topic['pose'])
    odom = relay_evidence([row for row in published if row['topic'] == '/lio/odom'], by_topic['odom_relay']) if method != 'gated' else {
        'scope': 'Baseline publish log lacks full odom payload; no exact baseline input-message claim.',
        'published_count': sum(row['topic'] == '/lio/odom' for row in published), 'received_relay_count': len(by_topic['odom_relay'])}
    params = json.loads((folder / 'parameters.json').read_text())
    params_after = json.loads((folder / 'parameters_after.json').read_text()) if method != 'gated' else None
    result = {'offset_s': window['offset_s'], 'method': method, 'heldout_rgb_count': window['heldout_rgb_count'],
        'native_pose_count': len(by_topic['native_pose']), 'adapter_pose_count': len(by_topic['pose']),
        'info_count': len(by_topic['info']), 'visual_accept_count': len(visual),
        'proximity_accept_count': sum(row['proximity_detection_id'] > 0 for row in by_topic['info']),
        'cold_launch_to_ready_s': summary['cold_launch_to_ready_s'],
        'ready_definition': summary.get('ready_definition', 'Baseline hashes, native parameter response, map lifecycle and subscribers.'),
        'first_visual_wait_from_first_rgb_wall_s': (visual[0]['wall_ns'] - first_rgb['wall_ns']) / 1e9 if visual else None,
        'first_native_pose_wait_from_first_rgb_wall_s': (by_topic['native_pose'][0]['wall_ns'] - first_rgb['wall_ns']) / 1e9 if by_topic['native_pose'] else None,
        'first_adapter_pose_wait_from_first_rgb_wall_s': (by_topic['pose'][0]['wall_ns'] - first_rgb['wall_ns']) / 1e9 if by_topic['pose'] else None,
        'parameter_before_proximity': params['RGBD/ProximityBySpace']['string_value'],
        'parameter_after_proximity': params_after['RGBD/ProximityBySpace']['string_value'] if params_after else None,
        'parameter_events': by_topic['parameter_events'],
        'first_visual_info': visual[:1],
        'baseline_diagnostic_proximity_values': sorted({row['data']['proximity_enabled'] for row in by_topic['state'] if 'proximity_enabled' in row['data']}),
        'status_event_counts': dict(Counter(row['message']['state'] for row in by_topic['status'])),
        'status_semantics': 'Ungated events have no TTL/freshness timeout. NO_MATCH is one native event, not LOST. Do not compare held-event percentages to baseline timer availability.',
        'native_to_adapter': relay, 'odom_input_to_relay': odom,
        'native_to_adapter_probe_ms_percentiles': relay['probe_ms_percentiles'],
        'latency': latency, 'rgb_only_latency': rgb_latency, 'source_pair_unpaired_rows': unpaired,
        'internal_consistency': residuals,
        'published_input_keys': [[row['topic'], row['stamp_ns'], row['bag_message_id']] for row in published],
        'query_first_odom_pose': by_topic['odom_relay'][0]['message']['pose']['pose']}
    metrics = [('source_pair_to_info_ms', [row['source_pair_to_callback_ms'] for row in latency if row['topic'] == 'info']),
               ('source_pair_to_native_ms', [row['source_pair_to_callback_ms'] for row in latency if row['topic'] == 'native_pose']),
               ('source_pair_to_adapter_ms', [row['source_pair_to_callback_ms'] for row in latency if row['topic'] == 'pose']),
               ('source_rgb_to_info_ms', [row['source_rgb_to_callback_ms'] for row in rgb_latency if row['topic'] == 'info']),
               ('source_rgb_to_native_ms', [row['source_rgb_to_callback_ms'] for row in rgb_latency if row['topic'] == 'native_pose']),
               ('source_rgb_to_adapter_ms', [row['source_rgb_to_callback_ms'] for row in rgb_latency if row['topic'] == 'pose']),
               ('source_age_at_info_ms', [row['source_age_at_callback_ms'] for row in rgb_latency if row['topic'] == 'info']),
               ('native_timing_total_ms', [row['stats']['Timing/Total/ms'] for row in by_topic['info']])]
    for label in ['native', 'adapter']:
        metrics += [(label + '_3d_m', [row['translation_norm_m'] for row in residuals[label]]),
                    (label + '_xy_m', [row['xy_norm_m'] for row in residuals[label]]),
                    (label + '_rotation_deg', [row['rotation_angle_deg'] for row in residuals[label]])]
    for key, values in metrics:
        result[key + '_percentiles'] = dict(zip(['min', 'median', 'p95', 'max'], np.percentile(values, [0, 50, 95, 100]).tolist())) if values else None
    result['latency_exact_stamp_pairs'] = {topic: sum(row['topic'] == topic for row in latency) for topic in ['info', 'native_pose', 'pose']}
    result['rgb_only_exact_stamp_pairs'] = {topic: sum(row['topic'] == topic for row in rgb_latency) for topic in ['info', 'native_pose', 'pose']}
    return result


methods = {'gated': INPUT, 'ungated': INPUT / 'ungated', 'ungated_proximity': OUTPUT}
new_results, comparisons = [], []
for window in windows:
    results = {method: summarize(folder / f"offset_{window['offset_s']}", window, method)
               for method, folder in methods.items()}
    new = results['ungated_proximity']
    common_comparisons = {}
    for previous_method in ['gated', 'ungated']:
        old = results[previous_method]
        old_by_stamp = defaultdict(deque)
        for row in old['internal_consistency']['native']:
            old_by_stamp[row['stamp_ns']].append(row)
        common = []
        for row in new['internal_consistency']['native']:
            if old_by_stamp[row['stamp_ns']]:
                previous = old_by_stamp[row['stamp_ns']].popleft()
                common.append({'stamp_ns': row['stamp_ns'], 'old': previous, 'new': row,
                    'new_minus_old_3d_error_m': row['translation_norm_m'] - previous['translation_norm_m'],
                    'new_minus_old_xy_error_m': row['xy_norm_m'] - previous['xy_norm_m'],
                    'estimated_position_delta_m': float(np.linalg.norm(np.array(row['estimated_position']) - previous['estimated_position']))})
        common_stats = {'unique_source_stamps': len({row['stamp_ns'] for row in common}), 'paired_occurrences': len(common), 'rows': common}
        for label in ['old', 'new']:
            for field, key in [('translation_norm_m', '3d'), ('xy_norm_m', 'xy')]:
                values = [row[label][field] for row in common]
                common_stats[label + '_' + key + '_m_percentiles'] = dict(zip(['min', 'median', 'p95', 'max'], np.percentile(values, [0, 50, 95, 100]).tolist())) if values else None
        common_comparisons[previous_method] = common_stats
    omit = {'latency', 'rgb_only_latency', 'internal_consistency', 'published_input_keys', 'parameter_events'}
    comparisons.append({'offset_s': window['offset_s'],
        'identical_published_source_sequence': {method: result['published_input_keys'] == new['published_input_keys'] for method, result in results.items()},
        'methods': {method: {key: value for key, value in result.items() if key not in omit} for method, result in results.items()},
        'common_native_frames': common_comparisons})
    new_results.append(new)
    print(json.dumps({'offset_s': window['offset_s'], 'native_pose_count': new['native_pose_count'],
        'adapter_pose_count': new['adapter_pose_count'], 'relay_sequence_exact': new['native_to_adapter']['full_payload_sequence_equal'],
        'odom_sequence_exact': new['odom_input_to_relay']['full_payload_sequence_equal'],
        'relay_probe_ms': new['native_to_adapter_probe_ms_percentiles'],
        'proximity_before_after': [new['parameter_before_proximity'], new['parameter_after_proximity']]}), flush=True)

limits = {'protocol': 'Same three preselected 25-second RGB-heldout windows, same source inputs/rebased LIO, Reg0/no scan, 1x.',
    'confound': 'Gated and ungated_proximity enable native proximity after loop closure; ungated retains false. Native 1Hz processed source stamps may differ. No forced pairing.',
    'timing': 'Same-probe cross-topic callback differences are observational, not instrumented relay runtime; retain negatives. Full source RGB delay is primary; RGBD pair delay preserves partial coverage.',
    'accuracy': 'Fixed optimized trajectory interpolation is same-recording internal consistency, not independent truth. No post-hoc alignment.',
    'status': 'Ungated events have no freshness TTL; absence of LOST does not establish continuous health.',
    'startup': 'Gated ready included hashes/lifecycle checks; both ungated ready only native parameter response. Durations are not directly equivalent.',
    'no_formal_reg2_fast_live_motion_validation': True}
(OUTPUT / 'analysis.json').write_text(json.dumps({**limits, 'windows': new_results}, indent=2))
(OUTPUT / 'comparison.json').write_text(json.dumps({**limits, 'windows': comparisons}, indent=2))
