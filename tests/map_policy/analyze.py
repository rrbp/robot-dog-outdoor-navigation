"""Reduce this sequential offline comparison; trajectory differences are not truth errors."""
import csv
import json
import re
from pathlib import Path
import numpy as np

ROOT = Path(__file__).parents[1] / 'output/map_policy'
MODES = ('baseline', 'voxel1', 'lru')
source = list(csv.DictReader((ROOT.parent / 'lite3_300s_input/corrected_scans.csv').open()))
starts = np.array([int(r['start_utc_ns']) for r in source], dtype=np.int64)
ends = np.array([int(r['end_utc_ns']) for r in source], dtype=np.int64)


def stats(values):
    a = np.asarray(values, dtype=float)
    if not a.size:
        return {'count': 0}
    return dict(count=len(a), p50=float(np.median(a)), p95=float(np.percentile(a, 95)),
                p99=float(np.percentile(a, 99)), max=float(a.max()),
                gt100=int(sum(a > 100)), gt200=int(sum(a > 200)), gt300=int(sum(a > 300)))


summary, trajectories, frames_by_mode = {}, {}, {}
for mode in MODES:
    folder = ROOT / mode
    odom = list(csv.DictReader((folder / 'odom.csv').open()))
    trajectories[mode] = {int(r['source_ns']): r for r in odom}
    stamps = np.array([int(r['source_ns']) for r in odom], dtype=np.int64)
    indices = np.searchsorted(ends, stamps)
    matched = [int(i) for i, s in zip(indices, stamps) if i < len(source) and starts[i] <= s <= ends[i]]
    result = {'odom_count': len(odom), 'source_support': {
        'indexed_scans': len(source), 'supported_odom': len(matched),
        'unsupported_odom': len(odom)-len(matched), 'duplicate_matches': len(matched)-len(set(matched)),
        'first_last_index': [matched[0], matched[-1]],
        'missing_prefix': list(range(matched[0])), 'missing_tail': list(range(matched[-1]+1, len(source))),
        'missing_internal': sorted(set(range(matched[0], matched[-1]+1))-set(matched))},
        'source_age_s': stats([r['source_age_s'] for r in odom if int(r['latest_clock_ns'])]),
        'source_interval_s': stats(np.diff(stamps)/1e9),
        'nonincreasing_source_count': int(sum(np.diff(stamps) <= 0)),
        'playback_exit_code': int((folder / 'player_exit_code.txt').read_text()),
        'affinity': (folder / 'affinity.txt').read_text().strip()}
    process = list(csv.DictReader((folder / 'process.csv').open()))
    result['process'] = {k: stats([r[k] for r in process]) for k in ('rss_kib', 'cpu_percent', 'threads')}
    lines = (folder / 'lio.log').read_text().splitlines()
    result['native_warnings'] = {key: sum(key in line.lower() for line in lines) for key in ('jump', 'loopback', 'loop back')}
    frame_rows, maps, adaptive = [], {}, {}
    native = {}
    feature_re = re.compile(r'Raw feature num:\s*(\d+),\s*downsampled feature num:\s*(\d+)\s*effective feature num:\s*(\d+)\s*average residual:\s*([\d.eE+\-]+)')
    iterations = []
    for line in lines:
        f = feature_re.search(line)
        if f:
            iterations.append([float(v) for v in f.groups()])
        if 'Current Total Time' in line and iterations:
            native = dict(zip(('input', 'kept', 'effective_last', 'residual_last_m'), iterations[-1]))
            native['iterations'] = len(iterations)
            iterations = []
        if any(tag in line for tag in ('[LIO_FRAME]', '[LIO_MAP]', '[LIO_ADAPTIVE]')):
            values = dict(re.findall(r'(\w+)=([^\s,]+)', line))
            values = {k: (float(v) if re.fullmatch(r'[\d.eE+\-]+', v) else v) for k, v in values.items()}
            if '[LIO_MAP]' in line:
                maps[values['stamp']] = values
            elif '[LIO_ADAPTIVE]' in line:
                adaptive[values['stamp']] = values
            else:
                values.update(native)
                frame_rows.append(values)
                native = {}
    for row in frame_rows:
        for extra in (maps.get(row['stamp'], {}), adaptive.get(row['stamp'], {})):
            row.update({k: v for k, v in extra.items() if k != 'stamp'})
    keys = sorted(set().union(*(r.keys() for r in frame_rows)))
    with (folder / 'frames.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, keys); writer.writeheader(); writer.writerows(frame_rows)
    frames_by_mode[mode] = {r['stamp']: r for r in frame_rows}
    result['frame_metrics'] = {k: stats([r[k] for r in frame_rows if k in r]) for k in keys if k not in ('mode',)}
    result['map_log_count'] = len(maps)
    result['erased_total'] = sum(r.get('erased', 0) for r in maps.values())
    result['first_eviction_source_stamp_s'] = min((r['stamp'] for r in maps.values() if r['erased'] > 0), default=None)
    result['eviction_frames'] = sum(r.get('erased', 0) > 0 for r in maps.values())
    result['visited_total'] = sum(r.get('visited', 0) for r in maps.values())
    active = [r for r in maps.values() if (r['mode'] == 'spatial' and r['visited'] > 0) or (r['mode'] == 'lru' and r['erased'] > 0)]
    result['active_cleanup'] = {'definition': 'spatial visited>0; LRU erased>0',
        **{k: stats([r[k] for r in active]) for k in ('cleanup_ms','visited','erased')}}
    if mode in ('lru', 'lru60000'):
        cap = 86800 if mode == 'lru' else 60000
        result['capacity_audit'] = {'cap':cap, 'frame_end_over_cap':sum(r['roots_after'] > cap for r in maps.values()),
            'pre_cleanup_over_cap_frames':sum(r['roots_before'] > cap for r in maps.values()),
            'max_pre_cleanup_excess_roots':max(r['roots_before']-cap for r in maps.values())}
    result['candidate_rate_sumN_over_sumdt'] = sum(r['kept'] for r in frame_rows)/sum(r['dt'] for r in frame_rows)
    summary[mode] = result

# Only identical source stamps enter controlled pairwise trajectory and time comparisons.
summary['baseline_pairs'] = {}
for mode in MODES[1:]:
    differences = []
    for stamp in sorted(trajectories['baseline'].keys() & trajectories[mode].keys()):
        a, b = trajectories['baseline'][stamp], trajectories[mode][stamp]
        delta = np.array([float(b[k])-float(a[k]) for k in ('x','y','z')])
        yaw = []
        for r in (a,b):
            x,y,z,w = [float(r[k]) for k in ('qx','qy','qz','qw')]
            yaw.append(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
        dyaw = np.degrees(abs(np.arctan2(np.sin(yaw[1]-yaw[0]),np.cos(yaw[1]-yaw[0]))))
        differences.append(dict(source_ns=stamp, xy_m=float(np.linalg.norm(delta[:2])), dz_m=float(delta[2]),
                                absolute_z_m=float(abs(delta[2])), absolute_yaw_deg=float(dyaw)))
    with (ROOT / (mode+'_pose_differences.csv')).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, differences[0].keys()); writer.writeheader(); writer.writerows(differences)
    common = sorted(frames_by_mode['baseline'].keys() & frames_by_mode[mode].keys())
    metrics = ('total_ms','core_ms','downsample_ms','icp_ms','map_ms','cleanup_ms','roots_after','kept')
    rows = [{'stamp':s, **{m+'_'+k:frames_by_mode[m][s][k] for m in ('baseline', mode) for k in metrics}} for s in common]
    with (ROOT / (mode+'_matched_frames.csv')).open('w', newline='') as stream:
        writer=csv.DictWriter(stream, rows[0].keys()); writer.writeheader(); writer.writerows(rows)
    summary['baseline_pairs'][mode] = {'pose_count':len(differences),
        'trajectory_disagreement':{k:stats([r[k] for r in differences]) for k in ('xy_m','dz_m','absolute_z_m','absolute_yaw_deg')},
        'exact_source_frame_count':len(common),
        'timing':{m:{k:stats([frames_by_mode[m][s][k] for s in common]) for k in metrics} for m in ('baseline',mode)}}
# Preserve the original lru86800 comparison when appending another mode.
differences = list(csv.DictReader((ROOT/'lru_pose_differences.csv').open()))
differences = [{k: (int(v) if k == 'source_ns' else float(v)) for k,v in r.items()} for r in differences]
eviction_stamps = [r['stamp'] for r in frames_by_mode['lru'].values() if r['erased'] > 0]
first_eviction = min(eviction_stamps) if eviction_stamps else None
pre_eviction = [r for r in differences if first_eviction is None or r['source_ns']/1e9 < first_eviction]
summary['lru_pre_eviction'] = {'first_erased_source_stamp_s': first_eviction,
    'exact_source_pose_count': len(pre_eviction),
    **{k: stats([r[k] for r in pre_eviction]) for k in ('xy_m','dz_m','absolute_z_m','absolute_yaw_deg')}}
baseline_evictions = [r['stamp'] for r in frames_by_mode['baseline'].values() if r['erased'] > 0]
first_baseline_eviction = min(baseline_evictions) if baseline_evictions else None
summary['lru_pre_eviction']['first_baseline_erased_source_stamp_s'] = first_baseline_eviction
first_either = min(eviction_stamps + baseline_evictions) if eviction_stamps + baseline_evictions else None
pre_either = [r for r in differences if first_either is None or r['source_ns']/1e9 < first_either]
summary['before_either_policy_erases'] = {'exact_source_pose_count':len(pre_either),
    **{k:stats([r[k] for r in pre_either]) for k in ('xy_m','dz_m','absolute_z_m','absolute_yaw_deg')}}
summary['lru_capacity'] = int((ROOT/'lru_capacity.txt').read_text())
summary['interpretation'] = ('Single sequential 300s1x runs, OMP4 and fixed CPU0-3. Source support uses original indexed scan intervals, not best-effort probe clouds. '
    'Source age is latest received simulation clock minus source stamp, not wall latency. Trajectory disagreement is not accuracy. '
    '1m roots at fixed octree depth also change finest leaf resolution; half50 only approximately preserves physical window size. '
    'LRU cap uses maximum baseline frame-end roots; equal root cap does not equate nodes, points, spatial coverage or memory. '
    'Whole-run distributions with unequal coverage are not matched speedups. Sequential heat/load is a confound. '
    'gt100/200/300 counts are meaningful millisecond thresholds only for timing metrics; numeric summary uses the same reducer for all fields.')
(ROOT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))




