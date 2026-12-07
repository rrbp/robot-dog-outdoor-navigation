"""Explain the 500 s freshness transient from existing logs; no new replay."""
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

OUT = Path(__file__).resolve().parents[1] / 'output/raw_720_20261113/lio_only_streaming'
WINDOW = (480, 512)
raw = json.loads((OUT / 'raw_replay.json').read_text())
start, wall = raw['source_start_ns'], raw['wall_start_mono_ns']


def fields(line):
    values = dict(re.findall(r'(\w+)=(-?\d+(?:\.\d+)?)', line))
    stamp = values.pop('stamp')
    sec, frac = stamp.split('.')
    return dict(source_ns=int(sec) * 10**9 + int(frac.ljust(9, '0')),
                **{key: float(value) for key, value in values.items()})


records = []
for line in (OUT / 'lio.log').read_text().splitlines():
    if '[LIO_ADAPTIVE]' in line:
        current, iterations = fields(line), []
    elif 'Raw feature num:' in line:
        match = re.search(r'effective feature num: (\d+) average residual: (\S+)', line)
        iterations.append((int(match[1]), float(match[2])))
    elif '[LIO_FRAME]' in line:
        current.update(fields(line))
        current.update(iterations=len(iterations), effective=iterations[-1][0], residual=iterations[-1][1])
    elif '[LIO_MAP]' in line:
        current.update(fields(line))
        records.append(current.copy())

f = pd.DataFrame(records)
odom = pd.read_csv(OUT / 'backlog/odom.csv', usecols=[
    'source_ns', 'recv_monotonic_ns', 'latest_clock_ns', 'source_age_s'])
# Text printf and ROS seconds-to-stamp conversion can differ at nanosecond rounding.
assert len(f) == len(odom)
assert np.max(np.abs(f.source_ns.to_numpy() - odom.source_ns.to_numpy())) <= 1000
f['t'] = (f.source_ns - start) / 1e9
f['age_ms'] = odom.source_age_s * 1000
f['wall_age_ms'] = (odom.recv_monotonic_ns - wall - odom.source_ns + start) / 1e6
f['output_interval_ms'] = odom.recv_monotonic_ns.diff() / 1e6
f['source_interval_ms'] = odom.source_ns.diff() / 1e6

# Odometry is published BEFORE map insertion/LRU/dense-cloud publication.
# Approximate the timed prefix/suffix around publication, then subtract from
# inter-output arrival intervals. Residual includes untimed work, idle/sync waits,
# and DDS/observer jitter; it is NOT a direct measurement of IMU processing.
f['prefix_to_odom_ms'] = f.core_ms - f.map_ms
f['suffix_after_odom_ms'] = f.total_ms - f.prefix_to_odom_ms
f['unlogged_gap_proxy_ms'] = (f.output_interval_ms - f.suffix_after_odom_ms.shift()
                            - f.prefix_to_odom_ms)
f.to_csv(OUT / 'frame_details.csv', index=False)

cloud = pd.read_csv(OUT / 'backlog/input.csv')
cloud['t'] = (cloud.source_ns - start) / 1e9
cloud['age_ms'] = cloud.source_age_s * 1000
imu = pd.read_csv(OUT / 'imu_input.csv', usecols=['receive_ns', 'schedule_lateness_ns'])
imu['t'] = (imu.receive_ns - start) / 1e9
system = pd.read_csv(OUT / 'system_resources.csv')
system['t'] = (system.monotonic_ns - wall) / 1e9

windows = []
columns = ['total_ms', 'icp_ms', 'map_ms', 'cleanup_ms', 'input', 'kept',
           'iterations', 'effective', 'residual', 'leaf', 'erased', 'age_ms',
           'wall_age_ms', 'output_interval_ms', 'source_interval_ms', 'unlogged_gap_proxy_ms']
for a, b in [(0, 721), (470, 480), (480, 490), (490, 495), (495, 500),
             (500, 504), (502, 503), (504, 510), (510, 520)]:
    selected = f[f.t.between(a, b, inclusive='left')]
    inputs = cloud[cloud.t.between(a, b, inclusive='left')]
    inertial = imu[imu.t.between(a, b, inclusive='left')]
    machine = system[system.t.between(a, b, inclusive='left')]
    windows.append(dict(
        source_seconds=[a, b], frames=len(selected),
        mean=selected[columns].mean().to_dict(), max=selected[columns].max().to_dict(),
        observed_lidar_clouds=len(inputs), lidar_scan_start_age_ms_mean=float(inputs.age_ms.mean()),
        lidar_scan_start_age_ms_max=float(inputs.age_ms.max()),
        imu_max_dispatch_lateness_ms=float(inertial.schedule_lateness_ns.max() / 1e6),
        system_cpu_percent_mean=float(machine.cpu_percent_all_cores.mean()),
        system_cpu_percent_max=float(machine.cpu_percent_all_cores.max()),
        swap_used_mib_max=float(machine.swap_used_mib.max())))

peak = f.loc[f.age_ms.idxmax()]
summary = dict(
    observed_windows=windows,
    iterations_histogram={int(key): int(value) for key, value in f.iterations.value_counts().sort_index().items()},
    fraction_at_5_iterations=float((f.iterations == 5).mean()),
    peak_source_seconds=float(peak.t), peak_reported_age_ms=float(peak.age_ms),
    peak_monotonic_reconstructed_age_ms=float(peak.wall_age_ms),
    span_above_100ms_near_500s=float(f.loc[(f.age_ms > 100) & f.t.between(*WINDOW), 't'].max()
                                   - f.loc[(f.age_ms > 100) & f.t.between(*WINDOW), 't'].min()),
    native_error_replay_elapsed_s=[x['replay_elapsed_s'] for x in json.loads((OUT / 'summary.json').read_text())['native_errors']],
    interpretation={
        'established': 'Input observation age stays flat while matching/map work and output cadence rise; temporary downstream backlog recovers.',
        'not_full_service_time': 'LIO_FRAME starts in handleLIO after callbacks/preprocessing and processImu; odometry publishes before map work.',
        'remaining_uncertainty': 'No in-function profile separates search, per-point matrices, lock contention, CPU frequency or scheduler delays.',
        'unlogged_gap_proxy': 'Inter-odom arrival minus previous timed suffix and current timed prefix; contains scheduling/observer jitter and idle waits.',
        'cloud_age': 'Uses scan START; odometry uses scan END. Compare changes, not absolute age between the topics.',
        'cloud_observer': 'BEST_EFFORT observations are incomplete; absence from this CSV is not an SDK packet loss.',
        'isolation': 'Some brief read-only SDK introspection occurred during the original run; no per-thread/frequency trace was collected. Do not claim a hardware-isolated benchmark.',
    })
(OUT / 'spike_analysis.json').write_text(json.dumps(summary, indent=2) + '\n')

plt.style.use('seaborn-v0_8-whitegrid')
fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=True, layout='constrained')
view, incoming = f[f.t.between(*WINDOW)], cloud[cloud.t.between(*WINDOW)]
ax[0].plot(view.t, view.age_ms, color='#bc4a2d', label='Odometry age (scan end)')
ax[0].plot(incoming.t, incoming.age_ms, '.', ms=3, color='#297c8f', label='LiDAR input age (scan start)')
ax[0].set(ylabel='Source age (ms)', title='720 s LIO-only: the transient near 500 s')
ax[0].legend(loc='upper left')
for name, label, color in [('total_ms', 'handleLIO total (not full service)', '#234d80'),
                            ('icp_ms', 'Matching + iterated filter', '#0a9991'),
                            ('map_ms', 'Map insertion/covariance update', '#b87a27'),
                            ('cleanup_ms', 'LRU eviction', '#955e9c')]:
    ax[1].plot(view.t, view[name], lw=1, color=color, label=label)
ax[1].axhline(100, color='grey', ls='--', lw=.8)
ax[1].set_ylabel('Stage time (ms)')
ax[1].legend(ncols=2, loc='upper left')
ax[2].plot(view.t, view.output_interval_ms, lw=.7, label='Observed odometry output interval')
ax[2].plot(view.t, view.source_interval_ms, color='black', ls='--', lw=.8, label='Input scan-source interval')
ax[2].plot(view.t, view.unlogged_gap_proxy_ms, color='#ac5d33', lw=.8, label='Untimed-gap proxy (includes jitter / waits)')
ax[2].set_ylabel('Interval (ms)')
ax[2].legend(loc='upper left')
ax[3].plot(view.t, view.input, label='After stride/blind filter, before spatial sampling', color='#326b98')
ax[3].plot(view.t, view.kept, label='After spatial sampling', color='#6e974c')
ax[3].axhline(6000, color='grey', ls='--', lw=.8, label='Approximate target per 100 ms')
ax[3].set(xlabel='Source elapsed (s)', ylabel='Points per scan', xlim=WINDOW)
ax[3].legend(loc='upper left')
for axis in ax:
    axis.axvspan(495, 503.1, color='#cba17e', alpha=.12)
    axis.get_legend().get_frame().set_visible(True)
    axis.get_legend().get_frame().set_facecolor('white')
    axis.get_legend().get_frame().set_alpha(.95)
fig.savefig(OUT / 'spike_500s.png', dpi=150)
plt.close(fig)
print(json.dumps({key: summary[key] for key in ['iterations_histogram', 'fraction_at_5_iterations',
                 'peak_source_seconds', 'peak_reported_age_ms']}, indent=2))
for item in windows:
    if item['source_seconds'] in [[495, 500], [500, 504], [502, 503]]:
        print(json.dumps(item, indent=2))
