"""Plot retained offline evidence; no replay, ROS connection or truth claim."""
import csv
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).parents[1] / 'output/adaptive_lio'
if os.name == 'nt':
    plt.rcParams['font.family'] = 'Microsoft YaHei'
plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.25})
colors = {'fixed': '#c06432', 'adaptive': '#2368ae'}
fig, axes = plt.subplots(3, 2, figsize=(15, 12), constrained_layout=True)

for mode in ('fixed', 'adaptive'):
    folder = ROOT / mode
    frames = list(csv.DictReader((folder / 'frames.csv').open()))
    odom = list(csv.DictReader((folder / 'odom.csv').open()))
    process = list(csv.DictReader((folder / 'process.csv').open()))
    stamp = np.array([float(row['stamp']) for row in frames])
    t = stamp - stamp[0]
    n = np.array([float(row['kept']) if row['kept'] else np.nan for row in frames])
    # Fixed first-frame span is unknown; adaptive uses its recorded native span.
    dt = np.array([float(row['dt']) if row['dt'] else np.nan for row in frames]) if mode == 'adaptive' else np.r_[np.nan, np.diff(stamp)]
    axes[0, 0].plot(t, n / dt, color=colors[mode], alpha=0.7, lw=0.8, label=mode)
    axes[0, 1].plot(t, [float(row['total_ms']) for row in frames], color=colors[mode], lw=0.8, label=mode + ' handleLIO')
    axes[0, 1].plot(t, [float(row['core_ms']) for row in frames], color=colors[mode], ls='--', lw=0.8, label=mode + ' core')
    if odom:
        source = np.array([int(row['source_ns']) for row in odom], dtype=np.int64)
        axes[1, 0].plot((source - int(round(stamp[0] * 1e9))) / 1e9,
                        [float(row['source_age_s']) if int(row['latest_clock_ns']) else np.nan for row in odom],
                        color=colors[mode], lw=0.9, label=mode)
        axes[1, 1].plot([float(row['x']) for row in odom], [float(row['y']) for row in odom],
                        color=colors[mode], lw=0.9, label=mode)
        axes[1, 1].scatter(float(odom[0]['x']), float(odom[0]['y']), color=colors[mode], marker='o', s=20)
    wall = np.array([int(row['wall_ns']) for row in process], dtype=np.int64)
    axes[2, 1].plot((wall - wall[0]) / 1e9, [float(row['rss_kib']) / 1024 for row in process],
                    color=colors[mode], lw=1, label=mode + ' LIO PID')

differences = list(csv.DictReader((ROOT / 'matched_pose_differences.csv').open()))
if differences:
    source = np.array([int(row['source_ns']) for row in differences], dtype=np.int64)
    axes[2, 0].plot((source - source[0]) / 1e9, [float(row['xy_m']) for row in differences], label='XY', lw=1)
    axes[2, 0].plot((source - source[0]) / 1e9, [float(row['xyz_m']) for row in differences], label='3D', lw=1)

axes[0, 0].axhline(60000, color='black', ls='--', lw=1, label='60k feedback target (not cap)')
axes[0, 1].axhline(100, color='black', ls=':', lw=1, label='100 ms reference')
titles = ['Registration candidates / native source span', 'Native processing duration',
          'Observed odom source backlog', 'Uncorrected LIO trajectories (no loop closure)',
          'Exact-source-stamp trajectory disagreement', 'Resident memory of LIO process only']
xlabels = ['Source seconds from first diagnostic frame', 'Source seconds from first diagnostic frame',
           'Source seconds from first diagnostic frame', 'X (m)',
           'Source seconds from first common odom', 'Wall seconds from first process sample']
ylabels = ['Candidates / source second', 'Milliseconds', 'Latest received /clock − odom source (s)',
           'Y (m)', 'Position difference (m), not truth error', 'RSS (MiB)']
for ax, title, xlabel, ylabel in zip(axes.flat, titles, xlabels, ylabels):
    ax.set(title=title, xlabel=xlabel, ylabel=ylabel)
    ax.legend(fontsize=8)
axes[1, 1].set_aspect('equal', adjustable='datalim')
fig.suptitle('Saved 300s input · 1× LIO-only · fixed 0.1 m vs adaptive 60k/source-s\n'
             'Source stamps: odom = final preprocessed point; input header = scan start. No trajectory ground truth.', fontsize=13)
fig.supxlabel('handleLIO includes dense cloud publication; excludes processImu / ROS callbacks. '
               'Observed clock backlog is not wall latency; best-effort cloud counts do not establish completeness.', fontsize=9)
fig.savefig(ROOT / 'comparison.png', dpi=170)
plt.close(fig)
