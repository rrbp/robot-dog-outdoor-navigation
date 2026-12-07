"""Recover per-scan workload from retained logs; never start ROS or replay data."""
import csv
import json
import os
from pathlib import Path
import re

import numpy as np


ROOT = Path(__file__).parents[1]
RUN = ROOT / 'tests/output/cross_session_480map_300query'
OUT = ROOT / 'tests/output/lio_backlog'
MODE = os.environ.get('LIO_BACKLOG_MODE', 'analyze')
WINDOWS = [(0, 140), (140, 173), (173, 217), (217, 301)]
OUT.mkdir(exist_ok=True)

if MODE == 'analyze':
    odom = np.asarray(json.loads((RUN / 'odometry.json').read_text()))
    origin = odom[0, 0]
    feature_pattern = re.compile(r'Raw feature num:\s*(\d+),\s*downsampled feature num:\s*(\d+)\s*effective feature num:\s*(\d+)\s*average residual:\s*([\d.eE+\-]+)')
    stage_pattern = re.compile(r'\|\s*(DownSample|ICP|updateVoxelMap|Current Total Time)\s*\|\s*([\d.]+)')
    rows, features, stages = [], [], {}

    # One iteration print per StateEstimation iteration; one time table per completed scan.
    for line in (RUN / 'system.log').read_text().splitlines():
        feature = feature_pattern.search(line)
        if feature:
            raw, down, effective, residual = feature.groups()
            features.append((int(raw), int(down), int(effective), float(residual)))
        stage = stage_pattern.search(line)
        if stage:
            name, value = stage.groups()
            stages[name] = float(value)
            if name == 'Current Total Time':
                index = len(rows)
                raw, down, effective, residual = features[-1]
                iterations = len(features)
                rows.append({'scan_index': index, 'source_stamp': odom[index, 0],
                             'source_s': odom[index, 0] - origin,
                             'preprocessed_points': raw, 'downsampled_points': down,
                             'effective_last': effective, 'iterations': iterations,
                             'point_iterations': down * iterations,
                             'residual_last_m': residual,
                             'downsample_s': stages['DownSample'], 'icp_s': stages['ICP'],
                             'map_update_s': stages['updateVoxelMap'], 'core_total_s': stages[name],
                             'icp_us_per_point_iteration': stages['ICP'] * 1e6 / (down * iterations)})
                features = []

    with (OUT / 'frames.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    columns = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    windows = []
    for begin, end in WINDOWS:
        selected = (columns['source_s'] >= begin) & (columns['source_s'] < end)
        counts, frequencies = np.unique(columns['iterations'][selected], return_counts=True)
        windows.append({'source_s': [begin, end], 'count': int(selected.sum()),
                        'medians': {key: float(np.median(values[selected])) for key, values in columns.items()
                                    if key not in ['scan_index', 'source_stamp', 'source_s']},
                        'iteration_histogram': {str(k): int(n) for k, n in zip(counts, frequencies)}})
    scans = list(csv.DictReader((ROOT / 'tests/output/lite3_300s_input/corrected_scans.csv').open()))
    counts, frequencies = np.unique([int(row['point_count']) for row in scans], return_counts=True)
    summary = {'input_log': str(RUN / 'system.log'), 'input_odometry': str(RUN / 'odometry.json'),
               'completed_scan_count': len(rows), 'odometry_count': len(odom),
               'feature_print_count': int(columns['iterations'].sum()), 'windows': windows,
               'overall_stage_seconds': {key: {'mean': float(columns[key].mean()),
                                              'median': float(np.median(columns[key])),
                                              'p95': float(np.percentile(columns[key], 95))}
                                         for key in ['downsample_s', 'icp_s', 'map_update_s', 'core_total_s']},
               'pearson_icp_vs_downsampled': float(np.corrcoef(columns['icp_s'], columns['downsampled_points'])[0, 1]),
               'pearson_icp_vs_point_iterations': float(np.corrcoef(columns['icp_s'], columns['point_iterations'])[0, 1]),
               'pearson_icp_vs_iterations': float(np.corrcoef(columns['icp_s'], columns['iterations'])[0, 1]),
               'source_scan_point_count_histogram': {str(k): int(n) for k, n in zip(counts, frequencies)},
               'interpretation': 'Historical log reduction, not new replay. Raw feature is post stride/blind/deskew, not sensor input. ICP includes StateEstimation and its return copy. Correlation is not a measured internal stage breakdown.'}
    (OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    print(json.dumps(summary, ensure_ascii=False, indent=2))

if MODE == 'plot':
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.rcParams.update({'font.family': 'Microsoft YaHei', 'axes.unicode_minus': False})
    rows = list(csv.DictReader((OUT / 'frames.csv').open()))
    data = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
    summary = json.loads((OUT / 'summary.json').read_text())
    fig, axes = plt.subplots(3, 1, figsize=(12, 10.5), constrained_layout=True)
    t = data['source_s']
    axes[0].plot(t, data['preprocessed_points'] / 1000, lw=.75, color='#a7a9a9', label='去畸变点（已抽样/盲区过滤）')
    axes[0].plot(t, data['downsampled_points'] / 1000, lw=.9, color='#168f9a', label='实际参与配准的降采样点')
    axes[0].set(ylabel='每圈点数 / 千点', title='同一段旧日志：慢路段需要处理的点明显增多')
    axes[1].plot(t, data['core_total_s'] * 1000, lw=.8, color='#222e3d', label='核心总计（不含全部发布/去畸变）')
    axes[1].plot(t, data['icp_s'] * 1000, lw=.8, color='#d86c31', label='ICP：状态估计及结果复制')
    axes[1].plot(t, data['map_update_s'] * 1000, lw=.8, color='#56865d', label='地图更新段')
    axes[1].axhline(100, color='#c74242', ls='--', lw=1, label='1× / 10Hz预算100ms')
    axes[1].axhline(200, color='#9c7c43', ls=':', lw=1, label='本次0.5×预算200ms')
    axes[1].set(ylabel='墙钟耗时 / ms')
    for ax in axes[:2]:
        ax.axvspan(140, 173, color='#f3d187', alpha=.30)
        ax.set(xlabel='从首条LIO输出起的源时间 / s', xlim=(0, 301))
        ax.grid(alpha=.15)
        ax.legend(loc='upper right', fontsize=9, ncol=2)
    colors = ['#899bba', '#db773f', '#3f9999', '#a386af']
    for (begin, end), color in zip(WINDOWS, colors):
        selected = (t >= begin) & (t < end)
        axes[2].scatter(data['point_iterations'][selected] / 1000, data['icp_s'][selected] * 1000,
                        s=5, alpha=.45, color=color, label=f'{begin}–{end}s')
    axes[2].set(xlabel='每圈工作量：降采样点数 × 实际迭代数 / 千次', ylabel='ICP整段墙钟 / ms',
                title=f'点数×迭代数与ICP耗时高度相关：r = {summary["pearson_icp_vs_point_iterations"]:.3f}（观察关联，非内部计时）')
    axes[2].legend(fontsize=9)
    axes[2].grid(alpha=.15)
    fig.suptitle('LIO为什么在部分路段变慢？从已有2970圈日志恢复工作量\n无新回放、无参数修改；阴影为140–173s慢段', fontsize=14)
    fig.savefig(OUT / 'workload.png', dpi=150)
    plt.close(fig)
