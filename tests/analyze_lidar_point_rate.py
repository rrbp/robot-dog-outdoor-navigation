"""Count source-time point demand from old LIO logs and 3 x 1s decoded samples."""
import csv
import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).parents[1]
OUT = ROOT / 'tests/output/lio_backlog'
INPUT = ROOT / 'tests/output/lite3_300s_input'
SAMPLE_WINDOWS = [(60, 61), (150, 151), (250, 251)]
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])

frames = list(csv.DictReader((OUT / 'frames.csv').open()))
data = {key: np.array([float(row[key]) for row in frames]) for key in frames[0]}
dt = np.diff(data['source_stamp'])
windows = []
# Assign each count to its preceding source interval; omit the first unbounded interval.
for begin, end in [(0, 140), (140, 173), (173, 217), (217, 301)]:
    selected = (data['source_s'][1:] >= begin) & (data['source_s'][1:] < end)
    duration = dt[selected].sum()
    windows.append({'source_s': [begin, end], 'scan_count': int(selected.sum()),
                    'interval_duration_s': float(duration), 'source_hz': float(selected.sum() / duration),
                    'points_per_source_second': {key: float(data[key][1:][selected].sum() / duration)
                                                for key in ['preprocessed_points', 'downsampled_points',
                                                            'effective_last', 'point_iterations']}})

scans = list(csv.DictReader((INPUT / 'corrected_scans.csv').open()))
ends = np.array([int(row['end_utc_ns']) for row in scans], dtype=np.int64)
rows, samples = [], []
for begin, end in SAMPLE_WINDOWS:
    selected = np.flatnonzero((data['source_s'] >= begin) & (data['source_s'] < end))
    frame_rows = []
    source_indices = []
    for index in selected:
        stamp = int(round(data['source_stamp'][index] * 1e9))
        near = np.searchsorted(ends, stamp)
        scan_index = min([near - 1, near], key=lambda i: abs(int(ends[i]) - stamp))
        source_indices.append(scan_index)
        scan = scans[scan_index]
        points = np.fromfile(INPUT / 'decoded' / scan['path'], dtype=POINT_DTYPE)
        range_squared = points['x'] ** 2 + points['y'] ** 2 + points['z'] ** 2
        # "Nonzero" is an observed coordinate criterion, not a ground-truth validity label.
        nonzero = range_squared > 0
        outside_blind = range_squared >= .5 ** 2
        row = {'source_window_begin_s': begin, 'lio_scan_index': int(index),
               'source_scan_index': int(scan['frame_index']), 'message_points': len(points),
               'nonzero_points': int(nonzero.sum()), 'outside_05m_points': int(outside_blind.sum()),
               'stride2_outside_05m_points': int(outside_blind[::2].sum()),
               'logged_preprocessed_points': int(data['preprocessed_points'][index]),
               'matching_points': int(data['downsampled_points'][index]),
               'source_end_difference_us': (int(ends[scan_index]) - stamp) / 1000}
        rows.append(row)
        frame_rows.append(row)
    duration = (int(ends[source_indices[-1]]) - int(ends[source_indices[0] - 1])) * 1e-9
    samples.append({'source_s': [begin, end], 'sampled_scan_count': len(selected),
                    'covered_scan_intervals_s': duration,
                    'points_per_source_second': {key: sum(row[key] for row in frame_rows) / duration
                                                for key in ['message_points', 'nonzero_points',
                                                            'outside_05m_points', 'stride2_outside_05m_points',
                                                            'matching_points']},
                    'stride2_count_minus_logged_max_abs': max(abs(row['stride2_outside_05m_points'] -
                                                                 row['logged_preprocessed_points'])
                                                             for row in frame_rows)})

with (OUT / 'point_rate_samples.csv').open('w', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
summary = {'source_hz': float((len(frames) - 1) / (data['source_stamp'][-1] - data['source_stamp'][0])),
           'point_rate_timebase': 'Source-time demand at native speed, not the 0.5x replay wall-clock rate.',
           'whole_window_log_rates': windows, 'decoded_sample_rates': samples,
           'limitations': 'Only 3x1s decoded samples; nonzero/range counts are not statistical inlier accuracy. Do not extrapolate these samples to every scene. Paper actual filtered counts and return modes remain undisclosed.'}
(OUT / 'point_rate.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
print(json.dumps(summary, ensure_ascii=False, indent=2))
