"""Match the completed query's LIO output to the corrected source scan index."""
from pathlib import Path
import csv
import json

import numpy as np


ROOT = Path('/home/zhaolab/outdoor_navigation')
OUTPUT = ROOT / 'tests/output/cross_session_480map_300query'
SCANS = ROOT / 'tests/output/lite3_300s_input/corrected_scans.csv'

with SCANS.open() as stream:
    source = list(csv.DictReader(stream))
odometry = np.asarray(json.loads((OUTPUT / 'odometry.json').read_text()))
source_end = np.asarray([int(row['end_utc_ns']) for row in source], dtype=np.int64)
stamp_ns = np.rint(odometry[:, 0] * 1e9).astype(np.int64)
# Output time is the final retained point, slightly before the full scan's end.
indices = np.searchsorted(source_end, stamp_ns)
result = {
    'source_index': str(SCANS), 'source_scan_count': len(source), 'odom_count': len(odometry),
    'matched_source_index_first_last': [int(indices[0]), int(indices[-1])],
    'missing_source_indices_between_first_last': sorted(set(range(int(indices[0]), int(indices[-1]) + 1)) - set(indices.tolist())),
    'duplicate_source_matches': len(indices) - len(set(indices.tolist())),
    'unmatched_prefix_indices': list(range(int(indices[0]))),
    'unmatched_tail_indices': list(range(int(indices[-1]) + 1, len(source))),
    'source_end_minus_lio_stamp_us_min_max': [float(value) for value in [
        (source_end[indices] - stamp_ns).min() / 1000, (source_end[indices] - stamp_ns).max() / 1000]],
    'odom_utc_first_last': odometry[[0, -1], 0].tolist(),
    'odom_interval_s_min_median_max': [float(fn(np.diff(odometry[:, 0]))) for fn in [np.min, np.median, np.max]],
    'matched_source_indices': indices.tolist(),
    'interpretation': 'Startup prefix and retained source tail are distinct from missing scans after initialization. No trajectory accuracy claim.'}
(OUTPUT / 'capture_coverage.json').write_text(json.dumps(result, indent=2))
print(json.dumps({key: value for key, value in result.items() if key != 'matched_source_indices'}, indent=2))
