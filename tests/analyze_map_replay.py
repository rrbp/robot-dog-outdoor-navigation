"""Summarize actual replay coverage, accepted matches and optimized pose changes."""
from pathlib import Path
import csv
import json
import os

import numpy as np


output = Path(os.environ["MAP_RUN_OUTPUT"])
odometry = np.asarray(json.loads((output / "odometry.json").read_text()))
with Path(os.environ.get("MAP_SCANS", "tests/output/outdoor_walk01_full_v2/decoded/scans.csv")).open() as stream:
    source_rows = list(csv.DictReader(stream))
source_end = np.array([int(row["end_utc_ns"]) for row in source_rows], dtype=np.int64)
odom_ns = np.rint(odometry[:, 0] * 1e9).astype(np.int64)
# LIO stamps its last retained point, a few microseconds before the full scan's
# last point; match to the first source scan whose complete end is not earlier.
source_indices = np.searchsorted(source_end, odom_ns)
info = json.loads((output / "info.json").read_text())
graphs = json.loads((output / "graphs.json").read_text())
total_ms = np.array([row["stats"]["Timing/Total/ms"] for row in info])
loop_changes = []
graph_stamps = np.array([row["stamp"] for row in graphs])
for observation in info:
    if observation["loop_closure_id"] > 0:
        index = int(np.argmin(np.abs(graph_stamps - observation["stamp"])))
        before = dict(zip(graphs[index - 1]["ids"], graphs[index - 1]["positions"]))
        after = dict(zip(graphs[index]["ids"], graphs[index]["positions"]))
        moved = [(node_id, float(np.linalg.norm(np.array(after[node_id]) - before[node_id])))
                 for node_id in before.keys() & after.keys()]
        node_id, distance = max(moved, key=lambda item: item[1])
        loop_changes.append({"stamp": observation["stamp"], "ref_id": observation["ref_id"],
                             "accepted_history_id": observation["loop_closure_id"],
                             "graph_stamp_difference_s": float(graph_stamps[index] - observation["stamp"]),
                             "largest_changed_existing_node": node_id, "position_change_m": distance})
counter_rows = [line.split("input_counts ", 1)[1] for line in (output / "system.log").read_text().splitlines()
                if "input_counts " in line]
native_text, publish_text = counter_rows[-1].split(" publish_counts ")
summary = {
    "odom_count": len(odometry), "source_scan_count": len(source_rows),
    "matched_source_index_first_last": [int(source_indices[0]), int(source_indices[-1])],
    "missing_source_indices_between_first_last": sorted(set(range(int(source_indices[0]), int(source_indices[-1]) + 1)) - set(source_indices.tolist())),
    "duplicate_source_matches": int(len(source_indices) - len(set(source_indices.tolist()))),
    "source_end_minus_lio_stamp_us_min": ((source_end[source_indices] - odom_ns) / 1000).min().item(),
    "source_end_minus_lio_stamp_us_max": ((source_end[source_indices] - odom_ns) / 1000).max().item(),
    "odom_utc_first_last": odometry[[0, -1], 0].tolist(),
    "odom_interval_s_min_median_max": [float(fn(np.diff(odometry[:, 0]))) for fn in [np.min, np.median, np.max]],
    "rtab_info_count": len(info), "rtab_info_utc_first_last": [info[0]["stamp"], info[-1]["stamp"]],
    "rtab_internal_total_ms_min_median_p95_max": [float(np.min(total_ms)), float(np.median(total_ms)),
                                                float(np.percentile(total_ms, 95)), float(np.max(total_ms))],
    "accepted_visual_loop_pose_changes": loop_changes,
    "last_native_input_counters": json.loads(native_text), "last_native_publish_counters": json.loads(publish_text),
    "interpretation": "Counts/timing describe this recorded-data software run. Startup scans before the first output are separate from gaps after initialization; no geometry accuracy claim."
}
(output / "analysis.json").write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
