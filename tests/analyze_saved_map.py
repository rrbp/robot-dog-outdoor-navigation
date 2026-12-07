"""Summarize actual saved database/semantic/grid artifacts, without claiming accuracy."""
from collections import Counter
from pathlib import Path
import hashlib
import json
import os
import sqlite3

import numpy as np
import yaml


directory = Path(os.environ["MAP_DIRECTORY"])
connection = sqlite3.connect("file:" + str(directory / "rtabmap.db") + "?mode=ro", uri=True)
nodes = connection.execute("select id,weight,label,stamp from Node order by id").fetchall()
links = connection.execute("select type,count(*) from Link group by type").fetchall()
snapshot = json.loads((directory / "semantic_keyframes/snapshot.json").read_text())
pose_file = directory / "semantic_keyframes/optimized_poses.json"
poses = json.loads(pose_file.read_text())
stored_ids = sorted(int(path.stem) for path in (directory / "semantic_keyframes").glob("*.npz"))
annotations = yaml.safe_load((directory / "annotations.yaml").read_text())
point_counts, probability_errors, semantic_stamps = [], [], []
for node_id in snapshot["node_ids"]:
    with np.load(directory / "semantic_keyframes" / f"{node_id}.npz") as record:
        points = record["points"]
        point_counts.append(len(points))
        probability_errors.append(float(np.abs(points[:, 3:].sum(axis=1) - 1).max()))
        semantic_stamps.append(int(record["stamp_ns"]))
with np.load(directory / "semantic_surfaces.npz") as record:
    global_semantic_points = len(record["points"])
with np.load(directory / "rtab_ground_points.npz") as record:
    ground_points = len(record["xyz"])
result = {
    "directory": str(directory), "database_node_rows": len(nodes),
    "database_weight_counts": dict(Counter(row[1] for row in nodes)), "database_link_type_rows": dict(links),
    "database_labels": [{"node_id": row[0], "label": row[2]} for row in nodes if row[2]],
    "database_stamp_range": [nodes[0][3], nodes[-1][3]],
    "database_sha256": hashlib.file_digest((directory / "rtabmap.db").open("rb"), "sha256").hexdigest(),
    "snapshot_node_count": len(snapshot["node_ids"]), "stored_semantic_ids": stored_ids,
    "snapshot_missing_records": sorted(set(snapshot["node_ids"]) - set(stored_ids)),
    "snapshot_graph_sha256": snapshot["graph_sha256"], "pose_file_sha256": hashlib.sha256(pose_file.read_bytes()).hexdigest(),
    "pose_count": len(poses), "semantic_points_per_frame_min_max": [min(point_counts), max(point_counts)],
    "probability_sum_max_abs_error": max(probability_errors), "semantic_stamp_range_ns": [min(semantic_stamps), max(semantic_stamps)],
    "global_semantic_points": global_semantic_points, "rtab_ground_points": ground_points,
    "annotation_versions": [annotations["map_version"]] + [item["map_version"] for item in annotations["annotations"]],
    "annotations": annotations["annotations"],
    "native_global": json.loads((directory / "native_global_summary.json").read_text()),
    "interpretation": "Saved-data replay, test-only unconfirmed optical extrinsics; no independent accuracy ground truth."
}
(directory / "artifact_summary.json").write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))
