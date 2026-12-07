"""Called by export.sh after RTAB pauses and semantic work completes."""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
import json
import shutil
import sqlite3
import sys

import numpy as np
import yaml

source, frozen = Path(sys.argv[1]), Path(sys.argv[2])
semantics, annotations = sys.argv[3] == "true", sys.argv[4] == "true"
with sqlite3.connect("file:" + source.as_posix() + "/rtabmap.db?mode=ro", uri=True) as database:
    with sqlite3.connect(frozen / "rtabmap.db") as snapshot:
        database.backup(snapshot)
shutil.copyfile(source / "extrinsics.yaml", frozen / "extrinsics.yaml")
if annotations:
    document = yaml.safe_load((source / "annotations.yaml").read_text())
    document["map_version"] = frozen.name
    for item in document["annotations"]:
        item["map_version"] = frozen.name
    (frozen / "annotations.yaml").write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
if semantics:
    shutil.copytree(source / "semantic_keyframes", frozen / "semantic_keyframes")
    poses = json.loads((frozen / "semantic_keyframes/optimized_poses.json").read_text())
    batches = []
    for path in (frozen / "semantic_keyframes").glob("*.npz"):
        if path.stem in poses:
            with np.load(path) as record:
                points = record["points"].copy()
                transform = np.asarray(poses[path.stem]) @ record["base_from_camera"]
                points[:, :3] = points[:, :3] @ transform[:3, :3].T + transform[:3, 3]
                batches.append(points)
    np.savez_compressed(frozen / "semantic_surfaces.npz", points=np.concatenate(batches),
                        fields=np.array(["x", "y", "z", "road", "sidewalk", "building", "vegetation", "terrain", "other"]))
manifest = {"map_version": frozen.name, "frozen_utc": datetime.now(timezone.utc).isoformat(),
            "source_map": str(source), "database_sha256": hashlib.file_digest((frozen / "rtabmap.db").open("rb"), "sha256").hexdigest(),
            "frame": "map", "semantics": semantics, "annotations": annotations,
            "terrain": "RTAB optimized ground-classified visible surfaces; not independent terrain truth"}
if semantics:
    manifest["semantic_snapshot"] = json.loads((frozen / "semantic_keyframes/snapshot.json").read_text())
(frozen / "version.json").write_text(json.dumps(manifest, indent=2))
print("Frozen map:", frozen)
