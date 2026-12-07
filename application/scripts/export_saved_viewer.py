"""Read frozen artifacts and write one self-contained, read-only browser view."""
from pathlib import Path
import base64
import json
import os
import sqlite3

import numpy as np
import rosbag2_py
import yaml
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message

from outdoor_navigation.terrain_layers import derive_layers

WORKSPACE = Path("/home/zhaolab/outdoor_navigation")
MAP = Path(os.environ.get("FROZEN_MAP", str(WORKSPACE / "maps/rtab_full192_frozen_v3")))
LOCAL = Path(os.environ.get("MAP_LOCAL", str(WORKSPACE / "tests/output/rtab_full192_stack_v3/final_local_map")))
OUTPUT = MAP / "browser"
SURFACE_POINT_LIMIT = 120000  # Display only; original coordinates/files are unchanged.
CLASSES = ["road", "sidewalk", "building", "vegetation", "terrain", "other"]


def read_grid(directory, storage):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    # These saved bags contain a single GridMap topic; keep its final saved message.
    while reader.has_next():
        _, serialized, _ = reader.read_next()
        message = deserialize_message(serialized, GridMap)
    return message


def grid_dataset(message, name, frame, source, derive):
    shape = (message.data[0].layout.dim[1].size, message.data[0].layout.dim[0].size)
    start = (message.outer_start_index, message.inner_start_index)
    layers = {key: np.roll(np.asarray(value.data, dtype=np.float32).reshape(shape, order="F"),
                          (-start[0], -start[1]), axis=(0, 1))
              for key, value in zip(message.layers, message.data)}
    valid = np.isfinite(layers["elevation"])
    if "is_valid" in layers:
        valid &= layers["is_valid"] > 0.5
    if derive:
        layers["slope_rad"], layers["neighbor_height_difference"] = derive_layers(
            layers["elevation"], valid, message.info.resolution)
    # GridMap unwrapped index 0 is the +x/+y corner, not the minimum coordinate.
    x = message.info.pose.position.x + message.info.length_x / 2 - (np.arange(shape[0]) + .5) * message.info.resolution
    y = message.info.pose.position.y + message.info.length_y / 2 - (np.arange(shape[1]) + .5) * message.info.resolution
    xx, yy = np.meshgrid(x, y, indexing="ij")
    fields = ["x", "y", "z"] + list(layers)
    values = np.column_stack([xx[valid], yy[valid], layers["elevation"][valid]] + [v[valid] for v in layers.values()])
    return {"name": name, "frame": frame, "source": source, "fields": fields,
            "count": len(values), "originalCount": int(np.prod(shape)), "stride": 1,
            "resolution": message.info.resolution, "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "finite": {key: int(np.isfinite(value[valid]).sum()) for key, value in layers.items()},
            "data": base64.b64encode(values.astype("<f4").tobytes()).decode()}


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    surface = np.load(MAP / "semantic_surfaces.npz")["points"]
    stride = int(np.ceil(len(surface) / SURFACE_POINT_LIMIT))
    shown = surface[::stride]
    datasets = {"surface": {"name": "RGB-D 语义表面", "frame": "map",
        "source": "semantic_surfaces.npz；优化位姿重摆放的 RGB-D 可见表面，不是完整 LiDAR 地图",
        "fields": ["x", "y", "z"] + CLASSES, "count": len(shown), "originalCount": len(surface), "stride": stride,
        "data": base64.b64encode(shown.astype("<f4").tobytes()).decode()}}
    with (MAP / "global_ground.pcd").open("rb") as stream:
        while stream.readline().strip() != b"DATA binary":
            pass
        ground = np.frombuffer(stream.read(), dtype="<f4").reshape(-1, 3)
    datasets["ground"] = {"name": "RTAB 地面分类点", "frame": "map", "source": "global_ground.pcd；优化后 RTAB 地面分类观测，不是完整 LiDAR 地图或地面真值",
        "fields": ["x", "y", "z"], "count": len(ground), "originalCount": len(ground), "stride": 1,
        "data": base64.b64encode(ground.tobytes()).decode()}
    global_grid = read_grid(MAP / "global_elevation_bag", "sqlite3")
    datasets["global"] = grid_dataset(global_grid, "全局原生高程", "map",
        "grid_map_pcl 原生 global_elevation_bag；坡度/相邻格高度差沿现有 derive_layers 从保存高度重算", True)
    local_grid = read_grid(LOCAL, "mcap")
    datasets["local"] = grid_dataset(local_grid, "局部高程与语义", "odom",
        "final_local_map 最后保存快照；坡度/相邻格高度差沿现有 derive_layers 从保存高度重算", True)
    poses = json.loads((MAP / "semantic_keyframes/optimized_poses.json").read_text())
    database = sqlite3.connect("file:" + str(MAP / "rtabmap.db") + "?mode=ro", uri=True)
    nodes = [{"id": node_id, "stamp": stamp, "label": label,
              "xyz": np.asarray(poses[str(node_id)])[:3, 3].tolist()}
             for node_id, stamp, label in database.execute("SELECT id,stamp,label FROM Node ORDER BY stamp")
             if str(node_id) in poses]
    edges = sorted({(min(a, b), max(a, b), kind) for a, b, kind in database.execute("SELECT from_id,to_id,type FROM Link")
                    if str(a) in poses and str(b) in poses})
    database.close()
    payload = {"version": json.loads((MAP / "version.json").read_text()), "datasets": datasets,
               "nodes": nodes, "edges": edges, "classes": CLASSES,
               "annotations": yaml.safe_load((MAP / "annotations.yaml").read_text())["annotations"]}
    template = (WORKSPACE / "application/viewer/index.html").read_text(encoding="utf-8")
    (OUTPUT / "index.html").write_text(template.replace("__SAVED_MAP_DATA__", json.dumps(payload, ensure_ascii=False, separators=(",", ":"))), encoding="utf-8")
    manifest = {"map_version": payload["version"]["map_version"], "database_sha256": payload["version"]["database_sha256"],
                "display": {key: {k: v for k, v in item.items() if k != "data"} for key, item in datasets.items()},
                "nodes": len(nodes), "unique_edges_by_type": {str(t): sum(e[2] == t for e in edges) for t in sorted({e[2] for e in edges})}}
    (OUTPUT / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    print("Viewer:", OUTPUT / "index.html")


if __name__ == "__main__":
    main()
