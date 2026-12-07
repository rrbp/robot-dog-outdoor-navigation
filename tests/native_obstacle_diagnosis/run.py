"""One reproducible saved-node diagnosis; no replay, ROS node or DB writes."""
from pathlib import Path
import hashlib
import json
import subprocess

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree

WORKSPACE = Path("/home/zhaolab/outdoor_navigation")
SHARED = WORKSPACE / "tests/output/terrain_sampling/shared"
BASELINE = WORKSPACE / "tests/output/terrain_sampling/grid_coarse/navigation"
HEIGHT_ONE = WORKSPACE / "tests/output/navigation_obstacles/height_1m"
OUTPUT = WORKSPACE / "tests/output/navigation_obstacles/evidence"
SOURCE = WORKSPACE / "tests/native_obstacle_diagnosis"
BUILD = OUTPUT / "build"

OUTPUT.mkdir(parents=True, exist_ok=True)
poses = np.loadtxt(SHARED / "optimized_poses.txt")
xy = poses[:, [6, 10]]
distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
grid_meta = yaml.safe_load((BASELINE / "nav_grid.yaml").read_text())
pixels = cv2.imread(str(BASELINE / "nav_grid.pgm"), cv2.IMREAD_GRAYSCALE)
cells = np.floor((xy - grid_meta["origin"][:2]) / grid_meta["resolution"]).astype(int)
pixel_values = pixels[pixels.shape[0] - 1 - cells[:, 1], cells[:, 0]]
height_meta = yaml.safe_load((HEIGHT_ONE / "nav_grid.yaml").read_text())
height_pixels = cv2.imread(str(HEIGHT_ONE / "nav_grid.pgm"), cv2.IMREAD_GRAYSCALE)
height_cells = np.floor((xy - height_meta["origin"][:2]) / height_meta["resolution"]).astype(int)
height_values = height_pixels[height_pixels.shape[0] - 1 - height_cells[:, 1], height_cells[:, 0]]

# Eight occupied and four free trajectory locations, distributed by traveled
# distance inside each class. A 2 m separation prevents selecting a stopped burst.
selected = []
for pixel, label, count in [(0, "occupied", 8), (254, "free", 4)]:
    candidates = np.flatnonzero(pixel_values == pixel)
    for target in np.linspace(distance[candidates[0]], distance[candidates[-1]], count + 2)[1:-1]:
        ordered = candidates[np.argsort(np.abs(distance[candidates] - target), kind="stable")]
        index = next(int(i) for i in ordered if all(abs(distance[i] - distance[j]) >= 2.0 for j in selected))
        selected.append(index)
selected.sort()
np.savetxt(OUTPUT / "selected_poses.txt", poses[selected], fmt="%.17g", header="id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz")
np.savetxt(OUTPUT / "trajectory.csv", np.c_[poses[:, 0], xy, poses[:, 14], distance, pixel_values, height_values], delimiter=",", header="node_id,map_x,map_y,map_z,trajectory_distance,baseline_pixel,height_1m_pixel", comments="")
selection = [{"node_id": int(poses[i, 0]), "source_stamp": float(poses[i, 1]), "weight": int(poses[i, 2]),
              "map_pose_3x4": poses[i, 3:].reshape(3, 4).tolist(), "trajectory_distance_m": float(distance[i]),
              "baseline_cell": cells[i].tolist(), "baseline_pixel": int(pixel_values[i]),
              "baseline_class": "occupied" if pixel_values[i] == 0 else "free",
              "height_1m_pixel": int(height_values[i]), "height_1m_class": {0: "occupied", 254: "free", 205: "unknown"}[int(height_values[i])]} for i in selected]
(OUTPUT / "selection.json").write_text(json.dumps({
    "method": "8 occupied and 4 free trajectory-node cells; equal traveled-distance targets within each class, nearest candidate, >=2m traveled-distance separation; deterministic stable tie order",
    "optimized_poses_sha256": hashlib.sha256((SHARED / "optimized_poses.txt").read_bytes()).hexdigest(),
    "baseline_pgm_sha256": hashlib.sha256((BASELINE / "nav_grid.pgm").read_bytes()).hexdigest(),
    "height_1m_pgm_sha256": hashlib.sha256((HEIGHT_ONE / "nav_grid.pgm").read_bytes()).hexdigest(),
    "nodes": selection}, indent=2))

# One native execution, one thread, four controlled configurations per node.
with (OUTPUT / "build.log").open("w") as log:
    subprocess.run(["cmake", "-S", str(SOURCE), "-B", str(BUILD), "-DCMAKE_BUILD_TYPE=Release"], check=True, stdout=log, stderr=subprocess.STDOUT)
    subprocess.run(["cmake", "--build", str(BUILD), "-j1"], check=True, stdout=log, stderr=subprocess.STDOUT)
with (OUTPUT / "native.log").open("w") as log:
    subprocess.run([str(BUILD / "diagnose"), str(SHARED / "rtabmap.db"), str(WORKSPACE / "application/config/nav_grid.yaml"), str(OUTPUT / "selected_poses.txt"), str(OUTPUT)], check=True, stdout=log, stderr=subprocess.STDOUT)

# Keep every native output point. Nearest trajectory distance is a geometric
# corridor proxy, not a road polygon or a traversability/segmentation truth label.
points = np.fromfile(OUTPUT / "points.bin", dtype=np.float32).reshape(-1, 11)
trajectory_distance, nearest = cKDTree(xy).query(points[:, 4:6], workers=1)
columns = ["node_id", "sensor", "height_limit", "label", "map_x", "map_y", "map_z", "leveled_base_z", "base_x", "base_y", "base_z"]
np.savez_compressed(OUTPUT / "points.npz", points=points, columns=np.array(columns),
                    trajectory_distance=trajectory_distance.astype(np.float32), nearest_trajectory_node=poses[nearest, 0].astype(np.int32))
(OUTPUT / "points.bin").unlink()
statistics = []
for item in selection:
    for sensor in [0, 1]:
        for height in [0, 1]:
            for label in [0, 1]:
                group = (points[:, 0] == item["node_id"]) & (points[:, 1] == sensor) & (points[:, 2] == height) & (points[:, 3] == label)
                for radius in [None, 1.0, 0.5]:
                    mask = group if radius is None else group & (trajectory_distance <= radius)
                    z = points[mask, 7]
                    statistics.append({"node_id": item["node_id"], "sensor": sensor, "height_limit": height,
                        "label": "ground" if label == 0 else "obstacle", "trajectory_radius_m": radius,
                        "count": int(z.size), "z_below_0": int(np.count_nonzero(z < 0)),
                        "z_0_to_1": int(np.count_nonzero((z >= 0) & (z <= 1))), "z_above_1": int(np.count_nonzero(z > 1)),
                        "z_quantiles_05_50_95": np.quantile(z, [.05, .5, .95]).tolist() if z.size else None})
(OUTPUT / "summary.json").write_text(json.dumps({
    "source_database": str(SHARED / "rtabmap.db"), "read_only_database": True, "native_threads": 1,
    "config_sha256": hashlib.sha256((WORKSPACE / "application/config/nav_grid.yaml").read_bytes()).hexdigest(),
    "points": int(len(points)), "sensor_labels": {"0": "LiDAR", "1": "RGB-D"}, "point_labels": {"0": "ground", "1": "obstacle", "2": "empty"},
    "height_frame": "leveled body IMU origin: roll/pitch applied, map translation excluded; 1m is not 1m above terrain",
    "sampling": "all native output cells, no point subsampling; repeated observations are not unique world points",
    "limitations": ["trajectory distance is proximity to saved optimized-node XY, not a road-width truth label", "candidate camera optical extrinsics remain unaccepted", "native classifications are not semantic ground truth", "native flat-cluster intermediates instrumented only for node707 LiDAR and node2085 RGB-D at height0"],
    "statistics": statistics}, indent=2))
print(json.dumps({"nodes": [item["node_id"] for item in selection], "points": int(len(points)), "output": str(OUTPUT)}))
