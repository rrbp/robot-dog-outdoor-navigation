"""Bind the derived DB graph, describe the navigation package, and draw its preview."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from PIL import Image
import yaml

SHARED, OUTPUT, BINDER = map(Path, sys.argv[1:4])
database = SHARED / "rtabmap.db"
poses = SHARED / "optimized_poses.txt"
configuration = OUTPUT / "config/rtabmap_b.yaml"
extrinsics = SHARED / "extrinsics.yaml"
nav_configuration = OUTPUT / "config/nav_grid.yaml"

# The cached optimized poses are derived data, not observations or graph edges.
# Native RTAB startup must read the same poses that placed this navigation grid.
with database.open("rb") as stream:
    before_hash = hashlib.file_digest(stream, "sha256").hexdigest()
subprocess.run([str(BINDER), str(database), str(poses), str(OUTPUT / "graph_binding.json")], check=True)
with database.open("rb") as stream:
    database_hash = hashlib.file_digest(stream, "sha256").hexdigest()
binding = json.loads((OUTPUT / "graph_binding.json").read_text())
binding.update({"database_sha256_before": before_hash, "database_sha256_after": database_hash,
                "scope": "Only the derived shared database optimized-pose cache; original captures, Node/Link/Data/Word are unchanged."})
(OUTPUT / "graph_binding.json").write_text(json.dumps(binding, indent=2))

# Relative paths are resolved against map_meta.yaml, never the launch working directory.
graph_hash = hashlib.sha256(poses.read_bytes()).hexdigest()
map_hash = hashlib.sha256((OUTPUT / "nav_grid.pgm").read_bytes()).hexdigest()
grid = yaml.safe_load((OUTPUT / "nav_grid.yaml").read_text())
native = json.loads((OUTPUT / "native_nav_metrics.json").read_text())
local_parameters = native["native_parameters"]["local"]
global_parameters = native["native_parameters"]["global"]
depth_stride = int(local_parameters["Grid/DepthDecimation"])
ground_angle = float(local_parameters["Grid/MaxGroundAngle"])
meta = {
    "bundle_schema": "outdoor_navigation.map_bundle.v1",
    "map_version": f"{OUTPUT.name}_{graph_hash[:10]}_{map_hash[:10]}",
    "frame": "map", "frame_id": "map", "units": "m",
    "resolution": grid["resolution"], "nominal_resolution_m": float(global_parameters["Grid/CellSize"]),
    "nav_grid": "nav_grid.yaml", "nav_grid_image": "nav_grid.pgm",
    "annotations": "annotations/annotations.yaml", "semantic_places": "semantic_places.json",
    "navigation_contract": "Named geometry; grid navigation requires explicit arrival position and yaw in annotations.yaml.",
    "source_database": os.path.relpath(database, OUTPUT),
    "optimized_poses": os.path.relpath(poses, OUTPUT),
    "extrinsics": os.path.relpath(extrinsics, OUTPUT),
    "rtabmap_config": os.path.relpath(configuration, OUTPUT),
    "optimized_graph_sha256": graph_hash, "source_database_sha256": database_hash,
    "nav_grid_image_sha256": map_hash,
    "nav_grid_yaml_sha256": hashlib.sha256((OUTPUT / "nav_grid.yaml").read_bytes()).hexdigest(),
    "extrinsics_sha256": hashlib.sha256(extrinsics.read_bytes()).hexdigest(),
    "rtabmap_config_sha256": hashlib.sha256(configuration.read_bytes()).hexdigest(),
    "graph_binding": "graph_binding.json", "native_metrics": "native_nav_metrics.json",
    "source_node_count": native["nodes"], "intermediate_node_count": native["intermediate_nodes"],
    "normal_node_count": native["nodes"] - native["intermediate_nodes"],
    "depth_stride": depth_stride, "max_ground_angle_degrees": ground_angle,
    "local_cell_size_m": native["local_cell_size_m"], "normal_visual_rate_hz": 1.0,
    "global_fusion_parameters": {key: value for key, value in global_parameters.items() if key.startswith("GridGlobal/")},
    "nav_grid_config": os.path.relpath(nav_configuration, OUTPUT),
    "nav_grid_config_sha256": hashlib.sha256(nav_configuration.read_bytes()).hexdigest(),
    "policy": native["policy"],
    "scope": "Static occupancy map and localization inputs only; no route graph, places, live obstacles, goals or motion.",
    "limitations": native["limitations"],
    "runtime_acceptance": "Pending the authorized offline held-out localization acceptance; no robot-motion or safety validation.",
}
(OUTPUT / "map_meta.yaml").write_text(yaml.safe_dump(meta, sort_keys=False))

# PGM rows run downward from maximum Y. World axes and the source trajectory
# use map coordinates; the orange line is recorded motion, not a planned route.
pixels = np.asarray(Image.open(OUTPUT / "nav_grid.pgm"))
display = np.zeros(pixels.shape, dtype=np.uint8)
display[pixels == 254] = 1
display[pixels == 0] = 2
height, width = pixels.shape
x, y, yaw = grid["origin"]
resolution = grid["resolution"]
graph = json.loads((SHARED / "optimized_poses.json").read_text())
trajectory = np.asarray([np.asarray(node["map_from_base_link"])[:2, 3]
                         for node in graph["nodes"] if node["weight"] >= 0])
colors = ["#d8dce0", "#ffffff", "#272c33"]
fig, ax = plt.subplots(figsize=(11, 11))
ax.imshow(display, origin="upper", extent=[x, x + width * resolution, y, y + height * resolution],
          interpolation="nearest", cmap=ListedColormap(colors), vmin=0, vmax=2)
ax.plot(trajectory[:, 0], trajectory[:, 1], color="#e58b25", linewidth=0.7, alpha=0.85)
ax.set_aspect("equal")
ax.set_xlabel("Map X (m)")
ax.set_ylabel("Map Y (m)")
ax.set_title(f"Static navigation grid | depth stride {depth_stride} | ground gate {ground_angle:g} deg | {resolution:.2f} m cells\n"
             "Ground-supported free / observed obstacle / unknown; no footprint inflation")
ax.legend(handles=[Patch(facecolor=colors[1], edgecolor="gray", label="Free evidence"),
                   Patch(facecolor=colors[2], label="Obstacle evidence"),
                   Patch(facecolor=colors[0], label="Unknown"),
                   Line2D([0], [0], color="#e58b25", label="Recorded trajectory (not a route)")],
          loc="upper right", fontsize=8)
fig.text(0.5, 0.01, "Not a robot-safety or connectivity validation. No ray-free inference, inpainting or vehicle removal.",
         ha="center", fontsize=9)
fig.tight_layout(rect=[0, 0.025, 1, 1])
fig.savefig(OUTPUT / "nav_grid_preview.png", dpi=180)
plt.close(fig)
print(json.dumps({"map_meta": str(OUTPUT / "map_meta.yaml"), "map_version": meta["map_version"],
                  "free_cells": native["free_cells"], "occupied_cells": native["occupied_cells"],
                  "unknown_cells": native["unknown_cells"], "runtime_acceptance": meta["runtime_acceptance"]}, indent=2))
