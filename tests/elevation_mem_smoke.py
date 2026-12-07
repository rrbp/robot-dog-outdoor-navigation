"""Small numerical regression for the official MEM port; this is not field accuracy evidence."""
from pathlib import Path
import json

import cupy as cp
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from elevation_mapping_cupy.elevation_mapping_node import ElevationMappingNode

workspace = Path("/home/zhaolab/outdoor_navigation")
output = workspace / "tests/output/elevation_mem"
output.mkdir(parents=True, exist_ok=True)
core = Path(get_package_share_directory("elevation_mapping_cupy")) / "config/core/core_param.yaml"
rclpy.init(args=["--ros-args", "--params-file", str(core), "--params-file", str(workspace / "application/config/elevation.yaml"), "-p", "plugin_config_file:=" + str(workspace / "application/config/elevation_plugins.yaml")])
node = ElevationMappingNode()
mapping = node._map
rotation, translation = np.eye(3, dtype=np.float32), np.zeros(3, dtype=np.float32)
xyz = np.array([[1.0, 0.2, -0.4], [1.001, 0.201, -0.4]], dtype=np.float32)
mapping.input_pointcloud(xyz, ["x", "y", "z"], rotation, translation, 0, 0)
geometry = mapping.elevation_map.copy()
channels = ["x", "y", "z"] + mapping.semantic_layer_names
points = np.column_stack([xyz, np.tile([1, 0, 0, 0, 0, 0], (2, 1))]).astype(np.float32)
mapping.input_pointcloud(points, channels, rotation, translation, 0, 0)
points[:, 3:5] = [0, 1]
mapping.input_pointcloud(points, channels, rotation, translation, 0, 0)
row, column = cp.argwhere(cp.isfinite(mapping.semantic_map[0]))[0].get().tolist()
probability = mapping.semantic_map[:, row, column].get()
points[:, 2] = 0.8  # Above the observed -0.4 m surface: it must not change a terrain class.
mapping.input_pointcloud(points, channels, rotation, translation, 0, 0)
checks = {
    "ema_from_real_zero_probability": bool(np.allclose(probability, [0.5, 0.5, 0, 0, 0, 0])),
    "semantic_does_not_change_geometry": bool(cp.array_equal(geometry, mapping.elevation_map).item()),
    "high_surface_rejected": bool(cp.array_equal(mapping.semantic_map[:, row, column], cp.asarray(probability)).item()),
}
mapping.move_to(np.array([0.1, 0, 0], dtype=np.float32), rotation)
checks["x_shift_moves_columns"] = bool(cp.array_equal(mapping.semantic_map[:, row, column - 2], cp.asarray(probability)).item())
checks["new_cells_unknown"] = bool(cp.isnan(mapping.semantic_map[:, :, -2:]).all().item())
buffer = np.empty((mapping.cell_n - 2, mapping.cell_n - 2), dtype=np.float32)
mapping.get_map_with_name_ref("road", buffer)
checks["published_layer_contains_observation"] = bool(np.count_nonzero(np.isfinite(buffer)) == 1)
summary = {"checks": checks, "fused_probabilities": probability.tolist(), "note": "Synthetic two-point mechanism check; not semantic accuracy or traversability validation."}
(output / "result.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
print(json.dumps(summary, indent=2))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(not all(checks.values()))
