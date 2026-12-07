"""Compare native 16/8-support grids from the same fixed C observations."""
from pathlib import Path
import hashlib
import json
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

ROOT = Path(__file__).parents[2] / "maps/lite3_480s_stride4"
NEW = ROOT / ".free_support8"

# Native PGM rows descend in map Y; graph positions are in the unchanged map frame.
old = np.asarray(Image.open(ROOT / "nav_grid.pgm"))
new = np.asarray(Image.open(NEW / "nav_grid.pgm"))
geometry = yaml.safe_load((NEW / "nav_grid.yaml").read_text())
native = json.loads((NEW / "native_nav_metrics.json").read_text())
audit = json.loads((NEW / "free_support_comparison.json").read_text())
old_nodes = np.loadtxt(ROOT / "node_nav.csv", delimiter=",", skiprows=1, usecols=range(6))
new_nodes = np.loadtxt(NEW / "node_nav.csv", delimiter=",", skiprows=1, usecols=range(6))
nodes = json.loads((ROOT / "localization/optimized_poses.json").read_text())["nodes"]
xy = np.array([np.asarray(n["map_from_base_link"])[:2, 3] for n in nodes])
resolution = geometry["resolution"]
x, y, _ = geometry["origin"]
height, width = new.shape
cols = np.floor((xy[:, 0] - x) / resolution).astype(int)
rows = height - 1 - np.floor((xy[:, 1] - y) / resolution).astype(int)
values = new[rows, cols]
components, count = ndimage.label(new == 254, structure=ndimage.generate_binary_structure(2, 1))
component_sizes = np.bincount(components.ravel())[1:]
pose_components = components[rows, cols]
unique, counts = np.unique(pose_components[values == 254], return_counts=True)
position_check = {
    "positions": len(nodes), "outside_map": 0, "in_free": int(np.sum(values == 254)),
    "free_component_ids": unique.tolist(),
    "positions_by_free_component": dict(zip(map(str, unique), map(int, counts))),
    "all_positions_in_one_free_component": bool(np.all(values == 254) and len(unique) == 1),
    "interpretation": "Only cells containing retained pose positions; not swept path, footprint clearance or safety validation.",
    "non_free_positions": [
        {"id": n["id"], "source_stamp": n["stamp"], "xy_native_map": xy[i].tolist(),
         "cell_xy": [int(cols[i]), int(height - 1 - rows[i])], "pgm_class": int(values[i])}
        for i, n in enumerate(nodes) if values[i] != 254
    ],
}
audit.update({
    "new_native_metrics": native, "new_position_cell_check": position_check,
    "per_node_id_stamp_weight_ground_obstacle_empty_difference_rows": int(np.sum(np.any(old_nodes != new_nodes, axis=1))),
    "four_neighbor_free_components": int(count),
    "largest_free_component_cells": int(component_sizes.max()),
    "transitions": {f"{a}_to_{b}": int(np.sum((old == a) & (new == b)))
                    for a in (0, 205, 254) for b in (0, 205, 254)},
    "free_area_m2": float(np.sum(new == 254) * resolution ** 2),
    "parameter_change": {"GridGlobal/OccupancyThr": ["0.35", "0.43"]},
    "probability_boundary": {"ground_7_no_hit": 0.430444687, "ground_8_with_2989_hits": 0.423620667},
    "nominal_observation_rate_hz": 6.246939,
    "count_over_rate_seconds": {"16": 16 / 6.246939, "8": 8 / 6.246939},
    "time_interpretation": "Count divided by whole-run saved rate, not a per-cell continuous visibility requirement.",
})

# Display the same lattice without resampling. Green cells are newly Free.
extent = [x, x + width * resolution, y, y + height * resolution]
old_display = np.where(old == 205, 0, np.where(old == 254, 1, 2))
new_display = np.where(new == 205, 0, np.where(new == 254, 1, 2))
delta = new_display.copy()
delta[(old != 254) & (new == 254)] = 3
colors = ["#d8dce0", "#ffffff", "#272c33", "#20b878"]
fig, axes = plt.subplots(1, 3, figsize=(18, 8))
for ax, pixels, title in zip(axes, (old_display, new_display, delta),
                            ("16 ground supports (baseline)", "8 ground supports", "Green: newly Free")):
    ax.imshow(pixels, origin="upper", extent=extent, cmap=ListedColormap(colors), vmin=0, vmax=3,
              interpolation="nearest")
    ax.plot(xy[:, 0], xy[:, 1], color="#e58b25", linewidth=.45, alpha=.8)
    ax.set(title=title, xlabel="Map X (m)", ylabel="Map Y (m)", aspect="equal")
fig.suptitle(f"Same 2989 nodes / same optimized graph / 0.3 m cells / ground gate 45 deg / depth stride 1\n"
             f"Free {audit['baseline_native_metrics']['free_cells']} -> {native['free_cells']}; "
             f"pose positions in Free {audit['baseline_position_cell_check']['in_free']}/{len(nodes)} -> "
             f"{position_check['in_free']}/{len(nodes)}")
fig.legend(handles=[Patch(color=colors[0], label="Unknown"), Patch(facecolor="white", edgecolor="gray", label="Free"),
                    Patch(color=colors[2], label="Occupied / insufficient ground support"),
                    Patch(color=colors[3], label="Newly Free")], loc="lower center", ncol=4)
fig.tight_layout(rect=[0, .06, 1, .92])
fig.savefig(ROOT / "free_support_comparison.png", dpi=160)
plt.close(fig)

old_bad = np.asarray([n["xy_native_map"] for n in audit["baseline_position_cell_check"]["non_free_positions"]])
fig, axes = plt.subplots(2, 2, figsize=(13, 9))
for i, center in enumerate((old_bad[0], old_bad[-1])):
    for j, (pixels, title) in enumerate(((old_display, "16 supports"), (new_display, "8 supports"))):
        ax = axes[i, j]
        ax.imshow(pixels, origin="upper", extent=extent, cmap=ListedColormap(colors), vmin=0, vmax=3,
                  interpolation="nearest")
        ax.plot(xy[:, 0], xy[:, 1], color="#e58b25", linewidth=.8)
        ax.scatter(old_bad[:, 0], old_bad[:, 1], facecolors="none", edgecolors="#d32727", s=55,
                   label="Previously non-Free pose")
        ax.set(xlim=(center[0] - 9, center[0] + 9), ylim=(center[1] - 6, center[1] + 6),
               title=title, xlabel="Map X (m)", ylabel="Map Y (m)", aspect="equal")
fig.suptitle("Previously non-Free pose regions; red rings mark the same baseline positions")
fig.tight_layout()
fig.savefig(ROOT / "free_support_gap_detail.png", dpi=160)
plt.close(fig)

fig, ax = plt.subplots(figsize=(11, 11))
ax.imshow(new_display, origin="upper", extent=extent, cmap=ListedColormap(colors[:3]), vmin=0, vmax=2,
          interpolation="nearest")
ax.plot(xy[:, 0], xy[:, 1], color="#e58b25", linewidth=.6)
ax.scatter(xy[values != 254, 0], xy[values != 254, 1], color="#d32727", s=20)
ax.set(title=f"C static navigation candidate: 8 ground supports / 0.3 m\n"
             f"{position_check['in_free']}/{len(nodes)} pose positions in Free; "
             f"{len(unique)} Free components containing positions",
       xlabel="Map X (m)", ylabel="Map Y (m)", aspect="equal")
fig.text(.5, .015, "Recorded trajectory, not a planned route. No footprint clearance or motion-safety acceptance.", ha="center")
fig.tight_layout(rect=[0, .03, 1, 1])
fig.savefig(ROOT / "nav_grid_preview.png", dpi=180)
fig.savefig(ROOT / "nav_grid_validation.png", dpi=160)
plt.close(fig)

# Replace only C's generated grid; the existing database and fixed graph are reused.
for name in ("nav_grid.pgm", "nav_grid.yaml", "native_nav_metrics.json", "node_nav.csv", "export.log", "export_time.txt"):
    shutil.move(str(NEW / name), str(ROOT / name))
for name in ("nav_grid.yaml", "rtabmap_b.yaml"):
    (ROOT / "config").mkdir(exist_ok=True)
    shutil.move(str(NEW / name.replace(".yaml", ".config.yaml")), str(ROOT / "config" / name))
meta = yaml.safe_load((ROOT / "map_meta.yaml").read_text())
map_hash = hashlib.sha256((ROOT / "nav_grid.pgm").read_bytes()).hexdigest()
version = f"{ROOT.name}_{meta['optimized_graph_sha256'][:10]}_{map_hash[:10]}"
meta.update({
    "map_version": version, "nav_grid_image_sha256": map_hash,
    "nav_grid_yaml_sha256": hashlib.sha256((ROOT / "nav_grid.yaml").read_bytes()).hexdigest(),
    "nav_grid_config_sha256": hashlib.sha256((ROOT / "config/nav_grid.yaml").read_bytes()).hexdigest(),
    "rtabmap_config_sha256": hashlib.sha256((ROOT / "config/rtabmap_b.yaml").read_bytes()).hexdigest(),
    "global_fusion_parameters": {k: v for k, v in native["native_parameters"]["global"].items() if k.startswith("GridGlobal/")},
    "position_cell_check": position_check,
    "runtime_acceptance": "Offline 8-support regeneration and pose-cell connectivity check only; no field navigation, footprint clearance or localization acceptance.",
    "ground_support_threshold": 8,
    "fusion_comparison": "free_support_comparison.json",
})
(ROOT / "map_meta.yaml").write_text(yaml.safe_dump(meta, sort_keys=False))
# Empty C catalogs carry the new grid version; no B annotations are transferred.
annotations = yaml.safe_load((ROOT / "annotations/annotations.yaml").read_text())
annotations["map_version"] = version
(ROOT / "annotations/annotations.yaml").write_text(yaml.safe_dump(annotations, sort_keys=False))
catalog = json.loads((ROOT / "semantic_places.json").read_text())
catalog["map_version"] = version
(ROOT / "semantic_places.json").write_text(json.dumps(catalog, indent=2))
audit["new_map_version"] = version
(ROOT / "free_support_comparison.json").write_text(json.dumps(audit, indent=2))
print(json.dumps({k: audit[k] for k in ("new_map_version", "transitions", "new_position_cell_check",
                                      "four_neighbor_free_components", "largest_free_component_cells")}, indent=2))
