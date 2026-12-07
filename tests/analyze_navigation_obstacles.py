"""Compare native navigation trials in world coordinates; no map or DB changes."""
from pathlib import Path
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from PIL import Image
from scipy.ndimage import label as label_components
import yaml

ROOT = Path(__file__).parent.parent
OUTPUT = ROOT / "tests/output/navigation_obstacles"
FOLDERS = [ROOT / "tests/output/terrain_sampling/grid_coarse/navigation", OUTPUT / "height_1m",
           OUTPUT / "free_support_16", OUTPUT / "free_support_16_dense"]
LABELS = ["Baseline: native occupancy fusion, height OFF",
          "Height cutoff 1 m above leveled IMU origin",
          "16 ground-support nodes, depth stride 4, height OFF",
          "16 ground-support nodes, depth stride 1, height OFF"]
STATES = {-2: "outside_extent", -1: "unknown", 0: "free", 100: "occupied"}


def sample_world(layer, xy):
    # Map-server origin is the bottom-left cell corner. Different extents must
    # be sampled at the same world positions, never compared by array index.
    index = np.floor((xy - layer["origin"][:2]) / layer["resolution"]).astype(int)
    height, width = layer["values"].shape
    inside = (index[:, 0] >= 0) & (index[:, 0] < width) & (index[:, 1] >= 0) & (index[:, 1] < height)
    result = np.full(len(xy), -2, dtype=np.int32)
    result[inside] = layer["values"][index[inside, 1], index[inside, 0]]
    return result


# Read existing native maps and the unchanged optimized graph.
graph = json.loads((OUTPUT / "optimized_poses.json").read_text())
nodes = graph["nodes"]
xy = np.asarray([np.asarray(node["map_from_base_link"])[:2, 3] for node in nodes])
normal = np.asarray([node["weight"] >= 0 for node in nodes])
stamps = np.asarray([node["stamp"] for node in nodes])
path_distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
layers = []
for folder in FOLDERS:
    config = yaml.safe_load((folder / "nav_grid.yaml").read_text())
    pixels = np.flipud(np.asarray(Image.open(folder / config["image"])))
    values = np.full(pixels.shape, -1, dtype=np.int32)
    values[pixels == 254] = 0
    values[pixels == 0] = 100
    layers.append({"values": values, "resolution": config["resolution"],
                   "origin": np.asarray(config["origin"]),
                   "metrics": json.loads((folder / "native_nav_metrics.json").read_text())})
pose_states = [sample_world(layer, xy) for layer in layers]

# Counts at fixed recorded poses are a diagnostic, not independent road-area
# samples, ground truth, a footprint collision check or a path-connectivity test.
summary = {"scope": "Same recorded map XY poses; not traversability ground truth or a planning test",
           "normal_pose_count": int(normal.sum()), "all_pose_count": len(nodes), "maps": []}
summary["source_timing"] = {
    "source_span_seconds": float(stamps[-1] - stamps[0]),
    "optimized_xy_path_m": float(path_distance[-1]),
    "optimized_path_mean_speed_mps": float(path_distance[-1] / (stamps[-1] - stamps[0])),
    "consecutive_16_node_span_seconds_min_p50_p95_max": np.quantile(stamps[15:] - stamps[:-15], [0, .5, .95, 1]).tolist(),
    "consecutive_16_node_distance_m_min_p50_p95_max": np.quantile(path_distance[15:] - path_distance[:-15], [0, .5, .95, 1]).tolist(),
    "scope": "Consecutive input nodes, not per-cell support duration; optimized path is not speed ground truth"}
for label, layer, states in zip(LABELS, layers, pose_states):
    metrics = layer["metrics"]
    summary["maps"].append({"label": label, "origin": layer["origin"].tolist(),
        "resolution": layer["resolution"], "size_xy_cells": metrics["size_xy_cells"],
        "normal_pose_states": {name: int(np.sum(states[normal] == value)) for value, name in STATES.items()},
        "all_pose_states": {name: int(np.sum(states == value)) for value, name in STATES.items()},
        "native_metrics": {key: metrics[key] for key in ["free_cells", "occupied_cells", "unknown_cells",
            "local_ground_points", "local_obstacle_points", "total_wall_seconds", "peak_rss_kib"]}})
summary["normal_pose_transitions"] = {old_name: {new_name: int(np.sum(normal & (pose_states[0] == old) & (pose_states[1] == new)))
    for new, new_name in STATES.items()} for old, old_name in STATES.items()}

# Compare the second map at baseline cell centers. Its lattice origin shifted,
# so these are world-position state transitions, not identical native-cell IDs.
height, width = layers[0]["values"].shape
cols, rows = np.meshgrid(np.arange(width), np.arange(height))
centers = layers[0]["origin"][:2] + (np.column_stack((cols.ravel(), rows.ravel())) + 0.5) * layers[0]["resolution"]
first = layers[0]["values"].ravel()
second = sample_world(layers[1], centers)
summary["baseline_center_transitions"] = {old_name: {new_name: int(np.sum((first == old) & (second == new)))
    for new, new_name in STATES.items()} for old, old_name in STATES.items() if old != -2}
summary["free_support_normal_pose_transitions"] = {old_name: {new_name: int(np.sum(normal & (pose_states[0] == old) & (pose_states[2] == new)))
    for new, new_name in STATES.items()} for old, old_name in STATES.items()}
second_support = sample_world(layers[2], centers)
summary["free_support_baseline_center_transitions"] = {old_name: {new_name: int(np.sum((first == old) & (second_support == new)))
    for new, new_name in STATES.items()} for old, old_name in STATES.items() if old != -2}

# Grid connectivity excludes robot footprint/clearance and cannot establish
# physical navigability. Eight neighbours also expose purely diagonal joins.
for entry, layer in zip(summary["maps"], layers):
    for neighbours, structure in [(4, None), (8, np.ones((3, 3)))]:
        components, count = label_components(layer["values"] == 0, structure)
        sizes = np.bincount(components.ravel())
        largest_ids = np.argsort(sizes[1:])[::-1][:2] + 1
        largest_id = largest_ids[0]
        component_at_pose = sample_world({**layer, "values": components}, xy)
        entry[f"free_connectivity_{neighbours}_neighbour"] = {
            "components": int(count), "largest_component_cells": int(sizes[largest_id]),
            "largest_component_area_m2": float(sizes[largest_id] * layer["resolution"]**2),
            "normal_poses_in_largest_component": int(np.sum(normal & (component_at_pose == largest_id))),
            "all_poses_in_largest_component": int(np.sum(component_at_pose == largest_id)),
            "largest_two": [{"cells": int(sizes[i]),
                "normal_poses": int(np.sum(normal & (component_at_pose == i)))} for i in largest_ids],
            "scope": "No footprint inflation or motion/path-planner validation"}
summary["remaining_normal_occupied"] = [{"node_id": node["id"], "xy": point.tolist()}
    for node, point, is_normal, state in zip(nodes, xy, normal, pose_states[2]) if is_normal and state == 100]
summary["dense_remaining_normal_nonfree"] = [{"node_id": node["id"], "xy": point.tolist(), "state": STATES[state]}
    for node, point, is_normal, state in zip(nodes, xy, normal, pose_states[3]) if is_normal and state != 0]
summary["grid_comparison_note"] = "World-position samples, not pixel subtraction. Changed observation extents can shift the native lattice phase; outside extent is separate from unknown."
for entry, layer in zip(summary["maps"], layers):
    entry["same_lattice_as_baseline"] = bool(layer["values"].shape == layers[0]["values"].shape
        and np.array_equal(layer["origin"], layers[0]["origin"]) and layer["resolution"] == layers[0]["resolution"])
(OUTPUT / "comparison.json").write_text(json.dumps(summary, indent=2))
rows = ["node_id,source_stamp,weight,x,y,height_off_state,height_1m_state,free_support_16_state,free_support_16_dense_state"]
for node, point, old, new, support, dense in zip(nodes, xy, *pose_states):
    rows.append(f"{node['id']},{node['stamp']:.9f},{node['weight']},{point[0]:.9f},{point[1]:.9f},{old},{new},{support},{dense}")
(OUTPUT / "trajectory_states.csv").write_text("\n".join(rows) + "\n")

for base, trial, name, comparison_title, trajectory_figure in [
    (0, 1, "height", "Height cutoff only | angle 10 deg | depth stride 4 | global grid 0.3 m", "trajectory_state_comparison.png"),
    (0, 2, "free_support", "16 ground-support trial | same observations and geometry | no height cutoff", "free_support_trajectory_states.png"),
    (2, 3, "depth_dense", "Depth stride 4 versus 1 | same 3807 nodes | angle 10 deg | 16 supports | global 0.3 m", "depth_dense_trajectory_states.png")]:
    selected_layers = [layers[base], layers[trial]]
    selected_labels = [LABELS[base], LABELS[trial]]
    selected_states = [pose_states[base], pose_states[trial]]
    # The two views have identical world limits; recorded motion is not a route.
    colors = ["#d8dce0", "#ffffff", "#272c33"]
    fig, axes = plt.subplots(1, 2, figsize=(13, 9), sharex=True, sharey=True)
    for ax, label, layer in zip(axes, selected_labels, selected_layers):
        values = layer["values"]
        display = np.zeros(values.shape, dtype=np.uint8)
        display[values == 0] = 1
        display[values == 100] = 2
        h, w = values.shape
        x, y = layer["origin"][:2]
        res = layer["resolution"]
        ax.set_facecolor("#eef0f2")
        ax.imshow(display, origin="lower", extent=[x, x + w * res, y, y + h * res],
                  interpolation="nearest", cmap=ListedColormap(colors), vmin=0, vmax=2)
        ax.plot(xy[normal, 0], xy[normal, 1], color="#e58b25", linewidth=0.8)
        ax.set_title(label, fontsize=12)
        ax.set_xlabel("Map X (m)")
        ax.set_aspect("equal")
    bounds = [(*layer["origin"][:2], layer["origin"][0]+layer["values"].shape[1]*layer["resolution"],
               layer["origin"][1]+layer["values"].shape[0]*layer["resolution"]) for layer in selected_layers]
    axes[0].set_xlim(min(b[0] for b in bounds), max(b[2] for b in bounds))
    axes[0].set_ylim(min(b[1] for b in bounds), max(b[3] for b in bounds))
    axes[0].set_ylabel("Map Y (m)")
    fig.legend(handles=[Patch(facecolor=colors[1], edgecolor="gray", label="Free"),
        Patch(facecolor=colors[2], label="Occupied"), Patch(facecolor=colors[0], label="Unknown"),
        Line2D([0], [0], color="#e58b25", label="Recorded trajectory (not a planned route)")],
        loc="lower center", ncol=4, frameon=False)
    fig.suptitle(comparison_title, fontsize=13)
    fig.tight_layout(rect=[0, 0.05, 1, 0.95])
    fig.savefig(OUTPUT / f"{name}_comparison.png", dpi=170)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(12, 8), sharex=True, sharey=True)
    for ax, label, states in zip(axes, selected_labels, selected_states):
        ax.plot(xy[normal, 0], xy[normal, 1], color="#ccd0d4", linewidth=0.8, zorder=0)
        for value, color in [(0, "#168b52"), (100, "#d64938"), (-1, "#80858b"), (-2, "#61459b")]:
            selected = normal & (states == value)
            ax.scatter(xy[selected, 0], xy[selected, 1], s=13, color=color,
                       label=f"{STATES[value]}: {selected.sum()}")
        ax.set_title(label, fontsize=11)
        ax.set_xlabel("Map X (m)")
        ax.set_aspect("equal")
        ax.legend(loc="upper right", fontsize=8)
    axes[0].set_ylabel("Map Y (m)")
    fig.suptitle("Map state at the same 450 normal-node XY positions\nDiagnostic samples, not a robot-footprint or path-connectivity test", fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(OUTPUT / trajectory_figure, dpi=160)
    plt.close(fig)
# Two observed gap regions contain the three remaining occupied normal nodes.
# The zoom renders the actual grid, without filling gaps or modifying the map.
layer = layers[2]
values = layer["values"]
display = np.zeros(values.shape, dtype=np.uint8)
display[values == 0] = 1
display[values == 100] = 2
h, w = values.shape
x, y = layer["origin"][:2]
res = layer["resolution"]
fig, axes = plt.subplots(1, 2, figsize=(12, 5.5))
for ax, center_id, title in zip(axes, [1, 1672], ["Start / return region", "Lower road region"]):
    center = xy[next(i for i, node in enumerate(nodes) if node["id"] == center_id)]
    ax.imshow(display, origin="lower", extent=[x, x+w*res, y, y+h*res],
              interpolation="nearest", cmap=ListedColormap(colors), vmin=0, vmax=2)
    ax.plot(xy[:, 0], xy[:, 1], color="#e58b25", linewidth=1)
    for item in summary["remaining_normal_occupied"]:
        px, py = item["xy"]
        ax.scatter([px], [py], color="#d64938", s=35, zorder=3)
        ax.annotate(str(item["node_id"]), (px, py), xytext=(6, 6), textcoords="offset points", color="#a22618")
    ax.set_xlim(center[0]-4, center[0]+4)
    ax.set_ylim(center[1]-4, center[1]+4)
    ax.set_title(title)
    ax.set_xlabel("Map X (m)")
    ax.set_ylabel("Map Y (m)")
    ax.set_aspect("equal")
fig.suptitle("Remaining occupied trajectory locations | 0.3 m native cells | no gap filling")
fig.tight_layout(rect=[0, 0, 1, .94])
fig.savefig(OUTPUT / "free_support_gaps.png", dpi=170)
plt.close(fig)
print(json.dumps(summary, indent=2))

# Depth-density comparison uses each native lattice for connectivity. Sampling
# the new map at old cell centres describes world-position changes, not a
# one-to-one native-cell or ground-truth boundary correspondence.
sparse, dense = layers[2:4]
h, w = sparse["values"].shape
cc, rr = np.meshgrid(np.arange(w), np.arange(h))
centers = sparse["origin"][:2] + (np.c_[cc.ravel(), rr.ravel()]+.5)*sparse["resolution"]
sparse_states = sparse["values"].ravel()
dense_at_sparse = sample_world(dense, centers)
depth_summary = {
    "scope": "Native saved-observation export; no ground-truth, footprint clearance or runtime navigation validation",
    "maps": summary["maps"][2:4],
    "same_native_lattice": bool(sparse["values"].shape == dense["values"].shape
        and np.array_equal(sparse["origin"], dense["origin"]) and sparse["resolution"] == dense["resolution"]),
    "sparse_world_center_transitions": {old_name: {new_name: int(np.sum((sparse_states == old) & (dense_at_sparse == new)))
        for new, new_name in STATES.items()} for old, old_name in STATES.items() if old != -2},
    "normal_pose_transitions": {old_name: {new_name: int(np.sum(normal & (pose_states[2] == old) & (pose_states[3] == new)))
        for new, new_name in STATES.items()} for old, old_name in STATES.items()},
    "dense_remaining_normal_nonfree": summary["dense_remaining_normal_nonfree"],
    "anchors": [{"node_id": node["id"], "xy": point.tolist(), "stride4": STATES[a], "stride1": STATES[b]}
        for node, point, a, b in zip(nodes, xy, pose_states[2], pose_states[3]) if node["id"] in [1, 3642, 1672]],
    "regions": {}}
old_components, _ = label_components(sparse["values"] == 0, np.ones((3, 3)))
sizes = np.bincount(old_components.ravel())
major_ids = np.argsort(sizes[1:])[::-1][:2]+1
fig, axes = plt.subplots(2, 2, figsize=(13, 10), layout="constrained")
for row, (region, bbox) in enumerate([("Start / return", [-5, 5, -5, 5]), ("Lower road", [-53, -33, -107, -96])]):
    entries = []
    for col, layer in enumerate([sparse, dense]):
        h, w = layer["values"].shape
        x0, y0 = layer["origin"][:2]
        res = layer["resolution"]
        x_centers = x0 + (np.arange(w)+.5)*res
        y_centers = y0 + (np.arange(h)+.5)*res
        cols = np.flatnonzero((x_centers >= bbox[0]) & (x_centers <= bbox[1]))
        rows = np.flatnonzero((y_centers >= bbox[2]) & (y_centers <= bbox[3]))
        cut = layer["values"][np.ix_(rows, cols)]
        cx, cy = np.meshgrid(x_centers[cols], y_centers[rows])
        old_ids = sample_world({**sparse, "values": old_components}, np.c_[cx.ravel(), cy.ravel()]).reshape(cut.shape)
        entry = {"depth_stride": [4, 1][col], "native_roi_cells": int(cut.size),
                 "state_counts": {name: int(np.sum(cut == value)) for value, name in STATES.items() if value != -2}}
        for neighbours, structure in [(4, None), (8, np.ones((3, 3)))]:
            components, count = label_components(cut == 0, structure)
            first_ids = set(np.unique(components[old_ids == major_ids[0]]))-{0}
            second_ids = set(np.unique(components[old_ids == major_ids[1]]))-{0}
            entry[f"connectivity_{neighbours}_neighbour"] = {"free_components": int(count),
                "joins_old_two_major_components_within_roi": bool(first_ids & second_ids)}
        entries.append(entry)
        display = np.zeros(layer["values"].shape, dtype=np.uint8)
        display[layer["values"] == 0] = 1
        display[layer["values"] == 100] = 2
        ax = axes[row, col]
        ax.imshow(display, origin="lower", extent=[x0, x0+w*res, y0, y0+h*res],
                  interpolation="nearest", cmap=ListedColormap(colors), vmin=0, vmax=2)
        ax.plot(xy[:, 0], xy[:, 1], color="#e58b25", linewidth=1)
        for item in depth_summary["anchors"]:
            px, py = item["xy"]
            if bbox[0] <= px <= bbox[1] and bbox[2] <= py <= bbox[3]:
                ax.scatter([px], [py], c="#2171b5", s=30, marker="+")
                ax.annotate(str(item["node_id"]), (px, py), xytext=(4, 5), textcoords="offset points", fontsize=8, color="#2171b5")
        joined4 = entry["connectivity_4_neighbour"]["joins_old_two_major_components_within_roi"]
        joined8 = entry["connectivity_8_neighbour"]["joins_old_two_major_components_within_roi"]
        ax.set_title(f"{region} | stride {[4, 1][col]} | local join 4/8: {joined4}/{joined8}", fontsize=11)
        ax.set_xlim(bbox[:2]); ax.set_ylim(bbox[2:]); ax.set_aspect("equal")
        ax.set_xlabel("Map X (m)"); ax.set_ylabel("Map Y (m)")
    depth_summary["regions"][region] = entries
fig.suptitle("Depth-density trial on native 0.3 m lattices | white Free, black Occupied, grey Unknown\n"
             "Orange: recorded trajectory; blue +: original diagnostic anchors, not occupied labels; no clearance check")
fig.savefig(OUTPUT / "depth_dense_gaps.png", dpi=170)
plt.close(fig)
(OUTPUT / "depth_dense_comparison.json").write_text(json.dumps(depth_summary, indent=2))

# Inspect repeated near-body returns without assuming they are the robot or a
# person. This diagnostic window is not an application filtering parameter.
evidence = np.load(OUTPUT / "evidence/points.npz")
points = evidence["points"]
corridor_distance = evidence["trajectory_distance"]
selection = json.loads((OUTPUT / "evidence/selection.json").read_text())["nodes"]
rear = ((points[:, 1] == 0) & (points[:, 2] == 1) & (points[:, 3] == 1)
        & (points[:, 8] >= -1.0) & (points[:, 8] <= -0.4)
        & (np.abs(points[:, 9]) <= 0.4) & (points[:, 7] >= 0) & (points[:, 7] <= 1))
rear_points = points[rear]
rear_map_states = sample_world(layers[1], rear_points[:, 4:6])
near_summary = {
    "window": "LiDAR obstacle, height1; base x[-1,-0.4]m, abs(base y)<=0.4m, leveled IMU z[0,1]m",
    "interpretation": "A diagnostic region behind the body, not a robot/person classifier or a map filter",
    "count": int(rear.sum()),
    "base_xyz_quantiles_10_50_90": np.quantile(rear_points[:, 8:11], [.1, .5, .9], axis=0).tolist(),
    "within_0p5m_of_recorded_trajectory": int(np.sum(corridor_distance[rear] <= .5)),
    "within_1m_of_recorded_trajectory": int(np.sum(corridor_distance[rear] <= 1)),
    "map_height1_state_at_return_xy": {name: int(np.sum(rear_map_states == value)) for value, name in STATES.items()},
    "per_node": [{"id": item["node_id"], "count": int(np.sum(rear & (points[:, 0] == item["node_id"]))) }
                 for item in selection],
}
(OUTPUT / "near_body_returns.json").write_text(json.dumps(near_summary, indent=2))

fig, axes = plt.subplots(3, 4, figsize=(13, 9), sharex=True, sharey=True)
for ax, item in zip(axes.flat, selection):
    chosen = ((points[:, 0] == item["node_id"]) & (points[:, 1] == 0)
              & (points[:, 2] == 1) & (points[:, 3] == 1) & (np.abs(points[:, 9]) <= .4))
    ax.scatter(points[chosen, 8], points[chosen, 10], s=3, color="#d94b39", alpha=.7)
    ax.scatter([0], [0], s=28, marker="+", color="black", zorder=3)
    ax.axvline(0, color="#b8bec4", linewidth=.6)
    ax.axhline(0, color="#b8bec4", linewidth=.6)
    ax.set_xlim(-1.5, 2.0)
    ax.set_ylim(-1, 1.4)
    ax.set_title(f"Node {item['node_id']} | baseline {item['baseline_class']}", fontsize=9)
    ax.grid(alpha=.15)
for ax in axes[-1]:
    ax.set_xlabel("Body X (m): rear < 0 < front")
for ax in axes[:, 0]:
    ax.set_ylabel("Body Z (m)")
fig.suptitle("Near-body LiDAR obstacles in 12 observations | 1 m height trial\n"
             "Side slice: |body Y| <= 0.4 m; + is the IMU origin. Identity of returns is not established.", fontsize=12)
fig.tight_layout(rect=[0, 0, 1, .93])
fig.savefig(OUTPUT / "near_body_returns.png", dpi=160)
plt.close(fig)
print(json.dumps(near_summary, indent=2))
