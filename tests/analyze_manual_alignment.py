"""Inspect RGB near a user-supplied rigid preview, without registering or tuning SLAM.

Reference positions are frozen map<-base_link; query positions are this baseline's
odom<-base_link sampled at actual RGB headers. XYZ are metres, quaternions xyzw.
Camera arrows use fixed test-only base<-camera optical +Z, projected into XY;
reference arrows use the node's scan anchor, not an exact RGB exposure pose.
"""

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).parent.parent
OUTPUT = ROOT / "tests/output/cross_session_480map_300query/alignment"
MANUAL = ROOT / "manual_query_odom_to_reference_map.json"
NEIGHBOR_RADIUS_M = 5.0
INFO_GAP_S = (172.947597, 216.685756)

# These observations concern exact image IDs viewed directly, not arbitrary later
# selections. None asserts a verified same-point correspondence.
VISUAL_OBSERVATIONS = {
    ("q0048", 172): "查询看向右侧停放车辆、左侧低石沿与树木的道路；参考的车辆/建筑侧在左、植被侧在右，远处场景不同。侧别互换与反向观看一致，但未确认逐点相同的固定地标。",
    ("q0081", 160): "查询远处可见塔状结构和浅色低屋面，参考朝向树荫道路；车辆侧与树木/低挡墙侧互换。主要可辨场景朝向不同，没有足够共享细节可将近零XY距离当作图像真对应。",
    ("q0136", 123): "查询面对树荫路口、减速带、禁止驶入标志及右侧公交车；参考面对低屋顶建筑和成排两轮车。两张照片的主要固定立面与路口景物不重合。",
    ("q0254", 9): "查询朝向带玻璃入口的宽大楼体，左侧两轮车、右侧轿车；参考朝向另一段道路和侧面楼体。广场/道路环境相容，但没有辨认出可直接逐点核对的共同立面。",
    ("q0184", 77): "缺口内查询图像完整，左侧楼梯扶手与建筑、右侧停放车辆；参考朝相反树荫路段，左侧罩车布、右侧建筑。没有明显共享近景细节，不能把RTAB无Info等同于原始相机无图。",
    ("q0216", 46): "缺口末段查询看向路口，长条浅色建筑位于左侧；参考看向树荫停车路，同类长条建筑位于右侧。侧别互换支持反向观看解释，未由此确认相同物理坐标。",
    ("q0240", 460): "查询面向宽大楼体及入口前场地，参考面向停满车辆的道路。两图主要朝向与可见固定表面不同，不能仅因人工XY接近期待大量相同局部特征。",
}

manual_bytes = MANUAL.read_bytes()
data_bytes = (OUTPUT / "data.json").read_bytes()
manual = json.loads(manual_bytes)
data = json.loads(data_bytes)
reference = data["reference_nodes"]
query = data["query_nodes"]

# Fingerprints tie the manual export to this exact baseline, not another 300 s map.
fingerprints = {
    path: digest == data["provenance"]["source_sha256"][path]
    for path, digest in manual["input_fingerprints"].items()
}
db_fingerprint_matches = (
    manual["reference_db_baseline_sha256_manifest"]
    == data["provenance"]["reference_db_baseline_sha256_manifest"]
)
rotation = Rotation.from_euler("z", manual["yaw_deg"], degrees=True)
translation = np.array(manual["translation_m"])
rp = np.array([node["position"] for node in reference])
qp = rotation.apply([node["position"] for node in query]) + translation
qt = np.array([node["elapsed_s"] for node in query])

# Compare IMU-origin positions, not camera centres or image-feature residuals.
distance = np.linalg.norm(qp[:, None, :2] - rp[None, :, :2], axis=2)
nearest = distance.argmin(axis=1)
nearest_distance = distance[np.arange(len(query)), nearest]
camera_heading = []
for side, nodes in [("reference", reference), ("query", query)]:
    optical_z_in_base = np.array(data[side]["base_from_camera"])[:3, 2]
    vectors = Rotation.from_quat([node["quaternion"] for node in nodes]).apply(optical_z_in_base)
    if side == "query":
        vectors = rotation.apply(vectors)
    camera_heading.append(np.degrees(np.arctan2(vectors[:, 1], vectors[:, 0])))
angle = np.abs((camera_heading[1][:, None] - camera_heading[0][None, :] + 180) % 360 - 180)
nearest_angle = angle[np.arange(len(query)), nearest]
inside_radius = distance <= NEIGHBOR_RADIUS_M
in_gap = (qt > INFO_GAP_S[0]) & (qt < INFO_GAP_S[1])

rows = []
for i, node in enumerate(query):
    j = int(nearest[i])
    candidates = np.flatnonzero(inside_radius[i])
    # An empty spatial neighbourhood is a diagnostic outcome, not a failed image.
    best_facing = None
    if len(candidates):
        k = int(candidates[np.argmin(angle[i, candidates])])
        best_facing = {
            "reference_id": reference[k]["id"],
            "xy_distance_m": float(distance[i, k]),
            "camera_heading_difference_deg": float(angle[i, k]),
        }
    rows.append({
        "query_id": node["id"], "elapsed_s": node["elapsed_s"],
        "query_rgb_stamp": node["stamp"], "manual_preview_position_m": qp[i].tolist(),
        "nearest_reference_id": reference[j]["id"],
        "reference_node_stamp": reference[j]["stamp"],
        "xy_distance_m": float(nearest_distance[i]),
        "delta_z_m": float(qp[i, 2] - rp[j, 2]),
        "camera_heading_difference_deg": float(nearest_angle[i]),
        "within_5m_reference_count": int(len(candidates)),
        "best_facing_reference_within_5m": best_facing,
        "inside_baseline_info_gap": bool(in_gap[i]),
    })

# Time bins describe this single route's coverage; they are not independent trials.
segments = []
for start, end, name in [(a, a + 30, f"{a}-{a+30}s") for a in range(0, 300, 30)] + [(*INFO_GAP_S, "baseline_info_gap")]:
    mask = (qt >= start) & (qt < end)
    segments.append({
        "name": name, "interval_s": [start, end], "query_images": int(mask.sum()),
        "nearest_xy_median_m": float(np.median(nearest_distance[mask])),
        "nearest_xy_max_m": float(nearest_distance[mask].max()),
        "nearest_xy_le_2m": int((nearest_distance[mask] <= 2).sum()),
        "nearest_xy_le_5m": int((nearest_distance[mask] <= 5).sum()),
        "nearest_camera_angle_median_deg": float(np.median(nearest_angle[mask])),
        "has_within_5m_camera_angle_le_90deg": int(np.any(inside_radius[mask] & (angle[mask] <= 90), axis=1).sum()),
    })

# Preserve the exported current selection without calling it a confirmed match.
selected_query = next(i for i, node in enumerate(query) if node["id"] == manual["selected_pair"]["query_id"])
selected_reference = next(i for i, node in enumerate(reference) if node["id"] == manual["selected_pair"]["reference_id"])
pairs = [{"label": "A", "query_index": selected_query, "reference_index": selected_reference,
          "selection": "current selection in user's export; not a confirmed correspondence", "panel": "main"}]
for label, start, end, panel in [("B", 70, 115, "main"), ("C", 115, 170, "main"),
                                ("D", 250, 298, "main"), ("E", 173, 195, "gap"),
                                ("F", 195, 217, "gap"), ("G", 217, 250, "gap")]:
    indices = np.flatnonzero((qt >= start) & (qt < end))
    i = int(indices[np.argmin(nearest_distance[indices])])
    pairs.append({"label": label, "query_index": i, "reference_index": int(nearest[i]),
                  "selection": f"smallest manual XY neighbour distance in query {start}-{end}s; not visually preselected",
                  "panel": panel})
for pair in pairs:
    i, j = pair["query_index"], pair["reference_index"]
    pair.update({"query_id": query[i]["id"], "query_elapsed_s": query[i]["elapsed_s"],
                 "reference_id": reference[j]["id"], "reference_elapsed_s": reference[j]["elapsed_s"],
                 "query_rgb_stamp": query[i]["stamp"], "reference_node_stamp": reference[j]["stamp"],
                 "query_image": query[i]["image"], "reference_image": reference[j]["image"],
                 "xy_distance_m": float(distance[i, j]), "delta_z_m": float(qp[i, 2] - rp[j, 2]),
                 "camera_heading_difference_deg": float(angle[i, j]),
                 "inside_baseline_info_gap": bool(in_gap[i]),
                 "visual_observation": VISUAL_OBSERVATIONS.get((query[i]["id"], reference[j]["id"])),
                 "confirmed_physical_correspondence": False})

summary = {
    "query_images": len(query), "reference_images": len(reference),
    "nearest_xy_percentiles_m": dict(zip(["min", "p25", "median", "p75", "p95", "max"], np.percentile(nearest_distance, [0, 25, 50, 75, 95, 100]).tolist())),
    "nearest_xy_threshold_counts": {f"le_{v}m": int((nearest_distance <= v).sum()) for v in [1, 2, 5, 10]},
    "nearest_camera_angle_percentiles_deg": dict(zip(["min", "median", "p95", "max"], np.percentile(nearest_angle, [0, 50, 95, 100]).tolist())),
    "nearest_camera_angle_gt_120deg_count": int((nearest_angle > 120).sum()),
    "nearest_delta_z_percentiles_m": dict(zip(["min", "median", "max"], np.percentile(qp[:, 2] - rp[nearest, 2], [0, 50, 100]).tolist())),
    "neighbourhood_heading_counts": {
        f"within_{radius}m_angle_le_{degrees}deg": int(np.any((distance <= radius) & (angle <= degrees), axis=1).sum())
        for radius in [5, 10] for degrees in [30, 60, 90]
    },
    "query_images_inside_baseline_info_gap": int(in_gap.sum()),
}

# Plot the manual placement, keeping the gap in RTAB observations visibly distinct
# from continuous LIO and available camera images.
fig = plt.figure(figsize=(15, 9), constrained_layout=True)
grid = fig.add_gridspec(2, 2, width_ratios=[1.25, 1])
ax = fig.add_subplot(grid[:, 0])
trail = np.array(data["query_trajectory"])
tp = rotation.apply(trail[:, 1:4]) + translation
ax.plot(rp[:, 0], rp[:, 1], color="#1676b8", label="480 frozen optimized reference")
ax.plot(tp[:, 0], tp[:, 1], color="#d36a24", label="300 LIO + USER MANUAL transform")
ax.scatter(qp[in_gap, 0], qp[in_gap, 1], s=10, color="#883ca0", label="RGB available during RTAB Info gap")
for positions, color in [(rp, "#1676b8"), (tp, "#d36a24")]:
    ax.scatter(*positions[0, :2], marker="s", color=color, s=40)
    for k in np.linspace(10, len(positions) - 1, 12, dtype=int):
        ax.annotate("", xy=positions[k, :2], xytext=positions[k - 8, :2], arrowprops={"arrowstyle": "->", "color": color})
for pair in pairs:
    i, j = pair["query_index"], pair["reference_index"]
    ax.scatter(*qp[i, :2], s=36, facecolors="white", edgecolors="black", zorder=5)
    ax.annotate(pair["label"], qp[i, :2], xytext=(6, 5), textcoords="offset points", fontweight="bold")
    ax.plot([qp[i, 0], rp[j, 0]], [qp[i, 1], rp[j, 1]], "k:", linewidth=.7)
ax.set(title="Manual preview only: path overlap is NOT accuracy", xlabel="reference map X / m", ylabel="reference map Y / m")
ax.set_aspect("equal"); ax.grid(alpha=.25); ax.legend(fontsize=8, loc="best")
for row, values, label in [(0, nearest_distance, "nearest reference XY distance / m"), (1, nearest_angle, "nearest camera horizontal angle difference / deg")]:
    axes = fig.add_subplot(grid[row, 1])
    axes.scatter(qt, values, s=8, color="#d36a24")
    axes.axvspan(*INFO_GAP_S, alpha=.15, color="#883ca0", label="baseline RTAB Info gap")
    axes.set(xlabel="query RGB time since first baseline LIO / s", ylabel=label)
    axes.grid(alpha=.25); axes.legend(fontsize=8)
    if row == 1:
        axes.axhline(90, color="gray", linestyle=":"); axes.set_ylim(0, 185)
fig.suptitle(f"User transform: yaw={manual['yaw_deg']:.2f} deg, translation={np.round(translation, 3)} m\nNo scale, no fitted correction, no RTAB prior; heading uses test-only fixed camera extrinsics", fontsize=12)
fig.savefig(OUTPUT / "manual_trajectory.png", dpi=150)
plt.close(fig)

# Side-by-side mosaics preserve the actual RGB orientation; no flipping/warping.
font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 18)
title_font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 22)
for panel, filename in [("main", "manual_photo_pairs.png"), ("gap", "manual_gap_photo_pairs.png")]:
    selected = [pair for pair in pairs if pair["panel"] == panel]
    sheet = Image.new("RGB", (1300, 65 + len(selected) * 565), "#eef2f5")
    draw = ImageDraw.Draw(sheet)
    draw.text((12, 8), "Manual-coordinate candidates: actual RGB, NOT confirmed matches", font=title_font, fill="#162b3b")
    draw.text((12, 36), "Left: query 300 RGB | Right: reference 480 node RGB | Opposite headings can show different views", font=font, fill="#455c6c")
    for row, pair in enumerate(selected):
        i, j = pair["query_index"], pair["reference_index"]
        y = 65 + row * 565
        draw.text((12, y), f"{pair['label']}  Query {query[i]['id']}  t={query[i]['elapsed_s']:.2f}s", font=title_font, fill="#aa4e15")
        draw.text((660, y), f"Reference {reference[j]['id']}  t={reference[j]['elapsed_s']:.2f}s", font=title_font, fill="#126a9f")
        for x, node in [(10, query[i]), (650, reference[j])]:
            image = Image.open(OUTPUT / node["image"]).convert("RGB")
            sheet.paste(image, (x, y + 28))
        draw.text((12, y + 513), f"Manual XY={pair['xy_distance_m']:.2f}m | dZ={pair['delta_z_m']:+.2f}m | camera angle={pair['camera_heading_difference_deg']:.1f} deg | Info-gap RGB={pair['inside_baseline_info_gap']}", font=font, fill="#203744")
        draw.text((12, y + 539), "Export's current selection, not a declared correspondence" if pair["label"] == "A" else "Selected by small manual-coordinate distance, not by image similarity", font=font, fill="#61737e")
    sheet.save(OUTPUT / filename)

result = {
    "provenance": {
        "created_utc": datetime.now(timezone.utc).isoformat(), "python": sys.executable,
        "command": f'"{sys.executable}" "{Path(__file__)}"',
        "manual_transform_path": str(MANUAL),
        "manual_transform_sha256": hashlib.sha256(manual_bytes).hexdigest(),
        "alignment_data_sha256": hashlib.sha256(data_bytes).hexdigest(),
        "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "input_fingerprint_matches": fingerprints, "reference_db_baseline_matches": db_fingerprint_matches,
        "all_input_fingerprints_match": all(fingerprints.values()) and db_fingerprint_matches,
        "visual_review_method": "Direct view_image inspection of generated actual-RGB mosaics, 2026-11-06 UTC; observations keyed by image IDs.",
    },
    "manual_transform_applied_without_refitting": manual,
    "summary": summary, "segments": segments, "photo_pairs": pairs, "query_neighbours": rows,
    "limits": [
        "Manual coordinates propose spatial candidates, not true correspondences or absolute pose accuracy.",
        "Current selected_pair is merely the export's UI selection, not a user-declared anchor or correct match.",
        "Camera heading is horizontal optical +Z from fixed TEST-ONLY extrinsics; reference uses scan-anchor pose, not exact exposure-time motion correction.",
        "A large heading difference supports a limited shared-view explanation; it does not alone prove why the bag-of-words retrieval scored low.",
        "Distance-selected example photos are not a statistically unbiased image-matching evaluation.",
        "User Z translation remains zero; XY proximity does not establish 3D agreement. Observed varying Z differences are not external height errors.",
        "No feature extraction, retrieval, geometric alignment, replay, ROS or runtime parameter changes are performed.",
    ],
}
(OUTPUT / "manual_analysis.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps({"provenance": result["provenance"], "summary": summary, "pairs": [{k: p[k] for k in ["label", "query_id", "reference_id", "xy_distance_m", "camera_heading_difference_deg"]} for p in pairs]}, ensure_ascii=False, indent=2))
