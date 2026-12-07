"""Analyze an authorized 480 s reference / 300 s query replay, not absolute accuracy.

All transforms are map<-odom or odom<-base; XYZ are meters, quaternions xyzw.
The 300 s query predates the 480 s recording. Roles are assigned offline, not
evidence that the robot returned after the reference recording or started at an
arbitrary unknown location. No result is fed back to the localization process.
"""
from collections import Counter
from datetime import datetime, timezone
from importlib.metadata import version
from io import BytesIO
from pathlib import Path
import csv
import hashlib
import json
import os
import sqlite3
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation, Slerp
import yaml


ROOT = Path(__file__).parent.parent
RUN = Path(os.environ.get("CROSS_SESSION_OUTPUT", str(ROOT / "tests/output/cross_session_480map_300query")))
REFERENCE = Path(os.environ.get("CROSS_SESSION_REFERENCE", str(ROOT / "maps/lite3_480s_frozen")))
OUTPUT = RUN / "evaluation"
TIME_BIN_SECONDS = 30.0
OUTPUT.mkdir(parents=True, exist_ok=True)


def odom_at(stamps, odometry):
    """Interpolate the measured odom trajectory at observation times (s).

    Position is linear in time; orientation follows the shortest rotation arc.
    Callers use only times covered by the saved LIO samples, not extrapolation.
    """
    position = np.column_stack([np.interp(stamps, odometry[:, 0], odometry[:, axis]) for axis in [1, 2, 3]])
    orientation = Slerp(odometry[:, 0], Rotation.from_quat(odometry[:, 4:8]))(stamps)
    return position, orientation


# Read compact probe outputs. Frozen reference is opened immutable/read-only;
# neither its trajectory nor its RGB images are supplied to the running query.
info = json.loads((RUN / "info.json").read_text())
states = json.loads((RUN / "states.json").read_text())
graphs = json.loads((RUN / "graphs.json").read_text())
tf_changes = json.loads((RUN / "map_to_odom.json").read_text())
localization = json.loads((RUN / "localization_poses.json").read_text())
query_frames = json.loads((RUN / "query_frames.json").read_text())
odometry = np.asarray(json.loads((RUN / "odometry.json").read_text()), dtype=float)
# ros2 param dump writes a ROS_LOCALHOST_ONLY warning before the YAML document.
parameter_text = (RUN / "parameters.yaml").read_text()
parameters = yaml.safe_load(parameter_text[parameter_text.index("/rtabmap/rtabmap:"):])["/rtabmap/rtabmap"]["ros__parameters"]
initial_appearance_gate = min(float(parameters["Rtabmap/LoopThr"]), float(parameters["RGBD/AggressiveLoopThr"]))
reference_poses = {int(key): np.asarray(value) for key, value in
                   json.loads((REFERENCE / "semantic_keyframes/optimized_poses.json").read_text()).items()}
database = sqlite3.connect("file:" + (REFERENCE / "rtabmap.db").as_posix() + "?mode=ro&immutable=1", uri=True)
reference_nodes = [(node_id, stamp) for node_id, stamp in database.execute("SELECT id,stamp FROM Node ORDER BY stamp")
                   if node_id in reference_poses]
reference_xyz = np.asarray([reference_poses[node_id][:3, 3] for node_id, _ in reference_nodes])

start, end = odometry[0, 0], odometry[-1, 0]
info_stamps = np.asarray([row["stamp"] for row in info])
info_intervals = np.diff(info_stamps)
visual = [row for row in info if row["loop_closure_id"] > 0]
proximity = [row for row in info if row["proximity_detection_id"] > 0]
accepted = [row for row in info if row["loop_closure_id"] > 0 or row["proximity_detection_id"] > 0]
accepted_stamps = np.asarray([row["stamp"] for row in accepted])
first = visual[0] if visual else None
all_history_ids = [int(row[key]) for row in info for key in ["loop_closure_id", "proximity_detection_id"] if row[key] > 0]

# State occupancy is integrated in source/ROS time, clipped to real LIO support.
# Repeated timestamps during EOF drain contribute zero duration, not extra trials.
state_clock = np.asarray([row["clock_ns"] * 1e-9 for row in states])
state_right = np.r_[state_clock[1:], end]
durations = np.maximum(0.0, np.minimum(state_right, end) - np.maximum(state_clock, start))
state_duration = Counter()
for row, duration in zip(states, durations):
    state_duration[row["state"]] += float(duration)
state_segments = []
for row, left, right in zip(states, state_clock, state_right):
    left, right = max(left, start), min(right, end)
    if right <= left:
        continue
    if state_segments and state_segments[-1]["state"] == row["state"] and abs(state_segments[-1]["end_stamp"] - left) < 1e-6:
        state_segments[-1]["end_stamp"] = float(right)
    else:
        state_segments.append({"state": row["state"], "start_stamp": float(left), "end_stamp": float(right)})
for segment in state_segments:
    segment["duration_s"] = segment["end_stamp"] - segment["start_stamp"]

bins = []
for left in np.arange(start, end, TIME_BIN_SECONDS):
    right = min(left + TIME_BIN_SECONDS, end)
    selected = [row for row in info if left <= row["stamp"] < right]
    bins.append({"query_elapsed_start_s": float(left - start), "query_elapsed_end_s": float(right - start),
                 "info_count": len(selected), "visual_accept_count": sum(row["loop_closure_id"] > 0 for row in selected),
                 "proximity_accept_count": sum(row["proximity_detection_id"] > 0 for row in selected),
                 "accepted_observation_count": sum(row["loop_closure_id"] > 0 or row["proximity_detection_id"] > 0 for row in selected)})
supported_accept_stamps = accepted_stamps[(accepted_stamps >= start) & (accepted_stamps <= end)]
gap_boundaries = np.r_[start, supported_accept_stamps, end]
gaps = [{"start_stamp": float(a), "end_stamp": float(b), "duration_s": float(b - a),
         "kind": "no_accept_entire_interval" if not len(supported_accept_stamps) else
                 "before_first_accept" if i == 0 else "after_last_accept" if i == len(gap_boundaries) - 2 else "between_accepts"}
        for i, (a, b) in enumerate(zip(gap_boundaries[:-1], gap_boundaries[1:]))]

summary = {
    "scope": "One independent-recording offline reference/query pair; no supplied measured initial pose; not an arbitrary-start or multi-trial success-rate study.",
    "coordinates": "All overlaid trajectories use frozen 480 s map coordinates. XYZ meters; plotted roll/pitch/yaw degrees; quaternions xyzw.",
    "recording_roles": {"reference": "later recorded 480 s dataset", "query": "earlier recorded 300 s dataset"},
    "source_interval": {"first_lio_stamp": float(start), "last_lio_stamp": float(end), "span_s": float(end - start),
                        "lio_count": len(odometry), "first_info_stamp": float(info_stamps[0]), "last_info_stamp": float(info_stamps[-1]),
                        "info_count": len(info), "info_interval_s_median": float(np.median(info_intervals)),
                        "info_interval_s_max": float(info_intervals.max()),
                        "info_gaps_over_2s": [{"previous_stamp": float(a), "next_stamp": float(b), "interval_s": float(b - a)}
                                               for a, b in zip(info_stamps[:-1], info_stamps[1:]) if b - a > 2.0],
                        "lio_interval_s_max": float(np.diff(odometry[:, 0]).max())},
    "interface_evidence": {"visual_accept_count": len(visual), "proximity_accept_count": len(proximity),
                           "accepted_observation_count": len(accepted),
                           "accepted_observations_inside_lio_source_interval": len(supported_accept_stamps),
                           "accepts_per_info": len(accepted) / len(info),
                           "unique_accepted_reference_ids": sorted(set(all_history_ids)),
                           "accepted_reference_id_counts": dict(Counter(all_history_ids)),
                           "accepted_ids_outside_reference": sorted(set(all_history_ids) - reference_poses.keys()),
                           "localization_pose_count": len(localization), "map_to_odom_changed_tf_messages": len(tf_changes)},
    "state_evidence": {"sample_counts": dict(Counter(row["state"] for row in states)),
                       "source_seconds": dict(state_duration),
                       "source_fraction": {key: value / (end - start) for key, value in state_duration.items()},
                       "observed_source_seconds": sum(state_duration.values()),
                       "segments": state_segments,
                       "interpretation": "Software freshness states, not independent localization correctness trials; EOF stopped-clock samples have zero weight."},
    "time_bins": bins,
    "no_accept_intervals": gaps,
    "longest_no_accept_s": max(row["duration_s"] for row in gaps),
    "first_visual_accept": None,
    "geometry_claim": "No external trajectory or independently surveyed scene truth. Accepted matches, covariances and internal residuals establish software/internal consistency only.",
    "diagnostic_limits": ["The first accepted visual alignment establishes coordinates; its size is not a drift-correction error. Earlier numerical map-to-odom output is not localization evidence.",
                          "Later corrected-vs-fixed-LIO differences measure the effect of map corrections, not accuracy improvement.",
                          "Reference poses are estimated and may themselves be distorted; map agreement is not external truth.",
                          "Photograph pairs support manual place inspection, not a numerical ground-truth pose.",
                          "No separate 300 s map alignment is used as initialization or evaluation ground truth."]}

# Keep available RTAB diagnostics verbatim. Zero/default or missing metrics are
# not synthesized as zero residuals, and no post-fit residual is called truth.
event_rows = []
for row in info:
    candidate_id = next((int(value) for key, value in row["stats"].items() if key.startswith("Loop/Highest_hypothesis_id/")), 0)
    candidate_value = next((float(value) for key, value in row["stats"].items() if key.startswith("Loop/Highest_hypothesis_value/")), 0.0)
    event_rows.append({"stamp": row["stamp"], "query_elapsed_s": row["stamp"] - start, "ref_id": row["ref_id"],
                       "loop_closure_id": row["loop_closure_id"], "proximity_detection_id": row["proximity_detection_id"],
                       "highest_candidate_id": candidate_id, "highest_candidate_score": candidate_value,
                       "processing_age_source_s": row["clock_ns"] * 1e-9 - row["stamp"],
                       "stats": row["stats"]})
(OUTPUT / "events.json").write_text(json.dumps(event_rows, indent=2))
summary["retrieval_diagnostics"] = {
    "observations_with_reference_candidate": sum(row["highest_candidate_id"] in reference_poses for row in event_rows),
    "rejected_hypothesis_stat_count": sum(any(key.startswith("Loop/RejectedHypothesis/") and value > 0
                                              for key, value in row["stats"].items()) for row in info),
    "highest_candidate_score_max": max(row["highest_candidate_score"] for row in event_rows),
    "runtime_loop_threshold": float(parameters["Rtabmap/LoopThr"]),
    "runtime_aggressive_threshold": float(parameters["RGBD/AggressiveLoopThr"]),
    "initial_unlocalized_appearance_gate": initial_appearance_gate,
    "observations_reaching_initial_gate": sum(row["highest_candidate_score"] >= initial_appearance_gate for row in event_rows),
    "candidate_score_at_least_0_05_count": sum(row["highest_candidate_score"] >= .05 for row in event_rows),
    "candidate_score_at_least_0_11_count": sum(row["highest_candidate_score"] >= .11 for row in event_rows),
    "interpretation": "Highest_hypothesis_value is 1 minus virtual-place posterior, not the selected ID posterior. A candidate may fail the appearance gate before geometry is attempted; unaccepted is not synonymous with geometric rejection or an incorrect physical place."}
summary["internal_metric_ranges"] = {}
metric_keys = sorted({key for row in info for key in row["stats"]
                      if key.startswith(("Loop/Visual_", "Loop/Optimization_", "Loop/Linear_variance/", "Loop/Angular_variance/"))})
for key in metric_keys:
    values = np.asarray([row["stats"][key] for row in info if key in row["stats"]])
    summary["internal_metric_ranges"][key] = {"present_count": len(values), "nonzero_count": int(np.count_nonzero(values)),
                                              "min": float(values.min()), "median": float(np.median(values)), "max": float(values.max())}
summary["internal_metric_interpretation"] = "Verbatim RTAB field units; zero may mean no attempted/retained estimate, not a perfect fit. These post-fit diagnostics cannot prove absolute accuracy or substitute for unrecorded pre-fit residuals."

# Build map-frame trajectories using per-observation graph corrections. The
# reconstruction is retrospective in measurement time, not a low-latency claim.
figure, axes = plt.subplots(2, 2, figsize=(15, 10))
axes[0, 0].plot(reference_xyz[:, 0], reference_xyz[:, 1], color="0.65", label="480 s reference (estimated)")
axes[0, 0].set(xlabel="map x [m]", ylabel="map y [m]", title="Common map coordinates; no ground truth")
axes[0, 0].set_aspect("equal", adjustable="datalim")
axes[0, 1].set(xlabel="Query time from first LIO [s]", ylabel="map z [m]", title="Height: initial alignment versus continuing corrections")
axes[1, 0].set(xlabel="Query time from first LIO [s]", ylabel="Rotation [deg]", title="Map-to-odom correction orientation")
axes[1, 1].set(xlabel="Query time from first LIO [s]", ylabel="Position difference [m]", title="Correction effect, not error to ground truth")

if first is not None:
    first_graph_index = int(np.argmin(np.abs(np.asarray([row["stamp"] for row in graphs]) - first["stamp"])))
    first_graph = graphs[first_graph_index]
    first_rotation = Rotation.from_quat(first_graph["map_to_odom"]["quaternion"])
    first_translation = np.asarray(first_graph["map_to_odom"]["position"])
    fixed_lio = first_rotation.apply(odometry[:, 1:4]) + first_translation
    graph_rows = [row for row in graphs[first_graph_index:] if start <= row["stamp"] <= end]
    graph_stamps = np.asarray([row["stamp"] for row in graph_rows])
    graph_position, graph_orientation = odom_at(graph_stamps, odometry)
    odom_right = np.clip(np.searchsorted(odometry[:, 0], graph_stamps, side="right"), 1, len(odometry) - 1)
    odom_support_intervals = odometry[odom_right, 0] - odometry[odom_right - 1, 0]
    map_rotations = Rotation.from_quat([row["map_to_odom"]["quaternion"] for row in graph_rows])
    map_translations = np.asarray([row["map_to_odom"]["position"] for row in graph_rows])
    corrected_xyz = map_rotations.apply(graph_position) + map_translations
    fixed_at_graph = first_rotation.apply(graph_position) + first_translation
    correction_effect = corrected_xyz - fixed_at_graph
    corrected_rotation = map_rotations * graph_orientation
    fixed_rotation = first_rotation * graph_orientation
    rotation_effect_deg = (corrected_rotation * fixed_rotation.inv()).magnitude() * 180.0 / np.pi
    correction_rpy = map_rotations.as_euler("xyz", degrees=True)

    # Measure each update at the same current odom pose. Subtracting only the
    # translations of two map<-odom transforms depends on the odom origin.
    prior_prediction = map_rotations[:-1].apply(graph_position[1:]) + map_translations[:-1]
    jumps_xyz = corrected_xyz[1:] - prior_prediction
    jumps_angle = (map_rotations[1:] * map_rotations[:-1].inv()).magnitude() * 180.0 / np.pi
    correction_updates = [{"stamp": float(stamp), "query_elapsed_s": float(stamp - start),
                           "same_pose_map_jump_xyz_m": xyz.tolist(), "same_pose_map_jump_norm_m": float(np.linalg.norm(xyz)),
                           "rotation_jump_deg": float(angle)}
                          for stamp, xyz, angle in zip(graph_stamps[1:], jumps_xyz, jumps_angle)]
    np.savez_compressed(OUTPUT / "trajectories.npz", reference_xyz_m=reference_xyz,
                        odom_stamp_s=odometry[:, 0], pure_lio_first_alignment_xyz_m=fixed_lio,
                        corrected_stamp_s=graph_stamps, corrected_xyz_m=corrected_xyz,
                        corrected_quaternion_xyzw=corrected_rotation.as_quat(),
                        fixed_at_corrected_stamp_xyz_m=fixed_at_graph, correction_effect_xyz_m=correction_effect,
                        correction_effect_angle_deg=rotation_effect_deg,
                        map_to_odom_translation_m=map_translations, map_to_odom_quaternion_xyzw=map_rotations.as_quat())
    summary["first_visual_accept"] = {
        "stamp": first["stamp"], "ref_id": first["ref_id"], "history_id": first["loop_closure_id"],
        "source_s_after_first_lio": first["stamp"] - start,
        "source_s_after_first_info": first["stamp"] - info[0]["stamp"],
        "wall_s_after_first_info_receive": (first["wall_ns"] - info[0]["wall_ns"]) * 1e-9,
        "graph_stamp_offset_s": first_graph["stamp"] - first["stamp"],
        "graph_association": "same_source_stamp" if abs(first_graph["stamp"] - first["stamp"]) < 1e-6 else "nearest_source_stamp_approximation",
        "initial_map_from_odom_translation_m": first_translation.tolist(),
        "initial_map_from_odom_quaternion_xyzw": first_rotation.as_quat().tolist(),
        "initial_map_from_odom_rpy_deg": first_rotation.as_euler("xyz", degrees=True).tolist(),
        "proximity_accepts_before_first_visual": sum(row["stamp"] < first["stamp"] for row in proximity),
        "initial_alignment_not_drift_error": True}
    summary["continuing_correction_effect"] = {
        "source": "MapGraph map_to_odom at observation stamp, composed with interpolated LIO at that same stamp.",
        "sample_count": len(graph_rows), "final_xyz_difference_m": correction_effect[-1].tolist(),
        "max_interpolated_lio_bracket_s": float(odom_support_intervals.max()),
        "max_position_difference_m": float(np.linalg.norm(correction_effect, axis=1).max()),
        "max_abs_height_difference_m": float(np.abs(correction_effect[:, 2]).max()),
        "max_orientation_difference_deg": float(rotation_effect_deg.max()),
        "per_observation_updates": correction_updates}
    # Direct localization_pose is published only on accepted localization by
    # this configured wrapper. This checks topic/transform consistency, not
    # position accuracy: both originate from the same RTAB estimate.
    supported_poses = [row for row in localization if graph_stamps[0] <= row["stamp"] <= graph_stamps[-1]]
    if supported_poses:
        pose_stamps = np.asarray([row["stamp"] for row in supported_poses])
        pose_odom_xyz, pose_odom_rotation = odom_at(pose_stamps, odometry)
        pose_graph_index = np.abs(pose_stamps[:, None] - graph_stamps[None, :]).argmin(axis=1)
        reconstructed_xyz = map_rotations[pose_graph_index].apply(pose_odom_xyz) + map_translations[pose_graph_index]
        reconstructed_rotation = map_rotations[pose_graph_index] * pose_odom_rotation
        reported_xyz = np.asarray([row["position"] for row in supported_poses])
        reported_rotation = Rotation.from_quat([row["quaternion"] for row in supported_poses])
        summary["pose_topic_consistency"] = {
            "interpretation": "Same-estimator topic consistency with interpolated LIO, not independent geometric truth.",
            "samples": [{"stamp": float(stamp), "graph_stamp_offset_s": float(graph_stamps[index] - stamp),
                          "position_difference_m": float(np.linalg.norm(delta)), "angle_difference_deg": float(angle)}
                        for stamp, index, delta, angle in zip(pose_stamps, pose_graph_index, reported_xyz - reconstructed_xyz,
                                                             (reported_rotation * reconstructed_rotation.inv()).magnitude() * 180.0 / np.pi)]}
        axes[0, 0].scatter(reported_xyz[:, 0], reported_xyz[:, 1], s=9, alpha=.7, color="#244d78", label="Accepted localization_pose")
        axes[0, 1].scatter(pose_stamps - start, reported_xyz[:, 2], s=9, alpha=.7, color="#244d78", label="Accepted localization_pose")
    axes[0, 0].plot(fixed_lio[:, 0], fixed_lio[:, 1], "--", color="#d68428", label="300 s LIO, first alignment held fixed")
    axes[0, 0].plot(corrected_xyz[:, 0], corrected_xyz[:, 1], color="#1872a6", label="300 s, continuing map correction")
    axes[0, 0].scatter(corrected_xyz[0, 0], corrected_xyz[0, 1], marker="*", s=140, color="#b2182b", label="First accepted visual match")
    axes[0, 1].plot(odometry[:, 0] - start, fixed_lio[:, 2], "--", color="#d68428", label="First alignment held fixed")
    axes[0, 1].plot(graph_stamps - start, corrected_xyz[:, 2], color="#1872a6", label="Continuing map correction")
    for index, name in enumerate(["roll", "pitch", "yaw"]):
        axes[1, 0].plot(graph_stamps - start, np.rad2deg(np.unwrap(np.deg2rad(correction_rpy[:, index]))), label=name)
    axes[1, 1].plot(graph_stamps - start, np.linalg.norm(correction_effect, axis=1), label="3D displacement from fixed-LIO")
    axes[1, 1].plot(graph_stamps - start, correction_effect[:, 2], label="Signed height displacement")
    for axis in axes.flat:
        axis.legend(fontsize=8)
else:
    axes[0, 0].set_title("480 s reference only: no query map trajectory")
    for axis in axes.flat:
        axis.text(.5, .5, "No accepted visual initialization\nNO QUERY MAP TRAJECTORY", transform=axis.transAxes,
                  ha="center", va="center")
for axis in axes.flat:
    axis.grid(alpha=.25)
figure.tight_layout()
figure.savefig(OUTPUT / "trajectory_and_corrections.png", dpi=180)
plt.close(figure)

# Match/state timeline uses source time, never wall samples as independent trials.
figure, axes = plt.subplots(4, 1, figsize=(15, 11), sharex=True)
for rows, y, color, label in [(visual, 2, "#1872a6", "Visual accepted"), (proximity, 1, "#258c47", "Proximity accepted")]:
    axes[0].scatter([row["stamp"] - start for row in rows], [y] * len(rows), s=16, label=label, color=color)
axes[0].set(yticks=[1, 2], yticklabels=["Proximity", "Visual"], title="Accepted interface events (not correctness labels)")
axes[1].scatter([row["stamp"] - start for row in accepted],
                [row["loop_closure_id"] or row["proximity_detection_id"] for row in accepted], s=14)
axes[1].set(ylabel="Reference node ID", title="Where in the reference observation archive were matches accepted?")
if not accepted:
    axes[0].clear()
    axes[0].scatter(info_stamps - start, [row["highest_candidate_score"] for row in event_rows], s=13, color="#1872a6",
                 label="Known-place score = 1 - P(virtual place)")
    axes[0].axhline(initial_appearance_gate, color="#b2182b", linestyle="--",
                    label=f"Initial unlocalized gate = {initial_appearance_gate:g} (runtime parameters)")
    axes[0].set(ylabel="Internal score", title="Zero accepted matches: retrieval scores before geometric verification")
    axes[0].legend(fontsize=8)
    axes[1].clear()
    candidate_rows = [row for row in event_rows if row["highest_candidate_id"] > 0]
    axes[1].scatter([row["stamp"] - start for row in candidate_rows],
                    [row["highest_candidate_id"] for row in candidate_rows], s=14, color="#d68428")
    axes[1].set(ylabel="Candidate reference ID", title="Highest-scoring candidate IDs, none accepted as localization")
state_names = ["UNLOCALIZED", "TRACKING", "ODOM_ONLY", "OBSERVATION_TIMEOUT"]
state_colors = ["#777777", "#258c47", "#d68428", "#b2182b"]
for index, (name, color) in enumerate(zip(state_names, state_colors)):
    bars = [(segment["start_stamp"] - start, segment["duration_s"]) for segment in state_segments if segment["state"] == name]
    axes[2].broken_barh(bars, (index - .35, .7), facecolors=color)
axes[2].set(yticks=range(len(state_names)), yticklabels=state_names, title="State duration clipped to LIO-supported source interval")
axes[3].scatter(info_stamps - start, [row["clock_ns"] * 1e-9 - row["stamp"] for row in info], s=13, label="Info receive clock minus observation stamp")
axes[3].set(xlabel="Query source time from first LIO [s]", ylabel="Source seconds", title="Processing age in ROS/source time")
for axis in axes:
    axis.set_xlim(0, end - start)
    axis.grid(alpha=.25)
figure.tight_layout()
figure.savefig(OUTPUT / "matching_timeline.png", dpi=180)
plt.close(figure)

# Actual query/reference photographs are selected after the run only. Their
# visual agreement is a human-review aid, not a held-out numerical pose metric.
photo_selections = []
if accepted:
    targets = [("first_accept", accepted[0]),
               ("middle_accept", min(accepted, key=lambda row: abs(row["stamp"] - (start + end) / 2))),
               ("last_accept", accepted[-1])]
    for name, row in targets:
        history_id = row["loop_closure_id"] or row["proximity_detection_id"]
        photo_selections.append({"selection": name, "stamp": row["stamp"], "history_id": int(history_id),
                                 "loop_closure_id": row["loop_closure_id"], "proximity_detection_id": row["proximity_detection_id"]})
rejected_candidates = [row for row in event_rows if row["loop_closure_id"] == 0 and row["proximity_detection_id"] == 0
                       and row["highest_candidate_id"] in reference_poses]
if rejected_candidates:
    selections = [("highest_scoring_unaccepted_candidate", rejected_candidates)] if accepted else [
        ("unaccepted_" + name, [row for row in rejected_candidates if left <= row["stamp"] <= right])
        for name, left, right in zip(["early", "middle", "late"], np.linspace(start, end, 4)[:-1], np.linspace(start, end, 4)[1:])]
    for name, candidates in selections:
        if candidates:
            row = max(candidates, key=lambda item: item["highest_candidate_score"])
            photo_selections.append({"selection": name, "stamp": row["stamp"],
                                     "history_id": row["highest_candidate_id"], "candidate_score": row["highest_candidate_score"]})
photo_rows = []
if query_frames and photo_selections:
    figure, axes = plt.subplots(len(photo_selections), 2, figsize=(13, 4.8 * len(photo_selections)), squeeze=False)
    for index, selection in enumerate(photo_selections):
        query = min(query_frames, key=lambda row: abs(row["stamp"] - selection["stamp"]))
        image_bytes = database.execute("SELECT image FROM Data WHERE id=?", (selection["history_id"],)).fetchone()[0]
        reference_image = Image.open(BytesIO(image_bytes)).convert("RGB")
        query_image = Image.open(RUN / query["path"]).convert("RGB")
        reference_path = OUTPUT / f"reference_node_{selection['history_id']}.jpg"
        reference_path.write_bytes(image_bytes)
        gap = query["stamp"] - selection["stamp"]
        axes[index, 0].imshow(query_image)
        axes[index, 1].imshow(reference_image)
        axes[index, 0].set_title(f"{selection['selection']} | query t={selection['stamp'] - start:.2f}s\nActual saved query image; stamp offset {gap:.6f}s")
        axes[index, 1].set_title(f"480 s reference node {selection['history_id']}\nPlace agreement requires manual inspection")
        for axis in axes[index]:
            axis.axis("off")
        photo_rows.append({**selection, "query_image": query["path"], "query_image_stamp": query["stamp"],
                           "query_minus_info_stamp_s": gap, "reference_image": str(reference_path.relative_to(RUN)),
                           "manual_correct_place_assessment": "not_yet_reviewed"})
    figure.tight_layout()
    figure.savefig(OUTPUT / "query_reference_pairs.png", dpi=150)
    plt.close(figure)
summary["photograph_pairs"] = photo_rows
summary["query_photo_count"] = len(query_frames)
summary["photo_evidence_unavailable"] = bool(photo_selections and not query_frames)
database.close()
(OUTPUT / "photo_pairs.json").write_text(json.dumps(photo_rows, indent=2))
(OUTPUT / "analysis.json").write_text(json.dumps(summary, indent=2))
with (OUTPUT / "time_bins.csv").open("w", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(bins[0]))
    writer.writeheader()
    writer.writerows(bins)
(OUTPUT / "analysis_provenance.json").write_text(json.dumps({
    "completed_utc": datetime.now(timezone.utc).isoformat(),
    "python_executable": sys.executable, "python_version": sys.version,
    "command": [sys.executable, *sys.argv], "cwd": str(Path.cwd()),
    "analyzer_path": str(Path(__file__)),
    "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    "output_directory": str(OUTPUT), "reference_directory": str(REFERENCE),
    "package_versions": {name: version(name) for name in ["numpy", "scipy", "matplotlib", "Pillow", "PyYAML"]},
    "read_only_reference": "SQLite mode=ro&immutable=1; reference poses and RGBs read only; outputs confined to experiment evaluation directory."
}, indent=2))
print(json.dumps({"evaluation_directory": str(OUTPUT), "visual_accepts": len(visual), "proximity_accepts": len(proximity),
                  "first_visual": summary["first_visual_accept"], "state_source_seconds": dict(state_duration),
                  "longest_no_accept_s": summary["longest_no_accept_s"]}, indent=2))
