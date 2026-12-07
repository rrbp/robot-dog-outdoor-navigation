"""Plot completed RGB-frame-heldout localization, without running any ROS nodes."""
from pathlib import Path
import json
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

ROOT = Path(__file__).parents[2]
OUTPUT = ROOT / "tests/output/heldout_localization"
MODE = "proximity_comparison"  # Other modes: "ungated_comparison", "baseline".
MAP = ROOT / "tests/output/terrain_sampling/grid_coarse/navigation"
POSES = ROOT / "tests/output/navigation_obstacles/optimized_poses.json"
COLORS = ["#b66a15", "#8157b4", "#087da0"]
STATE_COLORS = {"OK": "#30a36b", "NO_MATCH": "#a3aab2", "NO_EVENT": "#e2e5e9",
                "LOST": "#d95e59", "DEGRADED": "#e7a136"}

if MODE in ["ungated_comparison", "proximity_comparison"]:
    proximity = MODE == "proximity_comparison"
    folder = OUTPUT / ("ungated_proximity" if proximity else "ungated")
    comparison = json.loads((folder / "comparison.json").read_text(encoding="utf-8"))
    labels = ["Static false", "First loop → true"] if proximity else ["Old: gated", "New: ungated"]
    results = comparison["windows"]
    if proximity:
        results = [dict(window, old=window["methods"]["ungated"],
                        new=window["methods"]["ungated_proximity"]) for window in results]
    run_colors = {"old": "#557ca5", "new": "#d98636"}
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(4, 3, figsize=(17, 13), facecolor="white")
    fig.subplots_adjust(left=.065, right=.985, bottom=.19, top=.82, hspace=.77, wspace=.30)
    metrics = [
        ("native_to_adapter_probe_ms_percentiles", "Native → output receipt", "Probe wall interval (ms)"),
        ("source_rgb_to_adapter_ms_percentiles", "RGB publish → output pose", "Wall latency (ms)"),
    ]
    count_max = max(run[key] for window in results for run in [window["old"], window["new"]]
                    for key in ["native_pose_count", "adapter_pose_count"])
    residual_max = max(window[mode][f"{layer}_{dimension}_m_percentiles"]["p95"]
                       for window in results for mode in ["old", "new"]
                       for layer in ["native", "adapter"] for dimension in ["3d", "xy"])

    for column, window in enumerate(results):
        count_ax = axes[0, column]
        count_ax.set_title(f"Window {chr(65 + column)}  |  source {window['offset_s']}–{window['offset_s'] + 25} s\n"
                           "Native and downstream pose messages", loc="left", fontweight="bold", fontsize=11, pad=13)
        for mode, shift in [("old", -.17), ("new", .17)]:
            values = [window[mode][key] for key in ["native_pose_count", "adapter_pose_count"]]
            bars = count_ax.bar(np.arange(2) + shift, values, width=.30, color=run_colors[mode])
            count_ax.bar_label(bars, padding=3, fontsize=10)
        count_ax.set_xticks([0, 1], ["Native RTAB pose", "Forwarded output pose"])
        count_ax.set_ylabel("Messages received")
        count_ax.set_ylim(0, count_max * 1.25)
        count_ax.grid(axis="y", alpha=.17)
        count_ax.set_axisbelow(True)

        # Paired probe receipts use full-message occurrence matching in analysis.
        # Negative observations, if present, are retained rather than clipped.
        for row, (key, title, ylabel) in enumerate(metrics, start=1):
            ax = axes[row, column]
            for position, mode in enumerate(["old", "new"]):
                stats = window[mode][key]
                ax.bar(position, stats["median"], width=.48, color=run_colors[mode])
                ax.plot([position, position], [stats["median"], stats["p95"]], color=run_colors[mode], linewidth=2)
                ax.scatter(position, stats["p95"], marker="D", s=34, color=run_colors[mode], edgecolor="#ffffff", zorder=4)
                median_label = f"{stats['median']:.2f}" if abs(stats["median"]) < 10 else f"{stats['median']:.0f}"
                p95_label = f"{stats['p95']:.2f}" if abs(stats["p95"]) < 10 else f"{stats['p95']:.0f}"
                ax.annotate(median_label, (position, stats["median"]), xytext=(-28, 4),
                            textcoords="offset points", ha="right", fontsize=9)
                ax.annotate(p95_label, (position, stats["p95"]), xytext=(8, 4),
                            textcoords="offset points", fontsize=9)
            top = max(item[mode][key]["p95"] for item in results for mode in ["old", "new"])
            bottom = min(0, min(item[mode][key]["median"] for item in results for mode in ["old", "new"]))
            ax.set_ylim(bottom - (top - bottom) * .08, top + (top - bottom) * .25)
            ax.set_xlim(-.7, 1.7)
            ax.set_xticks([0, 1], labels)
            ax.set_ylabel(ylabel)
            if row == 2:
                pairs = [f"{window[mode]['rgb_only_exact_stamp_pairs']['pose']}/{window[mode]['adapter_pose_count']}"
                         for mode in ["old", "new"]]
                title += (f"\nExact RGB-stamp coverage: static {pairs[0]}, switched {pairs[1]}" if proximity
                          else f"\nExact RGB-stamp coverage: old {pairs[0]}, new {pairs[1]}")
                if proximity:
                    maxima = [window[mode][key]["max"] for mode in ["old", "new"]]
                    title += f"\nMaximum: {maxima[0]:.0f} / {maxima[1]:.0f} ms (static / switched)"
            ax.set_title(title, loc="left", fontsize=10, pad=10)
            ax.axhline(0, color="#8a969f", linewidth=.6)
            ax.grid(axis="y", alpha=.17)
            ax.set_axisbelow(True)

        residual_ax = axes[3, column]
        # Internal reference is the same fixed optimized graph, with no extra fit.
        # Native and forwarded subsets can differ in the old gated run.
        keys = ["native_3d_m_percentiles", "adapter_3d_m_percentiles",
                "native_xy_m_percentiles", "adapter_xy_m_percentiles"]
        for mode, shift in [("old", -.17), ("new", .17)]:
            stats = [window[mode][key] for key in keys]
            positions = np.arange(4) + shift
            medians = [item["median"] for item in stats]
            p95 = [item["p95"] for item in stats]
            residual_ax.bar(positions, medians, width=.30, color=run_colors[mode])
            residual_ax.vlines(positions, medians, p95, color=run_colors[mode], linewidth=1.6)
            residual_ax.scatter(positions, p95, marker="D", s=23, color=run_colors[mode], edgecolor="white", linewidth=.5, zorder=4)
        residual_ax.set_xticks(np.arange(4), ["Native\n3D", "Output\n3D", "Native\nXY", "Output\nXY"])
        residual_ax.set_ylim(0, residual_max * 1.18)
        residual_ax.set_ylabel("Internal position residual (m)")
        residual_ax.set_title("Fixed-graph residuals (not ground truth)", loc="left", fontsize=11, pad=10)
        residual_ax.grid(axis="y", alpha=.17)
        residual_ax.set_axisbelow(True)

    if proximity:
        for column, window in enumerate(results):
            lines = []
            for mode, label in zip(["old", "new"], labels):
                pose = window[mode]["native_to_adapter"]
                odom = window[mode]["odom_input_to_relay"]
                lines.append(f"{label}: pose exact {pose['matched_occurrences']}/{pose['source_count']}; "
                             f"odom exact {odom['matched_occurrences']}/{odom['source_count']}")
            axes[0, column].text(0, -.30, "\n".join(lines), transform=axes[0, column].transAxes,
                                  fontsize=8, va="top", color="#526370")

    fig.suptitle("Proximity after the first loop | no output gates in either run" if proximity else "Removing the output gate | same three RGB-heldout windows", x=.065, y=.975,
                 ha="left", fontsize=20, fontweight="bold", color="#203747")
    fig.text(.065, .935, "Same 136 / 144 / 248 held-out RGB inputs; Reg=0, saved LIO, no scans, 1×. Native poses and odometry are relayed unchanged." if proximity else "Old: proximity enabled after first visual acceptance.   New: proximity stays false; native poses are forwarded without TTL/TF gates.",
             fontsize=11, color="#526370")
    fig.text(.065, .905, "Only the runtime proximity policy differs; 1 Hz RTAB processing and accepted source frames may still differ between runs." if proximity else "The runtime proximity policy also changed: do not attribute all native residual or core-latency differences to removal of the output gate.",
             fontsize=11, color="#8a5123")
    fig.legend(handles=[Patch(facecolor=run_colors["old"], label="Ungated: static false" if proximity else "Old gated run"),
                        Patch(facecolor=run_colors["new"], label="Ungated: first loop → true" if proximity else "New ungated run"),
                        Patch(facecolor="#9ca7af", label="Bar = median (counts in first row)"),
                        Line2D([0], [0], color="#687884", marker="D", linestyle="none", label="Diamond = P95")],
               loc="upper left", bbox_to_anchor=(.058, .88), ncol=4, frameon=False, fontsize=10)
    fig.text(.065, .095, ("Native receipt → output receipt is a same-probe wall observation, not adapter CPU runtime. RGB publish → output uses full RGB logs.\n"
                        "Bars are medians; diamonds are P95. Full observed RGB → output maxima appear in the latency panel headings.\n"
                        "Exact-message counts do not imply continuously fresh localization; source input is identical, processed frame subsets need not be." if proximity else "Latency is observed at the probe: native receipt → output receipt is not a direct adapter CPU timer. RGB publish → output excludes sensors, FAST and control.\n"
                       "Statistics use each run's received messages; source RGB/depth selection is the same, but RTAB processing and accepted subsets can differ.\n"
                       "All output poses have exact RGB-stamp timing. Window B still has a ~2 s tail: new P95 2016 ms, maximum 2169 ms."),
             fontsize=10, color="#526370", linespacing=1.6)
    fig.text(.065, .035, "New NO_MATCH/OK are events with no TTL, not continuous freshness or health; no 100% availability claim is plotted.\n"
                       "Same-recording optimized trajectory is an internal reference, not independent truth. Saved LIO/depth are not held out; formal Reg=2 remains untested.",
             fontsize=10, color="#526370", linespacing=1.6)
    fig.savefig(folder / "comparison.png", dpi=175, facecolor="white")
    plt.close(fig)
    print(folder / "comparison.png")
    sys.exit(0)

analysis = json.loads((OUTPUT / "analysis.json").read_text(encoding="utf-8"))
windows = json.loads((OUTPUT / "windows.json").read_text(encoding="utf-8"))
grid = yaml.safe_load((MAP / "nav_grid.yaml").read_text(encoding="utf-8"))
pixels = np.asarray(Image.open(MAP / "nav_grid.pgm"))
display = np.zeros(pixels.shape, dtype=np.uint8)
display[pixels == 205] = 1
display[pixels == 0] = 2
nodes = json.loads(POSES.read_text(encoding="utf-8"))["nodes"]
trajectory = np.asarray([np.asarray(node["map_from_base_link"])[:2, 3] for node in nodes])

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                     "axes.spines.top": False, "axes.spines.right": False})
fig = plt.figure(figsize=(19, 10), facecolor="white")
layout = fig.add_gridspec(3, 4, width_ratios=[1.45, 1, 1, 1],
                         height_ratios=[1.25, 1, .43],
                         left=.045, right=.985, top=.82, bottom=.19,
                         wspace=.40, hspace=.60)
map_ax = fig.add_subplot(layout[:, 0])
x, y, _ = grid["origin"]
resolution = grid["resolution"]
height, width = pixels.shape
map_ax.imshow(display, origin="upper", interpolation="nearest",
              extent=[x, x + width * resolution, y, y + height * resolution],
              cmap=ListedColormap(["#ffffff", "#eef0f1", "#b6bdc3"]), vmin=0, vmax=2)
map_ax.plot(trajectory[:, 0], trajectory[:, 1], color="#8b969e", linewidth=.6, alpha=.65)
map_ax.set_xlim(trajectory[:, 0].min() - 8, trajectory[:, 0].max() + 8)
map_ax.set_ylim(trajectory[:, 1].min() - 8, trajectory[:, 1].max() + 8)
map_ax.set_aspect("equal")
map_ax.set_title("Fixed dense45 map\nReference vs native estimate", loc="left", fontweight="bold", pad=12)
map_ax.set_xlabel("Map X (m)")
map_ax.set_ylabel("Map Y (m)")

for index, (window, result, color) in enumerate(zip(windows, analysis["windows"], COLORS)):
    folder = OUTPUT / f"offset_{window['offset_s']}"
    received = [json.loads(line) for line in (folder / "received.jsonl").read_text(encoding="utf-8").splitlines()]
    published = [json.loads(line) for line in (folder / "published.jsonl").read_text(encoding="utf-8").splitlines()]
    n_rgb = sum(row["topic"] == "/camera/color/image_raw" for row in published)
    n_info = sum(row["topic"] == "info" for row in received)

    # These positions already share the saved map frame; no alignment is fitted.
    residuals = result["internal_consistency"]
    estimate = np.asarray([row["estimated_position"] for row in residuals])
    reference = np.asarray([row["reference_interpolated_position"] for row in residuals])
    source_t = np.asarray([(row["stamp_ns"] - window["start_ns"]) / 1e9 for row in residuals])
    map_ax.plot(reference[:, 0], reference[:, 1], color=color, linewidth=3.3, alpha=.85)
    map_ax.plot(estimate[:, 0], estimate[:, 1], color="#192d3c", linewidth=1.1,
                linestyle="--", marker=".", markersize=3)
    map_ax.scatter(reference[0, 0], reference[0, 1], color=color, edgecolor="white", s=60, zorder=5)
    map_ax.annotate(f"{chr(65 + index)}: {window['offset_s']} s", reference[0, :2],
                    xytext=(9, 10), textcoords="offset points", color=color, fontweight="bold",
                    bbox={"facecolor": "white", "alpha": .88, "edgecolor": "none", "pad": 2})

    error_ax = fig.add_subplot(layout[0, index + 1])
    error_ax.plot(source_t, [row["translation_norm_m"] for row in residuals],
                  color="#245b99", linewidth=1.8, marker=".", label="3D residual")
    error_ax.plot(source_t, [row["xy_norm_m"] for row in residuals],
                  color="#c97528", linewidth=1.5, linestyle="--", label="XY residual")
    error_ax.set_title(f"{chr(65 + index)}  |  source {window['offset_s']}–{window['offset_s'] + 25} s\n"
                       f"{n_rgb} held-out RGB frames\n{len(residuals)} matched native poses",
                       loc="left", color=color, fontweight="bold", fontsize=10, pad=12)
    error_ax.set_ylim(0, .50)
    error_ax.set_xlim(0, 25)
    error_ax.set_ylabel("Position residual (m)")
    error_ax.set_xlabel("Source seconds from window start")
    error_ax.grid(alpha=.18)
    error_ax.text(.03, .94, f"3D median {result['internal_translation_m_percentiles']['median']:.3f} m",
                  transform=error_ax.transAxes, va="top", fontsize=9)
    if index == 0:
        error_ax.legend(loc="lower right", fontsize=8, framealpha=.9)

    # Latency is a wall duration; the plotted x coordinate remains RGB source time.
    # The analysis joins Info to RGBD's embedded RGB stamp, not its outer header.
    latency = result["latency"]
    latency_ax = fig.add_subplot(layout[1, index + 1])
    latency_t = [(row["stamp_ns"] - window["start_ns"]) / 1e9 for row in latency]
    latency_ax.plot(latency_t, [row["last_pair_publish_to_info_ms"] for row in latency],
                    color="#137969", marker=".", linewidth=1.5)
    latency_ax.set_xlim(0, 25)
    latency_ax.set_ylim(0, 2600)
    latency_ax.set_yticks([0, 500, 1000, 1500, 2000, 2500])
    latency_ax.set_ylabel("Pair publish → Info (wall ms)")
    latency_ax.set_xlabel("Source seconds from window start")
    latency_ax.grid(alpha=.18)
    stats = result["last_pair_publish_to_info_ms_percentiles"]
    latency_ax.set_title(f"Exact RGB-stamp pairs: {len(latency)}/{n_info}\n"
                         f"median {stats['median']:.0f} ms  |  max {stats['max']:.0f} ms",
                         loc="left", fontsize=10, pad=10)

    # Only the 25-second input interval is shown; post-EOF aging is excluded.
    # Hold recorded events until the next sample; this does not imply freshness.
    status_ax = fig.add_subplot(layout[2, index + 1])
    for segment in result["status_segments"]:
        status_ax.broken_barh([(segment["start_s"], segment["end_s"] - segment["start_s"])],
                              (.25, .5), facecolors=STATE_COLORS[segment["state"]])
    status_ax.set_xlim(0, 25)
    status_ax.set_ylim(0, 1)
    status_ax.set_yticks([])
    status_ax.set_xticks([0, 5, 10, 15, 20, 25])
    status_ax.set_xlabel("Wall seconds from playback start", fontsize=9)
    status_ax.set_title(f"Adapter status  |  first OK +{result['first_adapter_ok_wait_from_first_rgb_wall_s']:.2f} s*",
                        loc="left", fontsize=9)

map_ax.legend(handles=[Line2D([0], [0], color="#6c7f91", linewidth=3, label="Reference (window color)"),
                       Line2D([0], [0], color="#192d3c", linestyle="--", marker=".", label="Native accepted pose"),
                       Patch(facecolor="#ffffff", edgecolor="#9aa4ac", label="Free"),
                       Patch(facecolor="#b6bdc3", label="Occupied"),
                       Patch(facecolor="#eef0f1", edgecolor="#d1d5d8", label="Unknown")],
               loc="lower right", fontsize=8, framealpha=.95)
fig.suptitle("RGB-frame-heldout localization | three 25-second windows", x=.045, y=.965,
             ha="left", fontsize=21, fontweight="bold", color="#203747")
fig.text(.045, .915, "Same recording; saved LIO + depth are not independently held out. Visual-only subchain (Reg=0), not formal visual+ICP (Reg=2).",
         fontsize=11, color="#526370")
fig.legend(handles=[Patch(facecolor=STATE_COLORS[state], label=state) for state in STATE_COLORS],
           loc="lower right", bbox_to_anchor=(.985, .085), ncol=2, frameon=False, fontsize=10)
fig.text(.045, .090, "Reference = interpolation of the fixed optimized trajectory, not independent ground truth. No extra trajectory alignment.\n"
                    "Latency = later RGB/depth publish → RTAB Info receipt (wall duration); excludes sensor capture, FAST and control.",
         fontsize=10, color="#526370", linespacing=1.6)
fig.text(.045, .032, "State bars hold recorded events during input only, not a freshness guarantee. Old logs retain old gate semantics. *First OK is timed from first RGB publish.\n"
                    "Map connectivity, small internal residuals and visual matches do not establish robot-safe traversal or cross-session accuracy.",
         fontsize=10, color="#526370", linespacing=1.6)
fig.savefig(OUTPUT / "localization_overview.png", dpi=175, facecolor="white")
plt.close(fig)
print(OUTPUT / "localization_overview.png")
