"""Use callback boundaries, saved nodes and native assembly to distinguish queueing from loss."""
import csv
import json
import re
import sqlite3
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from scipy.ndimage import label

root = Path(__file__).parents[2] / "tests/output"
out, baseline = root / "online_middle_480", root / "online_stride2_480"
start_ns = 1793847187053159200
start_s = start_ns / 1e9


def rows(directory, name):
    with (directory / f"{name}.csv").open() as stream:
        return list(csv.DictReader(stream))


def ints(items, key):
    return np.array([int(row[key]) for row in items], dtype=np.int64)


def pct(values):
    a = np.asarray(values, dtype=float)
    return dict(zip(("min", "p50", "p95", "p99", "max"),
                    np.percentile(a, (0, 50, 95, 99, 100)).tolist()))


def stream_stats(items):
    s, m, c = (ints(items, key) for key in ("source_ns", "mono_ns", "clock_ns"))
    return {"count": len(s), "first_last_s": ((s[[0, -1]] - start_ns) / 1e9).tolist(),
            "source_interval_s": pct(np.diff(s) / 1e9), "receive_interval_s": pct(np.diff(m) / 1e9),
            "clock_minus_stamp_s": pct((c - s) / 1e9)}


def topology(grid, graph):
    g, o, r = grid["grid"], grid["origin"], float(grid["cell_m"])
    x, y = np.floor((graph["xyz"][:, :2] - o) / r).astype(int).T
    valid = (x >= 0) & (x < g.shape[1]) & (y >= 0) & (y < g.shape[0])
    values = g[y[valid], x[valid]]
    labels, _ = label(g == 0)
    components, counts = np.unique(labels[y[valid], x[valid]][values == 0], return_counts=True)
    return {"free": int((g == 0).sum()), "occupied": int((g == 100).sum()), "unknown": int((g == -1).sum()),
            "regular_positions": len(x), "positions_free": int((values == 0).sum()),
            "positions_outside": int((~valid).sum()), "free_components_at_positions": len(components),
            "max_positions_in_one_free_component": int(counts.max(initial=0))}


system = (out / "system.log").read_text(errors="replace")
lio_log = (out / "lio.log").read_text(errors="replace")
events = {k: [] for k in ("INGRESS", "SLOT", "NODE", "MAP")}
for tag, payload in re.findall(r"ONLINE_MIDDLE_(\w+) (\{[^\r\n]*\})", system):
    events[tag].append(json.loads(payload))
ingress, slot, inserted, fusion = (events[k] for k in events)
with sqlite3.connect(f"file:{out / 'localization/rtabmap.db'}?mode=ro", uri=True) as db:
    saved = db.execute("SELECT id,stamp,weight FROM Node ORDER BY id").fetchall()
    payloads = db.execute("SELECT count(image),count(depth),count(scan) FROM Data").fetchone()

# Compare by ID and final DB weight: insertion-time weights are not immutable.
saved_weight = {i: w for i, _, w in saved}
inserted_unique = {n["id"]: n for n in inserted}
converted = sum((saved_weight[i] == -1) != bool(n["middle"])
                for i, n in inserted_unique.items() if i in saved_weight)
saved_middle = [stamp for _, stamp, weight in saved if weight == -1]
last = fusion[-1]
graph = np.load(out / "graph_final.npz")
grid = np.load(out / "map_final.npz")
map_rows, odom, info, clocks = (rows(out, n) for n in ("map", "odom", "info", "clock"))
base_rows = rows(baseline, "map")
base = json.loads((baseline / "summary.json").read_text())

# Interpolate the observed replay clock on the shared Linux monotonic axis.
# Clip at the last clock sample once input stops; this is not hardware E2E.
cm = ints(clocks, "mono_ns")
ct = (ints(clocks, "source_ns") - start_ns) / 1e9
tf_ok = [e for e in ingress if e["tf"]]
not_slotted = Counter(e["stamp_ns"] for e in tf_ok) - Counter(e["stamp_ns"] for e in slot)
unexpected_slots = Counter(e["stamp_ns"] for e in slot) - Counter(e["stamp_ns"] for e in tf_ok)
age_entry = np.interp(ints(ingress, "entry_ns"), cm, ct) - (ints(ingress, "stamp_ns") - start_ns) / 1e9
age_return = np.interp(ints(ingress, "return_ns"), cm, ct) - (ints(ingress, "stamp_ns") - start_ns) / 1e9
src_ingress = (ints(ingress, "stamp_ns") - start_ns) / 1e9
src_maps = (ints(map_rows, "source_ns") - start_ns) / 1e9
ages_maps = (ints(map_rows, "clock_ns") - ints(map_rows, "source_ns")) / 1e9
lio_ms = np.asarray(re.findall(r"\[LIO_FRAME\][^\n]*?total_ms=([\d.]+)", lio_log), dtype=float)
source_odom = ints(odom, "source_ns")

peaks = {}
for line in (out / "process.log").read_text().splitlines():
    fields = line.split()
    if len(fields) == 5:
        _, _, command, rss, _ = fields
        peaks[command] = max(peaks.get(command, 0), int(rss) / 1024)
blocks = []
for begin in range(0, 480, 60):
    end = begin + 60
    mask = (src_maps >= begin) & (src_maps < end)
    received = (src_ingress >= begin) & (src_ingress < end)
    blocks.append({
        "from_s": begin, "to_s": end, "map_count": int(mask.sum()), "map_age_s": pct(ages_maps[mask]),
        "rtab_ingress": int(received.sum()), "ingress_age_s": pct(age_entry[received]),
        "tf_pass_no_slot": sum(n for s, n in not_slotted.items() if begin * 10**9 <= s - start_ns < end * 10**9),
        "db_normal": sum(begin <= stamp - start_s < end and weight != -1 for _, stamp, weight in saved),
        "db_middle": sum(begin <= stamp - start_s < end for stamp in saved_middle),
    })
core_pattern = re.compile(
    r"rtabmap \((\d+)\).*?Conversion=([\d.]+)s, RTAB-Map=([\d.]+)s, Maps update=([\d.]+)s pub=([\d.]+)s"
)
core_rows = [[float(v) * 1000 for v in stages[1:]]
             for stages in core_pattern.findall(system) if float(stages[3]) > 0]
core_ms = np.asarray(core_rows).sum(axis=1)
loop_stamps = [(int(r["source_ns"]) - start_ns) / 1e9 for r in info if int(r["loop_id"])]

result = {
    "wall_play_s": (int((out / "play_end_ns").read_text()) - int((out / "play_start_ns").read_text())) / 1e9,
    "drain_s": (int((out / "drain_end_ns").read_text()) - int((out / "play_end_ns").read_text())) / 1e9,
    "last_clock_s": float(ct[-1]), "last_map_receive_after_last_clock_s": (int(map_rows[-1]["mono_ns"]) - int(cm[-1])) / 1e9,
    "map": stream_stats(map_rows), "lio": stream_stats(odom), "info": stream_stats(info),
    "lio_native_frames": len(lio_ms), "lio_native_ms": pct(lio_ms),
    "lio_source_intervals_over_150ms": int((np.diff(source_odom) > 150_000_000).sum()),
    "lio_timestamp_warning_lines": re.findall(r"[^\n]*(?:imu loop back|lidar loop back|IMU time jump|non-increasing LiDAR)[^\n]*", lio_log),
    "ingress_count": len(ingress), "tf_pass": len(tf_ok), "tf_fail": len(ingress) - len(tf_ok),
    "slot_entries": len(slot), "tf_pass_no_slot": sum(not_slotted.values()), "unmatched_slot_entries": sum(unexpected_slots.values()),
    "ingress_age_s": pct(age_entry), "tf_return_age_s": pct(age_return),
    "input_tf_time_ms": pct((ints(ingress, "return_ns") - ints(ingress, "entry_ns")) / 1e6),
    "slot_conversion_time_ms": pct((ints(slot, "return_ns") - ints(slot, "entry_ns")) / 1e6),
    "inserted_events": len(inserted), "inserted_unique_ids": len(inserted_unique),
    "inserted_ids_missing_from_db": len(inserted_unique.keys() - saved_weight.keys()),
    "db_ids_missing_from_inserted": len(saved_weight.keys() - inserted_unique.keys()),
    "inserted_vs_db_middle_weight_mismatches": converted,
    "db_normal": len(saved) - len(saved_middle), "db_middle": len(saved_middle),
    "db_first_last_s": [saved[0][1] - start_s, saved[-1][1] - start_s], "db_payload_counts_image_depth_scan": payloads,
    "final_graph_nodes": len(graph["ids"]), "final_graph_native_middle_ids": sum(saved_weight[int(i)] == -1 for i in graph["ids"]),
    "saved_middle_past_last_assembly_anchor": sum(stamp > last["anchor_stamp"] + 1e-6 for stamp in saved_middle),
    "fusion_calls": len(fusion), "final_fusion": last, "max_bracket_pending": max(m["pending"] for m in fusion),
    "max_pending_source_age_s": max((m["anchor_stamp"] - m["pending_oldest_stamp"] for m in fusion if m["pending"]), default=0.0),
    "peak_middle_placed_not_assembled": max(m["middle_placed"] - m["middle_assembled"] for m in fusion),
    "first_free_s": next(((int(r["source_ns"]) - start_ns) / 1e9 for r in map_rows if int(r["free"])), None),
    "timers_ms": {k: pct([m[k] for m in fusion]) for k in ("pose_ms", "native_ms", "assemble_ms")},
    "normal_core_callback_ms": pct(core_ms), "normal_core_callbacks_over_1s": int((core_ms > 1000).sum()),
    "loop_closure_source_s": loop_stamps, "proximity_reports": sum(int(r["proximity_id"]) > 0 for r in info),
    "peak_rss_mib": peaks, "minutes": blocks, "final_grid": topology(grid, graph),
    "baseline": {"map": base["online_map"], "grid": base["online_stride2"], "db": base["saved_nodes_by_is_intermediate"],
                 "native_map_update_ms": base["native_map_update_ms"], "peak_rss_mib": base["peak_rss_mib_by_command"]},
}
result["timers_ms"]["native_non_assembly_ms"] = pct([m["native_ms"] - m["assemble_ms"] for m in fusion])
(out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")

fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
bt = (ints(base_rows, "source_ns") - start_ns) / 1e9
axes[0].plot(bt, (ints(base_rows, "clock_ns") - ints(base_rows, "source_ns")) / 1e9, label="Previous: ordinary only", color="#586573")
axes[0].plot(src_maps, ages_maps, label="With intermediate nodes", color="#166bb1")
axes[0].set_ylabel("Map age (s)")
axes[0].legend(loc="upper left")
centers = np.arange(30, 480, 60)
axes[1].bar(centers - 12, [b["rtab_ingress"] for b in blocks], width=20, color="#91b2ce", label="Synchronized input offered")
axes[1].bar(centers + 12, [b["tf_pass_no_slot"] for b in blocks], width=20, color="#be543e", label="TF passed, no work slot")
axes[1].set_ylabel("Frames / 60 s")
axes[1].legend(loc="upper left")
ft = [m["anchor_stamp"] - start_s for m in fusion]
axes[2].plot(ft, [m["middle_accepted"] for m in fusion], color="#ce8f15", label="Accepted intermediate IDs")
axes[2].plot(ft, [m["middle_assembled"] for m in fusion], "--", color="#248357", label="Native fused intermediate IDs")
axes[2].set(xlabel="Recording source time (s)", ylabel="Cumulative IDs")
axes[2].legend(loc="upper left")
for event in loop_stamps:
    axes[0].axvline(event, color="#ebaa43", alpha=.24)
fig.tight_layout()
fig.savefig(out / "backlog.png", dpi=160)
plt.close(fig)

fig, axes = plt.subplots(1, 2, figsize=(12, 7), sharex=True, sharey=True)
palette = ListedColormap(["#d5dbe0", "#ffffff", "#28323b"])
for ax, directory, title in zip(axes, (baseline, out), ("Previous: ordinary only", "With intermediate nodes")):
    m, p = np.load(directory / "map_final.npz"), np.load(directory / "graph_final.npz")
    g, (x, y), cell = m["grid"], m["origin"], float(m["cell_m"])
    h, w = g.shape
    ax.imshow(np.where(g == -1, 0, np.where(g == 0, 1, 2)), origin="lower",
              extent=(x, x + w * cell, y, y + h * cell), cmap=palette, vmin=0, vmax=2, interpolation="nearest")
    ax.plot(*p["xyz"][:, :2].T, color="#d98e25", linewidth=.8)
    ax.set(title=f"{title}\nFree cells: {(g == 0).sum():,}", xlabel="Map X (m)", aspect="equal")
axes[0].set_ylabel("Map Y (m)")
fig.suptitle("Online 0.3 m grids | white: Free, dark: Occupied, grey: Unknown, orange: pose graph")
fig.tight_layout()
fig.savefig(out / "online_map_comparison.png", dpi=160)
