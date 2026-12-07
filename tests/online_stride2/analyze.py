"""Compare the live replay with the fixed C grid and the depth-only control."""
import csv
import json
import re
import sqlite3
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.colors import ListedColormap
from PIL import Image
from scipy.ndimage import label

root = Path(__file__).parents[2]
out = root / "tests/output/online_stride2_480"
ref = root / "maps/lite3_480s_stride4"
control = out / "offline_fixed_c"
start = 1793847187053159200


def rows(name):
    with (out / f"{name}.csv").open() as stream:
        return list(csv.DictReader(stream))


def stats(values):
    a = np.asarray(values, dtype=float)
    return dict(zip(("min", "p50", "p95", "p99", "max"), np.percentile(a, [0, 50, 95, 99, 100]).tolist()))


def numeric(items, key):
    return np.array([float(row[key]) for row in items])


def times(items, key="source_ns"):
    return np.array([int(row[key]) for row in items], dtype=np.int64)


def timing(items):
    source, wall, clock = (times(items, key) for key in ("source_ns", "mono_ns", "clock_ns"))
    return {
        "messages": len(source),
        "source_first_last_s": ((source[[0, -1]] - start) / 1e9).tolist(),
        "source_intervals_s": stats(np.diff(source) / 1e9),
        "receive_intervals_s": stats(np.diff(wall) / 1e9),
        "clock_minus_source_s": stats((clock - source) / 1e9),
    }


def load_pgm(directory):
    meta = yaml.safe_load((directory / "nav_grid.yaml").read_text())
    pgm = np.asarray(Image.open(directory / "nav_grid.pgm"))[::-1]
    return np.where(pgm == 254, 0, np.where(pgm == 0, 100, -1)), meta["origin"][:2], meta["resolution"]


def grid_stats(grid, origin, res, positions):
    cells = np.floor((positions[:, :2] - origin) / res).astype(int)
    x, y = cells.T
    valid = (x >= 0) & (y >= 0) & (x < grid.shape[1]) & (y < grid.shape[0])
    components, _ = label(grid == 0)
    values = grid[y[valid], x[valid]]
    occupied_ids, support = np.unique(components[y[valid], x[valid]][values == 0], return_counts=True)
    return {
        "free": int((grid == 0).sum()), "occupied": int((grid == 100).sum()),
        "unknown": int((grid == -1).sum()), "resolution_m": float(res),
        "positions": len(positions), "positions_free": int((values == 0).sum()),
        "positions_occupied": int((values == 100).sum()),
        "positions_unknown": int((values == -1).sum()), "positions_outside": int((~valid).sum()),
        "position_free_components": len(occupied_ids),
        "max_positions_in_one_free_component": int(support.max(initial=0)),
    }


map_rows, odom, info, graphs, clocks = (rows(name) for name in ("map", "odom", "info", "graph", "clock"))
final = np.load(out / "map_final.npz")
graph = np.load(out / "graph_final.npz")
reference_xyz = np.loadtxt(ref / "localization/optimized_poses.txt", usecols=(6, 10, 14))
grids = [load_pgm(ref), load_pgm(control), (final["grid"], final["origin"], float(final["cell_m"]))]
grid_results = [grid_stats(*g, xyz) for g, xyz in zip(grids, (reference_xyz, reference_xyz, graph["xyz"]))]

# Report native callback timings from the console. Info carries the wrapper's
# previous callback statistics, which can be those of an intermediate node.
pattern = re.compile(
    r"rtabmap \((\d+)\).*?Conversion=([\d.]+)s, RTAB-Map=([\d.]+)s, Maps update=([\d.]+)s pub=([\d.]+)s"
)
native = {}
for line in (out / "system.log").read_text(errors="replace").splitlines():
    if match := pattern.search(line):
        i, *stages = match.groups()
        a = np.asarray(stages, dtype=float) * 1000
        if a[2] > 0:
            native[int(i)] = a
normal_native = np.array(list(native.values()))
lio_log = (out / "lio.log").read_text(errors="replace")
lio_ms = np.asarray(re.findall(r"\[LIO_FRAME\][^\n]*?total_ms=([\d.]+)", lio_log), dtype=float)
loops = []
graph_by_stamp = {row["source_ns"]: row for row in graphs}
map_by_stamp = {row["source_ns"]: row for row in map_rows}
for row in info:
    if int(row["loop_id"]) or int(row["proximity_id"]):
        g = graph_by_stamp.get(row["source_ns"], {})
        m = map_by_stamp.get(row["source_ns"], {})
        loops.append({
            "source_s": (int(row["source_ns"]) - start) / 1e9, "ref_id": int(row["ref_id"]),
            "loop_id": int(row["loop_id"]), "proximity_id": int(row["proximity_id"]),
            "common_nodes_moved_over_1cm": int(g.get("pose_shift_over_1cm", 0)),
            "pose_shift_max_m": float(g.get("pose_shift_max_m", 0)),
            "map_clock_age_s": (int(m["clock_ns"]) - int(m["source_ns"])) / 1e9 if m else None,
        })

with sqlite3.connect(f"file:{out / 'localization/rtabmap.db'}?mode=ro", uri=True) as db:
    counts = db.execute("SELECT weight=-1, count(*) FROM Node GROUP BY weight=-1").fetchall()
    weights = dict(db.execute("SELECT id, weight FROM Node"))
    saved_payloads = db.execute("SELECT count(image), count(depth), count(scan) FROM Data").fetchone()
peaks = {}
for line in (out / "process.log").read_text().splitlines():
    fields = line.split()
    if len(fields) == 5:
        pgid, pid, command, rss, cpu = fields
        peaks[command] = max(peaks.get(command, 0), int(rss) / 1024)

result = {
    "player_wall_s": (int((out / "play_end_ns").read_text()) - int((out / "play_start_ns").read_text())) / 1e9,
    "clock_span_s": (times(clocks)[-1] - times(clocks)[0]) / 1e9,
    "first_free_s": next(((int(m["source_ns"]) - start) / 1e9 for m in map_rows if int(m["free"])), None),
    "online_free_max": max(int(m["free"]) for m in map_rows),
    "online_map": timing(map_rows), "info": timing(info), "lio_odom": timing(odom),
    "graph_last_ids": len(graph["ids"]),
    "graph_last_intermediate_ids": sum(weights[int(i)] == -1 for i in graph["ids"]),
    "saved_nodes_by_is_intermediate": dict(counts),
    "saved_payload_counts_image_depth_scan": saved_payloads,
    "normal_map_callbacks": len(normal_native),
    "native_map_update_ms": stats(normal_native[:, 2]),
    "native_map_pub_ms": stats(normal_native[:, 3]),
    "native_map_callback_total_ms": stats(normal_native.sum(axis=1)),
    "lio_native_frames": len(lio_ms), "lio_native_total_ms": stats(lio_ms),
    "native_loop_events": loops,
    "peak_rss_mib_by_command": peaks,
    "static_c_stride1": grid_results[0], "static_c_stride2": grid_results[1], "online_stride2": grid_results[2],
    "offline_stride2_native": json.loads((control / "native_nav_metrics.json").read_text()),
}
(out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")

palette = ListedColormap(["#d5dbe0", "#ffffff", "#28323b"])
fig, axes = plt.subplots(1, 3, figsize=(15, 8), sharex=True, sharey=True)
for ax, (grid, origin, cell), xyz, metrics, title in zip(
    axes, grids, (reference_xyz, reference_xyz, graph["xyz"]), grid_results,
    ("C / offline stride 1", "Same C graph / offline stride 2", "480 s replay / online stride 2"),
):
    h, w = grid.shape
    x, y = origin
    ax.imshow(np.where(grid == -1, 0, np.where(grid == 0, 1, 2)), origin="lower",
              extent=(x, x + w * cell, y, y + h * cell), cmap=palette, vmin=0, vmax=2,
              interpolation="nearest")
    ax.plot(*xyz[:, :2].T, color="#df9020", linewidth=.8)
    ax.set_title(f"{title}\nFree {metrics['free']:,} | pose cells in Free {metrics['positions_free']}/{metrics['positions']}")
    ax.set(xlabel="Map X (m)", aspect="equal")
axes[0].set_ylabel("Map Y (m)")
fig.suptitle("0.30 m grids | White: Free / dark: Occupied / grey: Unknown / orange: graph path")
fig.tight_layout()
fig.savefig(out / "grid_comparison.png", dpi=160)
plt.close(fig)

t = (times(map_rows) - start) / 1e9
fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
axes[0].plot(t, numeric(map_rows, "occupied"), color="#28323b", label="Occupied")
axes[0].plot(t, numeric(map_rows, "free"), color="#117c5b", label="Free")
axes[0].set_ylabel("Cells")
axes[0].legend(loc="upper left")
axes[1].plot(t, (times(map_rows, "clock_ns") - times(map_rows)) / 1e9,
             color="#2358aa", label="Map source age at observer")
for event in loops:
    for ax in axes:
        ax.axvline(event["source_s"], color="#e58b25", alpha=.32)
axes[1].set(xlabel="Recording source time (s)", ylabel="Replay clock minus map stamp (s)")
axes[1].legend(loc="upper left")
fig.suptitle("Online map growth and freshness | orange: accepted loop/proximity events")
fig.tight_layout()
fig.savefig(out / "online_timing.png", dpi=160)
