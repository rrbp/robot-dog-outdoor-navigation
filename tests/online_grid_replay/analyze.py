"""Summarize native online replay freshness, cache work, memory and map evolution."""
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

root = Path(__file__).parents[2]
out = root / "tests/output/online_grid_replay_480"
start = int((out / "source_start_ns").read_text())


def rows(name):
    with (out / f"{name}.csv").open() as stream:
        return list(csv.DictReader(stream))


def quantiles(values):
    a = np.asarray(values, dtype=float)
    return dict(zip(("min", "p50", "p95", "p99", "max"),
                    np.percentile(a, [0, 50, 95, 99, 100]).tolist())) if a.size else {}


def numeric(items, key, dtype=float):
    return np.asarray([row[key] for row in items], dtype=dtype)


def timing(items):
    source, mono, clock = (numeric(items, key, np.int64)
                            for key in ("source_ns", "mono_ns", "clock_ns"))
    return dict(messages=len(items), source_span_s=((source[[0, -1]] - start) / 1e9).tolist(),
                source_age_s=quantiles((clock - source) / 1e9),
                receive_interval_s=quantiles(np.diff(mono) / 1e9),
                source_interval_s=quantiles(np.diff(source) / 1e9),
                backwards_source_stamps=int((np.diff(source) < 0).sum()),
                gaps_over_5s=[dict(receive_gap_s=float((mono[i+1]-mono[i])/1e9),
                                  previous_source_s=float((source[i]-start)/1e9),
                                  next_source_s=float((source[i+1]-start)/1e9),
                                  previous_clock_s=float((clock[i]-start)/1e9),
                                  next_clock_s=float((clock[i+1]-start)/1e9))
                              for i in np.flatnonzero(np.diff(mono) > 5e9)])


clocks, odom, maps, info = (rows(name) for name in ("clock", "odom", "map", "info"))
xyz = np.column_stack([numeric(odom, axis) for axis in ("x", "y", "z")])
source_time = (numeric(odom, "source_ns", np.int64) - start) / 1e9
lio_log = (out / "lio.log").read_text(errors="replace")
system_log = (out / "system.log").read_text(errors="replace")
frame_rows = [dict(re.findall(r"(\w+)=([^\s]+)", line))
              for line in lio_log.splitlines() if "[LIO_FRAME]" in line]
cache_rows = [dict(re.findall(r"(\w+)=([^\s]+)", line))
              for line in system_log.splitlines() if "ONLINE_NAV stamp=" in line]
with (out / "cache_work.csv").open("w", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(cache_rows[0]))
    writer.writeheader(); writer.writerows(cache_rows)

processes = []
wall_ns = 0
for line in (out / "process.log").read_text().splitlines():
    if line.isdigit():
        wall_ns = int(line)
    else:
        fields = line.split()
        if len(fields) == 5 and fields[0].isdigit():
            pgid, pid, command, rss_kib, cpu_lifetime = fields
            processes.append((wall_ns, int(pid), command, int(rss_kib)))
play_end = int((out / "play_end_ns").read_text())
peaks, online_peaks, total_online = {}, {}, {}
for wall, _, command, rss in processes:
    peaks[command] = max(peaks.get(command, 0), rss / 1024)
    if wall <= play_end:
        online_peaks[command] = max(online_peaks.get(command, 0), rss / 1024)
        total_online[wall] = total_online.get(wall, 0) + rss / 1024

clock_source = numeric(clocks, "source_ns", np.int64)
clock_mono = numeric(clocks, "mono_ns", np.int64)
clock_rate = (clock_source[-1] - clock_source[0]) / (clock_mono[-1] - clock_mono[0])
map_index = np.searchsorted(numeric(maps, "mono_ns", np.int64), clock_mono, side="right")-1
valid_map = map_index >= 0
held_map_age = (clock_source[valid_map] - numeric(maps, "source_ns", np.int64)[map_index[valid_map]])/1e9
effective, last_effective = [], None
for line in lio_log.splitlines():
    match = re.search(r"effective feature num:\s*(\d+)", line)
    if match:
        last_effective = int(match.group(1))
    if "[LIO_FRAME]" in line and last_effective is not None:
        effective.append(last_effective)
report = {
    "configuration": json.loads((out / "run_config.json").read_text()),
    "runner_exit": (out / "exit_code.txt").read_text().strip() if (out / "exit_code.txt").exists() else "running",
    "actual_source_seconds_per_wall_second": float(clock_rate),
    "lio": timing(odom), "online_map": timing(maps), "rtab_info": timing(info),
    "lio_position_extent_m": (xyz.max(axis=0)-xyz.min(axis=0)).tolist(),
    "lio_endpoint_xyz_m": xyz[-1].tolist(),
    "lio_frame_time_ms": quantiles(numeric(frame_rows, "total_ms")),
    "lio_effective_matches_last_iteration": quantiles(effective),
    "lio_zero_match_frames": int(np.count_nonzero(np.asarray(effective) == 0)),
    "lio_sync_warning_lines": lio_log.count("IMU and LiDAR not synced"),
    "lio_nonincreasing_imu_rejections": lio_log.count("imu loop back"),
    "rtab_no_data_warning_lines": system_log.count("Did not receive data since 5 seconds"),
    "held_grid_age_during_playback_s": quantiles(held_map_age),
    "cache": dict(revisions=len(cache_rows),
                  classified_total=int(numeric(cache_rows, "classified").sum()),
                  reclassified_total=int(numeric(cache_rows, "reclassified").sum()),
                  fusion_rebuilds=int(numeric(cache_rows, "rebuilt").sum()),
                  snapshot_s=quantiles(numeric(cache_rows, "snapshot_s")),
                  classify_s=quantiles(numeric(cache_rows, "classify_s")),
                  fusion_s=quantiles(numeric(cache_rows, "fusion_s"))),
    "peak_process_rss_mib": peaks,
    "peak_online_process_rss_mib": online_peaks,
    "peak_online_sum_rss_mib": max(total_online.values()),
    "positive_visual_loop_events": int((numeric(info, "loop_id") > 0).sum()),
    "positive_proximity_events": int((numeric(info, "proximity_id") > 0).sum()),
    "database_close_marker": "Saving database/long-term memory...done!" in system_log,
    "heap_error_seen": bool(re.search(r"double free|corruption|exit code -6", system_log)),
    "online_final_comparison": None,
    "database_read_only_check": json.loads((out / "database_check.json").read_text()),
    "limitations": [
        "Other Hydra compilation shared the board during replay; not an isolated performance benchmark.",
        "GDB attached only after EOF; finalization/shutdown durations include debugger overhead.",
        "Runner exit 127 is a harness error from editing a running shell script, not the RTAB exit code.",
        "RTAB independently aborted in liboctomap shared-library teardown after main; root cause is not established.",
        "Clock-minus-source age is a playback freshness proxy, not measured physical sensor latency.",
        "Reference trajectory is not ground truth; this is not the earlier 975-second field incident input.",
    ],
}
for name, begin, end in [
    ("playback_wall_s", "play_start_ns", "play_end_ns"),
    ("post_eof_drain_s", "play_end_ns", "drain_end_ns"),
    ("finalize_service_wall_s", "drain_end_ns", "finalize_end_ns"),
    ("manual_shutdown_signal_to_launch_end_s", "shutdown_signal_ns", "close_end_ns"),
]:
    if (out / begin).exists() and (out / end).exists():
        report[name] = (int((out / end).read_text())-int((out / begin).read_text()))/1e9

metrics_path = out / "native_nav_metrics.json"
if metrics_path.exists():
    report["native_final"] = json.loads(metrics_path.read_text())
    if (out / "map_final.npz").exists():
        from PIL import Image
        snapshot = np.load(out / "map_final.npz")
        pixels = np.asarray(Image.open(out / "nav_grid.pgm"))[::-1]
        saved = np.where(pixels == 254, 0, np.where(pixels == 0, 100, -1))
        report["online_final_comparison"] = dict(
            same_shape=saved.shape == snapshot["grid"].shape,
            exactly_same_cells=np.array_equal(saved, snapshot["grid"]))

# Keep diagnostics compact; the full native parameters stay in the native file.
if "native_final" in report:
    report["native_final"].pop("native_parameters", None)
poses_path = out / "localization/optimized_poses.txt"
if poses_path.exists():
    poses = np.loadtxt(poses_path, comments="#")
    poses = poses[np.argsort(poses[:, 1])]
    gap = int(np.argmax(np.diff(poses[:, 1])))
    report["largest_node_time_gap"] = dict(
        node_ids=poses[gap:gap+2, 0].astype(int).tolist(),
        source_seconds=(poses[gap:gap+2, 1]-start/1e9).tolist(),
        gap_s=float(poses[gap+1, 1]-poses[gap, 1]))
(out / "summary.json").write_text(json.dumps(report, indent=2)+"\n")

palette = ListedColormap(["#d8dce0", "#ffffff", "#272c33"])
snapshots = sorted(out.glob("map_[0-9]*s.npz"))
selected = [snapshots[i] for i in np.linspace(0, len(snapshots)-1, min(5, len(snapshots)), dtype=int)]
if (out / "map_final.npz").exists():
    selected.append(out / "map_final.npz")
fig, axes = plt.subplots(2, 3, figsize=(14, 9), constrained_layout=True)
last = np.load(selected[-1]); h, w = last["grid"].shape
ox, oy = last["origin"]; cell = float(last["cell_m"])
for ax, path in zip(axes.flat, selected):
    data = np.load(path); grid = data["grid"]; x, y = data["origin"]; res = float(data["cell_m"])
    display = np.where(grid < 0, 0, np.where(grid == 0, 1, 2))
    ax.imshow(display, origin="lower", extent=[x, x+grid.shape[1]*res, y, y+grid.shape[0]*res],
              interpolation="nearest", cmap=palette, vmin=0, vmax=2)
    ax.set_facecolor("#d8dce0")
    ax.set(xlim=(ox, ox+w*cell), ylim=(oy, oy+h*cell), xlabel="Map X (m)", ylabel="Map Y (m)",
           title=f"{path.stem}: {(int(data['source_ns'])-start)/1e9:.1f} source s\nFree cells: {(grid == 0).sum():,}")
    ax.set_aspect("equal")
for ax in list(axes.flat)[len(selected):]: ax.axis("off")
fig.suptitle("Online formal 0.30 m grid | white=free, dark=occupied, gray=unknown")
fig.savefig(out / "map_evolution.png", dpi=160); plt.close(fig)

fig, axes = plt.subplots(2, 2, figsize=(13, 9), constrained_layout=True)
for name, items in [("LIO pose", odom), ("Formal grid", maps)]:
    t=(numeric(items,"source_ns",np.int64)-start)/1e9
    age=(numeric(items,"clock_ns",np.int64)-numeric(items,"source_ns",np.int64))/1e9
    if name == "Formal grid":
        age[1:][np.diff(numeric(items,"mono_ns",np.int64)) > 5e9] = np.nan
    axes[0,0].plot(t, age, label=name, linewidth=.8)
axes[0,0].plot((clock_source[valid_map]-start)/1e9, held_map_age,
               label="Held grid age (includes stalls)", linewidth=.8, linestyle="--")
axes[0,0].set(xlabel="Source time (s)", ylabel="Playback clock - output stamp (s)", title="Output source age")
axes[0,0].legend(); axes[0,0].grid(alpha=.2)
t=(numeric(frame_rows,"stamp")-start/1e9)
axes[0,1].plot(t,numeric(frame_rows,"total_ms"),linewidth=.65)
axes[0,1].axhline(100,color="red",linestyle="--",linewidth=.7)
axes[0,1].set(xlabel="Source time (s)",ylabel="ms",title="LIO_FRAME reported processing time (not end-to-end)")
play_start=int((out / "play_start_ns").read_text())
for command in ("rtabmap", "fastlivo_mappin"):
    points=[p for p in processes if p[2]==command]
    axes[1,0].plot([(p[0]-play_start)/1e9 for p in points],[p[3]/1024 for p in points],label=command)
axes[1,0].set(xlabel="Wall time since play (s)",ylabel="RSS (MiB)",title="Main process memory")
axes[1,0].axvline((play_end-play_start)/1e9, color="gray", linestyle="--", label="Input EOF")
axes[1,0].legend()
axes[1,1].plot(xyz[:,0],xyz[:,1],label="Current raw LIO",linewidth=1)
poses=out / "localization/optimized_poses.txt"
if poses.exists():
    current=np.loadtxt(poses,comments="#")
    axes[1,1].plot(current[:,6],current[:,10],label="Current optimized",linewidth=1)
reference=root / "maps/lite3_480s_stride4/localization/optimized_poses.txt"
if (out / "reference_optimized_poses.txt").exists():
    reference = out / "reference_optimized_poses.txt"
if reference.exists():
    old=np.loadtxt(reference,comments="#")
    axes[1,1].plot(old[:,6],old[:,10],label="Previous C optimized",linewidth=.9,alpha=.7)
axes[1,1].set(xlabel="X (m)",ylabel="Y (m)",title="Trajectories (own map origins; not ground truth)")
axes[1,1].axis("equal"); axes[1,1].legend()
fig.savefig(out / "runtime_and_trajectory.png",dpi=160); plt.close(fig)
print(json.dumps(report,indent=2))
