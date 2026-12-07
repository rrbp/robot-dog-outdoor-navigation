"""Summarize the raw 720 s LIO observation, without replay or input mutation."""
import json
import os
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.collections import LineCollection

OUT = Path(os.environ.get("LIO_ANALYSIS_OUTPUT", str(
    Path(__file__).resolve().parents[1] / "output/raw_720_20261113/lio_only_streaming")))
NS = 1_000_000_000


def read_json(name):
    return json.loads((OUT / name).read_text(encoding="utf-8"))


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    return dict(mean=round(float(a.mean()), 6),
                **dict(zip(("min", "p50", "p95", "p99", "max"),
                           np.round(np.percentile(a, [0, 50, 95, 99, 100]), 6).tolist())))


raw = read_json("raw_replay.json")
start = raw["source_start_ns"]
odom = pd.read_csv(OUT / "backlog/odom.csv",
                   usecols=["source_ns", "recv_monotonic_ns", "recv_wall_ns", "source_age_s", "x", "y", "z"])
t = (odom.source_ns - start) / NS
xyz = odom[["x", "y", "z"]].to_numpy()
steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
ages = odom.source_age_s
recv_t = (odom.recv_monotonic_ns - raw["wall_start_mono_ns"]) / NS
age_peak = int(ages.idxmax())
imu = pd.read_csv(OUT / "imu_input.csv", dtype={"stored_mapped_utc_ns": "string"})
lidar_sender = pd.read_csv(OUT / "lidar_sender.csv")
observed_input = pd.read_csv(OUT / "backlog/input.csv")
stamp = imu.replay_mapped_utc_ns.to_numpy()
delta = np.diff(stamp)
raw_delta = np.diff(imu.raw_ms.to_numpy())
events = np.flatnonzero(delta <= 0) + 1
log = (OUT / "lio.log").read_text(encoding="utf-8", errors="replace")
numeric = r"(-?\d+(?:\.\d+)?)"
frame_names = ("stamp", "total_ms", "core_ms", "downsample_ms", "icp_ms", "map_ms")
frames = pd.DataFrame(re.findall(r"\[LIO_FRAME\] " + " ".join(f"{key}={numeric}" for key in frame_names), log),
                      columns=frame_names)
frame_ns = frames.pop("stamp").map(lambda s: int(s.split(".")[0]) * NS + int(s.split(".")[1].ljust(9, "0")))
frames = frames.astype(float)
frame_t = (frame_ns - start) / NS
errors = []
# Convert the logged ROS wall time to replay elapsed using the probe's paired clock reads.
wall_minus_mono = int(np.median(odom.recv_wall_ns - odom.recv_monotonic_ns))
for match in re.finditer(r"^(?:\[fastlivo_mapping-\d+\] )?\[ERROR\] \[(\d+)\.(\d+)\].*$", log, re.M):
    wall_ns = int(match[1]) * NS + int(match[2].ljust(9, "0"))
    elapsed_ns = wall_ns - wall_minus_mono - raw["wall_start_mono_ns"]
    error = dict(line=match[0].rstrip(), replay_elapsed_s=round(elapsed_ns / NS, 6))
    if "imu loop back" in match[0] and len(events):
        arrival = imu.receive_ns.iloc[events].to_numpy() - start + imu.schedule_lateness_ns.iloc[events].to_numpy()
        k = int(np.argmin(np.abs(arrival - elapsed_ns)))
        j = int(events[k])
        error["nearest_nonincreasing_imu_sender_event"] = dict(
            csv_line=j + 2, seq=int(imu.seq.iloc[j]), raw_ms=int(imu.raw_ms.iloc[j]),
            previous_seq=int(imu.seq.iloc[j - 1]), previous_raw_ms=int(imu.raw_ms.iloc[j - 1]),
            raw_delta_ms=int(raw_delta[j - 1]), same_session=bool(imu.session.iloc[j] == imu.session.iloc[j - 1]),
            replay_stamp_ns=int(stamp[j]), sender_delta_ns=int(delta[j - 1]),
            stored_delta_ns=(int(imu.stored_mapped_utc_ns.iloc[j]) - int(imu.stored_mapped_utc_ns.iloc[j - 1]))
            if pd.notna(imu.stored_mapped_utc_ns.iloc[j]) and pd.notna(imu.stored_mapped_utc_ns.iloc[j - 1]) else None,
            estimated_callback_minus_publish_ms=round((elapsed_ns - arrival[k]) / 1e6, 3))
    errors.append(error)

resources = pd.read_csv(OUT / "resources.csv")
system = pd.read_csv(OUT / "system_resources.csv")
pids = dict(line.split("=") for line in (OUT / "pids.txt").read_text().splitlines())
process = {role: resources.loc[resources.pid == int(pids[role])] for role in ("lio", "lidar", "replay")}
owned = resources.groupby("elapsed_s")[["cpu_percent_one_core", "rss_mib"]].sum(min_count=1)
summary = dict(
    run=read_json("run_result.json"),
    replay=raw,
    lidar_sender=read_json("lidar_sender.json"),
    imu_sender=read_json("imu_sender.json"),
    original_probe=read_json("probe_summary.json"),
    input=dict(last_lidar_dispatch_source_s=round(float((lidar_sender.capture_ns.iloc[-1] - start) / NS), 6),
               last_imu_dispatch_source_s=round(float((imu.receive_ns.iloc[-1] - start) / NS), 6),
               best_effort_cloud_observations=len(observed_input)),
    odom=dict(samples=len(odom), first_source_s=round(float(t.iloc[0]), 6),
              last_source_s=round(float(t.iloc[-1]), 6),
              source_span_s=round(float(t.iloc[-1] - t.iloc[0]), 6),
              source_gap_s=stats(np.diff(odom.source_ns) / NS),
              gaps_over_150ms=int(np.sum(np.diff(odom.source_ns) > 150_000_000)),
              largest_receive_gap_s=round(float(np.max(np.diff(odom.recv_monotonic_ns) / NS)), 6),
              xyz_min=xyz.min(axis=0).tolist(), xyz_max=xyz.max(axis=0).tolist(),
              xyz_first=xyz[0].tolist(), xyz_last=xyz[-1].tolist(),
              observed_path_3d_m=round(float(steps.sum()), 6), step_3d_m=stats(steps),
              endpoint_distance_3d_m=round(float(np.linalg.norm(xyz[-1] - xyz[0])), 6),
              source_age_s=stats(ages), source_age_peak_source_s=round(float(t.iloc[age_peak]), 6),
              source_age_peak_replay_s=round(float(recv_t.iloc[age_peak]), 6),
              source_age_count_over_100ms=int((ages > .1).sum()),
              source_age_count_over_500ms=int((ages > .5).sum())),
    frames=dict(samples=len(frames),
                timing_vs_odom=dict(
                    interpretation="Both use last_lio_update_time; text logging and ROS serialization may round differently.",
                    frame_to_odom_stamp_s=stats((frame_ns.to_numpy() - odom.source_ns.to_numpy()) / NS)
                    if len(frame_ns) == len(odom) else None),
                **{name: stats(frames[name]) for name in frame_names[1:]},
                total_over_50ms=int((frames.total_ms > 50).sum()),
                total_over_50ms_fraction=round(float((frames.total_ms > 50).mean()), 8),
                total_over_100ms=int((frames.total_ms > 100).sum()),
                total_over_100ms_fraction=round(float((frames.total_ms > 100).mean()), 8),
                max_total_frame_components_ms=frames.loc[frames.total_ms.idxmax()].to_dict(),
                max_total_frame_source_s=round(float(frame_t.iloc[frames.total_ms.idxmax()]), 6)),
    processes={role: {col: stats(data[col]) for col in ("cpu_percent_one_core", "rss_mib")}
               for role, data in process.items()},
    sampled_owned_processes={col: stats(owned[col]) for col in owned},
    system={col: stats(system[col]) for col in
            ("cpu_percent_all_cores", "mem_available_mib", "swap_used_mib")},
    imu_sender_nonincreasing=dict(equal=int(np.sum(delta == 0)), backward=int(np.sum(delta < 0)),
                                  mapped_nonincreasing_with_raw_equal=int(np.sum((delta <= 0) & (raw_delta == 0))),
                                  mapped_nonincreasing_with_raw_backward=int(np.sum((delta <= 0) & (raw_delta < 0))),
                                  mapped_nonincreasing_with_raw_forward=int(np.sum((delta <= 0) & (raw_delta > 0)))),
    native_errors=errors,
)
(OUT / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

plt.style.use("seaborn-v0_8-whitegrid")
fig, axes = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
xy = xyz[:, :2]
segments = LineCollection(np.stack([xy[:-1], xy[1:]], axis=1), cmap="viridis", linewidth=1.8)
segments.set_array(t.iloc[1:].to_numpy())
axes[0].add_collection(segments)
axes[0].scatter(xy[[0, -1], 0], xy[[0, -1], 1], c=["#0e478c", "#d14c20"], marker="o", s=26)
for label, pos in zip(("Start", "End"), xy[[0, -1]]):
    axes[0].annotate(label, pos, xytext=(5, 5), textcoords="offset points", fontsize=9)
axes[0].set(xlabel="X in odom (m)", ylabel="Y in odom (m)", title="XY trajectory (equal scale)")
axes[0].axis("equal")
fig.colorbar(segments, ax=axes[0], label="Source elapsed (s)")
axes[1].plot(t, xyz[:, 2], color="#23558b", lw=1)
axes[1].set(xlabel="Source elapsed (s)", ylabel="Z in odom (m)", title="Estimated height (no ground truth)")
fig.savefig(OUT / "trajectory.png", dpi=160)
plt.close(fig)

fig, ax = plt.subplots(2, 1, figsize=(12, 7), sharex=True, layout="constrained")
for key, color, width, alpha in (("total_ms", "#173f70", 1.2, .85), ("icp_ms", "#058c83", .8, .65),
                                  ("map_ms", "#b06b17", .7, .65), ("downsample_ms", "#a64b85", .7, .65)):
    ax[0].plot(frame_t, frames[key], lw=width, alpha=alpha, label=key, color=color)
ax[0].axhline(100, color="#6c717c", ls="--", lw=1, label="Nominal scan period")
ax[0].set(ylabel="Frame time (ms)", title="Native FAST frame timing")
ax[0].legend(ncols=3)
ax[1].plot(t, ages * 1e3, lw=.85, color="#ad4a2c", label="Latest replay clock − odom source stamp")
ax[1].scatter(t.iloc[age_peak], ages.iloc[age_peak] * 1e3, color="#ad4a2c", s=18, zorder=3)
ax[1].set(xlabel="Source elapsed (s)", ylabel="Source age (ms)", title="Observed odometry freshness (not a pure queue delay)")
ax[1].legend()
fig.savefig(OUT / "timing_freshness.png", dpi=160)
plt.close(fig)

fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout="constrained")
for role, data in process.items():
    label = "replay clock/controller" if role == "replay" else role
    ax[0].plot(data.elapsed_s, data.cpu_percent_one_core, lw=.9, label=label)
    ax[1].plot(data.elapsed_s, data.rss_mib, lw=.9, label=label)
ax[0].plot(owned.index, owned.cpu_percent_one_core, lw=.9, color="#191f29", label="Observed process tree")
ax[1].plot(owned.index, owned.rss_mib, lw=.9, color="#191f29", label="Tree RSS sum (includes shared mappings)")
ax[2].plot(system.elapsed_s, system.cpu_percent_all_cores, lw=.9, color="#6677a2")
for panel, ylabel in zip(ax, ["CPU (% of one core)", "RSS (MiB)", "System CPU (% of all cores)"]):
    panel.set_ylabel(ylabel)
ax[0].legend(ncols=4, loc="lower center", bbox_to_anchor=(.5, 1))
ax[1].legend(ncols=2)
ax[2].set_xlabel("Wall elapsed from runner start (s)")
fig.savefig(OUT / "cpu_rss.png", dpi=160)
