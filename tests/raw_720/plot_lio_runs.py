"""Draw the completed LIO experiments together; no replay or server access."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.ticker import ScalarFormatter
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1] / "output/raw_720_20261113"
OUT = ROOT / "four_run_comparison"
CASES = [
    ("A：5次 / 4取1 / 60k", "lio_only_streaming", "iteration_comparison/max5_frames.csv", "#2563a6"),
    ("B：3次 / 4取1 / 60k", "lio_iter3_streaming", "sampling_comparison/reference_frames.csv", "#dc7b1f"),
    ("C：3次 / 6取1 / 40k", "lio_iter3_stride6_40k_clean", "sampling_comparison/trial_frames.csv", "#15916f"),
    ("D：3次 / 4取1 / 60k＋高处裁剪", "lio_iter3_stride4_60k_crop_z10_a30", "height_angle_comparison/trial_frames.csv", "#9252b3"),
]

plt.style.use("seaborn-v0_8-whitegrid")
plt.rcParams.update({"font.family": FontProperties(fname="C:/Windows/Fonts/msyh.ttc").get_name(),
                     "axes.unicode_minus": False, "font.size": 11, "axes.titlesize": 13,
                     "legend.fontsize": 9, "grid.alpha": .3})
OUT.mkdir(parents=True, exist_ok=True)
runs, rows = [], []
for label, name, frame_file, color in CASES:
    path = ROOT / name
    summary = json.loads((path / "summary.json").read_text(encoding="utf-8"))
    source_start = summary["replay"]["source_start_ns"]
    trajectory = pd.read_csv(path / "trajectory.csv")
    trajectory["t"] = (trajectory.utc_ns - source_start) / 1e9
    frames = pd.read_csv(ROOT / frame_file)
    resources = pd.read_csv(path / "resources.csv")
    pids = dict(line.split("=") for line in (path / "pids.txt").read_text().splitlines())
    resource = resources[resources.pid == int(pids["lio"])].copy()
    resource["t"] = (resource.monotonic_ns - summary["replay"]["wall_start_mono_ns"]) / 1e9
    runs.append(dict(label=label, color=color, trajectory=trajectory, frames=frames, resource=resource))
    rows.append(dict(group=label, frames=summary["odom"]["samples"],
                     frame_mean_ms=summary["frames"]["total_ms"]["mean"],
                     frame_p95_ms=summary["frames"]["total_ms"]["p95"],
                     frame_max_ms=summary["frames"]["total_ms"]["max"],
                     frame_over50_percent=100*summary["frames"]["total_over_50ms_fraction"],
                     source_age_mean_ms=1000*summary["odom"]["source_age_s"]["mean"],
                     source_age_p95_ms=1000*summary["odom"]["source_age_s"]["p95"],
                     source_age_peak_ms=1000 * summary["odom"]["source_age_s"]["max"],
                     cpu_mean_pct=summary["processes"]["lio"]["cpu_percent_one_core"]["mean"],
                     rss_peak_mib=summary["processes"]["lio"]["rss_mib"]["max"]))
pd.DataFrame(rows).to_csv(OUT / "summary.csv", index=False, encoding="utf-8-sig")

# Pair positions at the same source times within all trajectories' coverage.
first = max(run["trajectory"].utc_ns.iloc[0] for run in runs)
last = min(run["trajectory"].utc_ns.iloc[-1] for run in runs)
ref = runs[0]["trajectory"]
common = ref[ref.utc_ns.between(first, last)]
origin = int(common.utc_ns.iloc[0])
target_t = (common.utc_ns.to_numpy() - origin) / 1e9
xy_ref = common[["x_m", "y_m"]].to_numpy()
z_ref = common.z_m.to_numpy()
alignment = []
for run in runs:
    tr = run["trajectory"]
    time = (tr.utc_ns.to_numpy() - origin) / 1e9
    xyz = np.column_stack([np.interp(target_t, time, tr[c]) for c in ("x_m", "y_m", "z_m")])
    x = xyz[:, :2] - xyz[:, :2].mean(axis=0)
    y = xy_ref - xy_ref.mean(axis=0)
    # Least-squares XY rotation/translation only; keep scale, tilt and height unchanged.
    angle = np.arctan2(np.sum(x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]), np.sum(x * y))
    rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    shift = xy_ref.mean(axis=0) - xyz[:, :2].mean(axis=0) @ rot.T
    run["aligned_xy"] = xyz[:, :2] @ rot.T + shift
    run["height_difference"] = xyz[:, 2] - z_ref
    separation = np.linalg.norm(run["aligned_xy"]-xy_ref,axis=1)
    alignment.append(dict(group=run["label"], yaw_deg=float(np.rad2deg(angle)),
                          xy_translation_m=shift.tolist(), scale=1, z_fitted=False,
                          paired_samples=len(common),
                          shape_xy_mean_p95_max_m=[float(separation.mean()),float(np.percentile(separation,95)),float(separation.max())],
                          raw_xy_max_m=float(np.linalg.norm(xyz[:,:2]-xy_ref,axis=1).max()),
                          unfitted_abs_z_max_m=float(np.abs(run["height_difference"]).max())))
(OUT / "alignment.json").write_text(json.dumps(alignment, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

fig, ax = plt.subplots(2, 2, figsize=(13, 10), layout="constrained")
for run in runs:
    tr, color, label = run["trajectory"], run["color"], run["label"]
    ax[0, 0].plot(tr.x_m, tr.y_m, color=color, label=label, lw=1.45, alpha=.85)
    xy = run["aligned_xy"]
    ax[0, 1].plot(xy[:, 0], xy[:, 1], color=color, label=label, lw=1.45, alpha=.8)
    ax[1, 0].plot(tr.t, tr.z_m, color=color, label=label, lw=1.15)
    ax[1, 1].plot(common.t, run["height_difference"], color=color, label=label, lw=1.15)
for a in ax[0]:
    a.set_aspect("equal", adjustable="datalim")
    a.set(xlabel="X（m）", ylabel="Y（m）")
ax[0, 0].set_title("原始 XY 轨迹：未做整段对齐")
ax[0, 1].set_title("XY 形状对比：固定旋转＋平移对齐到 A")
ax[1, 0].set(title="原始 Z：未修正高度或倾斜", xlabel="录制源时间（s）", ylabel="Z（m）")
ax[1, 1].set(title="同一源时刻的高度差：各组减 A", xlabel="录制源时间（s）", ylabel="ΔZ（m）")
for a in ax.flat:
    a.legend(loc="best")
fig.suptitle("720秒 LIO 四组轨迹对比", fontsize=17)
fig.supxlabel("D 删除 z>10 m 且仰角>30° 的点。右上图只比较形状；A 也是估计结果，不是真值。", fontsize=10)
fig.savefig(OUT / "trajectories.png", dpi=170)
plt.close(fig)

fig, ax = plt.subplots(2, 2, figsize=(13, 9), layout="constrained")
for run in runs:
    f, r, color, label = run["frames"], run["resource"], run["color"], run["label"]
    ax[0, 0].plot(f.t, f.total_ms, color=color, label=label, lw=.7, alpha=.8)
    ax[0, 1].plot(f.t, f.age_ms, color=color, label=label, lw=.8, alpha=.85)
    r = r[r.t.between(0, 721)]
    ax[1, 0].plot(r.t, r.cpu_percent_one_core, color=color, label=label, lw=.8, alpha=.75)
    ax[1, 1].plot(r.t, r.rss_mib, color=color, label=label, lw=1)
ax[0, 0].axhline(50, color="#626873", ls="--", lw=.9, label="50 ms")
ax[0, 0].axhline(100, color="#626873", ls=":", lw=.9, label="100 ms")
ax[0, 0].set(title="原生 handleLIO 帧耗时", ylabel="耗时（ms）")
ax[0, 1].set(title="观测位姿 source age（对数刻度）", ylabel="source age（ms）", yscale="log")
ax[0, 1].set_yticks([10, 30, 100, 300, 1000, 3000])
ax[0, 1].yaxis.set_major_formatter(ScalarFormatter())
ax[1, 0].set(title="FAST 进程 CPU", ylabel="CPU（100%＝一个核）")
ax[1, 1].set(title="FAST 进程内存", ylabel="RSS（MiB）")
for a in ax.flat:
    a.set(xlabel="回放源时间（s）", xlim=(0, 725))
    a.legend(loc="best", ncols=2 if a is ax[0, 0] else 1)
fig.suptitle("720秒 LIO 四组耗时、输出新鲜度与资源对比", fontsize=17)
fig.supxlabel("帧计时不含入口回调、裁剪和 IMU 去畸变。D 删除 z>10 m 且仰角>30° 的点；各组为不同时间的单次运行，背景负载未隔离。", fontsize=10)
fig.savefig(OUT / "performance.png", dpi=170)
plt.close(fig)
print(pd.DataFrame(rows).to_string(index=False))
print(OUT)
