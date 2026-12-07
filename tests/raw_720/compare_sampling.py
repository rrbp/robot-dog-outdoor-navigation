"""Compare point budgets at max 3 iterations, reusing the native-log parser."""
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation, Slerp

from compare_iterations import load_run, describe, stats, XYZ, Q

RUNS = Path(__file__).resolve().parents[1] / "output/raw_720_20261113"
REF = RUNS / "lio_iter3_streaming"
TRIAL = RUNS / "lio_iter3_stride6_40k_clean"
OUT = RUNS / "sampling_comparison"
COLORS = ("#23558b", "#bd522c")
LABELS = ("Stride 4 / 60k / max 3", "Stride 6 / 40k / max 3")


def compare_paths(ref, trial):
    # A changed stride can change the last retained firing time (odom stamp).
    # Interpolate only inside common coverage, never extrapolate a missing tail.
    a, b = ref.source_ns.to_numpy(), trial.source_ns.to_numpy()
    assert np.all(np.diff(a) > 0) and np.all(np.diff(b) > 0)
    selected = (a >= b[0]) & (a <= b[-1])
    a = a[selected]
    origin = int(a[0])
    t, tq = (a - origin) / 1e9, (b - origin) / 1e9
    p = ref.loc[selected, XYZ].to_numpy()
    q = np.column_stack([np.interp(t, tq, trial[col]) for col in XYZ])
    rp = Rotation.from_quat(ref.loc[selected, Q].to_numpy())
    rq = Slerp(tq, Rotation.from_quat(trial[Q]))(t)
    hp = np.arctan2(rp.as_matrix()[:, 1, 0], rp.as_matrix()[:, 0, 0])
    hq = np.arctan2(rq.as_matrix()[:, 1, 0], rq.as_matrix()[:, 0, 0])
    heading = (hq - hp + np.pi) % (2 * np.pi) - np.pi
    initial = Rotation.from_rotvec([0, 0, -heading[0]]).apply(q - q[0]) + p[0]

    # Shape-only diagnostic: one planar rotation/translation, no scale/tilt fit.
    x, y = q[:, :2] - q[:, :2].mean(axis=0), p[:, :2] - p[:, :2].mean(axis=0)
    theta = np.arctan2(np.sum(x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]), np.sum(x * y))
    rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    translation = p[:, :2].mean(axis=0) - q[:, :2].mean(axis=0) @ rot.T
    shape = q[:, :2] @ rot.T + translation

    pos = np.searchsorted(b, a)
    lo, hi = np.maximum(pos - 1, 0), np.minimum(pos, len(b) - 1)
    nearest = np.where(np.abs(b[lo] - a) < np.abs(b[hi] - a), lo, hi)
    pairs = pd.DataFrame(dict(
        source_ns=a, t=ref.loc[selected, "t"].to_numpy(), nearest_trial_offset_ns=b[nearest] - a,
        raw_horizontal_m=np.linalg.norm(q[:, :2] - p[:, :2], axis=1),
        initial_aligned_horizontal_m=np.linalg.norm(initial[:, :2] - p[:, :2], axis=1),
        shape_fit_horizontal_m=np.linalg.norm(shape - p[:, :2], axis=1),
        initial_aligned_z_difference_m=initial[:, 2] - p[:, 2],
        absolute_z_difference_m=np.abs(initial[:, 2] - p[:, 2]),
        heading_trial_minus_ref_deg=np.rad2deg(heading)))
    summary = dict(
        comparison_samples=len(a), exact_stamps=int(np.sum(b[nearest] == a)),
        reference_samples=len(ref), trial_samples=len(trial),
        source_seconds_first_last=pairs.t.iloc[[0, -1]].tolist(),
        nearest_stamp_abs_offset_ns=stats(np.abs(b[nearest] - a)),
        interpolation="XYZ linear and orientation SLERP at reference stamps within common coverage",
        initial_yaw_correction_deg=float(-np.rad2deg(heading[0])),
        shape_only_fit=dict(yaw_correction_deg=float(np.rad2deg(theta)),
                            xy_translation_m=translation.tolist(), scale=1,
                            meaning="Best XY rigid fit over common trajectory; removes global heading/translation, not a localization accuracy score"),
        metrics={col: dict(**stats(pairs[col]), endpoint=float(pairs[col].iloc[-1]))
                 for col in pairs.columns[3:]})
    summary["after_30s_metrics"] = {col: stats(pairs.loc[pairs.t >= 30, col]) for col in
                                     ("shape_fit_horizontal_m", "absolute_z_difference_m")}
    relative = {}
    for horizon in (1, 10):
        end = np.searchsorted(t, t + horizon)
        begin = np.flatnonzero(end < len(t))
        end = end[begin]
        dp = rp[begin].inv().apply(p[end] - p[begin])
        dq = rq[begin].inv().apply(q[end] - q[begin])
        dr = (rp[begin].inv() * rp[end]).inv() * (rq[begin].inv() * rq[end])
        relative[str(horizon)] = dict(pairs=len(begin), actual_dt_s=stats(t[end] - t[begin]),
                                      translation_difference_m=stats(np.linalg.norm(dq - dp, axis=1)),
                                      rotation_difference_deg=stats(np.rad2deg(dr.magnitude())))
    summary["body_relative_motion"] = relative
    return summary, pairs, p, q, initial, shape


def point_counts(run):
    f = run["frames"]
    return dict(
        pre_spatial_points=stats(f.input), retained_points=stats(f.kept), leaf_m=stats(f.leaf),
        input_points_per_source_second=float(f.input.sum() / f.dt.sum()),
        retained_points_per_source_second=float(f.kept.sum() / f.dt.sum()),
        target_points_per_source_second=float(np.median(f.target / f.dt)),
        at_max_leaf_fraction=float((f.leaf >= .5 - 1e-6).mean()),
        retained_over_target_fraction=float((f.kept > f.target).mean()),
        retained_over_110pct_target_fraction=float((f.kept > 1.1 * f.target).mean()),
        effective_features=stats(run["iterations"].groupby("source_ns").last().effective_features))


def late_delay_audit(run):
    raw = run["summary"]["replay"]
    streams = {}
    for name in ("odom", "input", "body", "world"):
        s = pd.read_csv(TRIAL / "backlog" / f"{name}.csv", usecols=[
            "source_ns", "recv_monotonic_ns", "source_age_s"])
        s["t"] = (s.source_ns - raw["source_start_ns"]) / 1e9
        s["age_ms"] = s.source_age_s * 1000
        s["wall_age_ms"] = (s.recv_monotonic_ns - raw["wall_start_mono_ns"]
                            - s.source_ns + raw["source_start_ns"]) / 1e6
        streams[name] = s
    o, f = streams["odom"], run["frames"].copy()
    assert len(o) == len(f)
    f["wall_age_ms"] = o.wall_age_ms
    f["arrival_interval_ms"] = o.recv_monotonic_ns.diff() / 1e6
    prefix = f.core_ms - f.map_ms
    suffix = f.total_ms - prefix
    f["untimed_gap_proxy_ms"] = f.arrival_interval_ms - suffix.shift() - prefix
    joined = o.merge(streams["body"][["source_ns", "recv_monotonic_ns", "age_ms"]],
                     on="source_ns", suffixes=("_odom", "_body"))
    joined["body_after_odom_ms"] = (joined.recv_monotonic_ns_body - joined.recv_monotonic_ns_odom) / 1e6
    imu = pd.read_csv(TRIAL / "imu_input.csv", usecols=["receive_ns", "schedule_lateness_ns"])
    imu["t"] = (imu.receive_ns - raw["source_start_ns"]) / 1e9
    windows = []
    for a, b in ((0, 670), (670, 719), (719, 721), (185, 215), (480, 512)):
        selected, body = f[f.t.between(a, b)], joined[joined.t.between(a, b)]
        windows.append(dict(
            source_seconds=[a, b], frame_samples=len(selected),
            frames={col: stats(selected[col]) for col in
                    ("total_ms", "icp_ms", "map_ms", "kept", "age_ms", "wall_age_ms", "untimed_gap_proxy_ms")},
            streams={name: dict(observed=len(s[s.t.between(a, b)]),
                                age_ms=stats(s.loc[s.t.between(a, b), "age_ms"]))
                     for name, s in streams.items()},
            body_after_same_stamp_odom_ms=stats(body.body_after_odom_ms),
            imu_dispatch_lateness_ms=stats(imu.loc[imu.t.between(a, b), "schedule_lateness_ns"] / 1e6)))
    result = dict(windows=windows,
                  first_age_over_100ms_source_s=float(f.loc[f.age_ms > 100, "t"].iloc[0]),
                  peak_wall_age_ms=float(o.wall_age_ms.max()),
                  note="Both odom and sampled body clouds arrive late. No per-publish/callback timing separates LIO untimed work from DDS/SDK delivery. BEST_EFFORT input samples are incomplete.")
    (OUT / "late_delay.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout="constrained")
    for name, color in (("odom", "#bd522c"), ("body", "#754a9c"), ("input", "#278783")):
        s = streams[name]; s = s[s.t.between(660, 721)]
        ax[0].plot(s.t, s.age_ms, lw=.8, color=color, label=name + (" (scan start)" if name == "input" else " (scan end)"))
    v = f[f.t.between(660, 721)]
    ax[1].plot(v.t, v.total_ms, label="Native handleLIO", color="#23558b")
    ax[1].axhline(100, ls="--", lw=.8, color="grey", label="Nominal scan period")
    ax[2].plot(v.t, v.untimed_gap_proxy_ms, label="Inter-output gap minus timed LIO portions", color="#8b6940")
    ax[0].set(title="Late tail: both odom and body cloud delivery are delayed", ylabel="Source age (ms)")
    ax[1].set(ylabel="Timed stage (ms)")
    ax[2].set(ylabel="Untimed gap proxy (ms)", xlabel="Source elapsed (s)", xlim=(660, 721))
    for a in ax:
        a.legend(fontsize=8)
    fig.savefig(OUT / "late_delay.png", dpi=160)
    plt.close(fig)


def figures(ref, trial, pairs, p, q, initial, shape):
    fig, ax = plt.subplots(2, 2, figsize=(12, 9), layout="constrained")
    ax[0, 0].plot(p[:, 0], p[:, 1], label=LABELS[0], color=COLORS[0])
    ax[0, 0].plot(q[:, 0], q[:, 1], label=LABELS[1], color=COLORS[1], alpha=.8)
    ax[0, 0].set(title="Raw XY at common source times", xlabel="X (m)", ylabel="Y (m)")
    ax[0, 1].plot(p[:, 0], p[:, 1], label=LABELS[0], color=COLORS[0])
    ax[0, 1].plot(shape[:, 0], shape[:, 1], label="Stride 6 / 40k, best planar fit", color=COLORS[1], alpha=.8)
    ax[0, 1].set(title="Shape only: yaw + XY translation fit, no scaling", xlabel="X (m)", ylabel="Y (m)")
    for a in ax[0]:
        a.axis("equal")
    ax[1, 0].plot(pairs.t, p[:, 2] - p[0, 2], label=LABELS[0], color=COLORS[0])
    ax[1, 0].plot(pairs.t, q[:, 2] - q[0, 2], label=LABELS[1], color=COLORS[1])
    ax[1, 0].set(title="Height relative to common first pose (not fitted)", xlabel="Source elapsed (s)", ylabel="Z (m)")
    ax[1, 1].plot(pairs.t, pairs.initial_aligned_horizontal_m, label="Starting pose alignment only", color="#8a603f")
    ax[1, 1].plot(pairs.t, pairs.shape_fit_horizontal_m, label="Best planar fit (shape only)", color="#77589d")
    ax[1, 1].set(title="Horizontal separation, not ground-truth error", xlabel="Source elapsed (s)", ylabel="Distance (m)")
    for a in ax.flat:
        a.legend(fontsize=8)
    fig.savefig(OUT / "trajectories.png", dpi=160)
    plt.close(fig)

    for window in (None, (480, 512)):
        fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout="constrained")
        for run, label, color in zip((ref, trial), LABELS, COLORS):
            f = run["frames"]
            if window:
                f = f[f.t.between(*window)]
            for a, col in zip(ax, ("total_ms", "icp_ms", "age_ms")):
                a.plot(f.t, f[col], color=color, label=label, lw=.8, alpha=.85)
        ax[0].axhline(50, color="grey", ls="--", lw=.8, label="50 ms target")
        ax[0].set(title="Native handleLIO time (excludes callbacks and IMU deskew)", ylabel="Total (ms)")
        ax[1].set(title="Matching and iterated filter", ylabel="ICP (ms)")
        ax[2].set(title="Odometry freshness proxy, not pure queue delay", ylabel="Source age (ms)", xlabel="Source elapsed (s)")
        for a in ax:
            a.legend()
            if window:
                a.set_xlim(window)
        fig.savefig(OUT / ("timing_500s.png" if window else "timing.png"), dpi=160)
        plt.close(fig)

    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout="constrained")
    for run, label, color in zip((ref, trial), LABELS, COLORS):
        f = run["frames"]
        ax[0].plot(f.t, f.input, lw=.7, color=color, label=label)
        ax[1].plot(f.t, f.kept, lw=.7, color=color, label=label)
        ax[1].plot(f.t, f.target, lw=.7, ls="--", color=color, label=label + " target")
        ax[2].plot(f.t, f.leaf, lw=.7, color=color, label=label)
    ax[0].set(title="After index stride / blind filter, before spatial sampling", ylabel="Points per scan")
    ax[1].set(title="Actual matching input versus soft point budget", ylabel="Points per scan")
    ax[2].set(title="Adaptive spatial leaf, unchanged maximum 0.5 m", ylabel="Leaf (m)", xlabel="Source elapsed (s)")
    for a in ax:
        a.legend(fontsize=8)
    fig.savefig(OUT / "points.png", dpi=160)
    plt.close(fig)


def main():
    ref = load_run(REF)
    if os.environ.get("LIO_SAMPLING_SELFTEST") == "1":
        r = ref["odom"]
        meta, _, _, _, _, _ = compare_paths(r, r.copy())
        assert meta["metrics"]["raw_horizontal_m"]["max"] < 1e-10
        artificial = r.copy()
        yaw = Rotation.from_rotvec([0, 0, .2])
        artificial[XYZ] = yaw.apply(r[XYZ]) + [3, 5, 1]
        artificial[Q] = (yaw * Rotation.from_quat(r[Q])).as_quat()
        meta, _, _, _, _, _ = compare_paths(r, artificial)
        assert meta["metrics"]["shape_fit_horizontal_m"]["max"] < 1e-10
        assert meta["metrics"]["initial_aligned_horizontal_m"]["max"] < 1e-10
        assert meta["metrics"]["absolute_z_difference_m"]["max"] < 1e-10
        assert abs(meta["shape_only_fit"]["yaw_correction_deg"] + np.rad2deg(.2)) < 1e-10
        print("Identity and known rigid transform self-tests passed; no trial output written.")
        return

    trial = load_run(TRIAL)
    assert ref["summary"]["replay"]["source_start_ns"] == trial["summary"]["replay"]["source_start_ns"]
    meta, pairs, p, q, initial, shape = compare_paths(ref["odom"], trial["odom"])
    result = dict(reference=describe(ref, 3), trial=describe(trial, 3), paths=meta,
                  reference_points=point_counts(ref), trial_points=point_counts(trial),
                  notes=["Both use max 3 iterations; stride and soft point budget change together.",
                         "No ground truth; fitted XY is a shape-only diagnostic and hides global heading/translation differences.",
                         "Native algorithm, LRU, voxel cap, IMU initialization and gates remain unchanged."])
    OUT.mkdir(parents=True, exist_ok=True)
    pairs.to_csv(OUT / "paired_paths.csv", index=False)
    for name, run in (("reference", ref), ("trial", trial)):
        run["frames"].to_csv(OUT / f"{name}_frames.csv", index=False)
    (OUT / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plt.style.use("seaborn-v0_8-whitegrid")
    figures(ref, trial, pairs, p, q, initial, shape)
    late_delay_audit(trial)
    print(OUT / "comparison.json")


if __name__ == "__main__":
    main()
