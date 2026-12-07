"""Compare recorded 720 s LIO replays locally; does not run a replay."""
import json
import os
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

RUNS = Path(__file__).resolve().parents[1] / "output/raw_720_20261113"
REF, TRIAL = RUNS / "lio_only_streaming", RUNS / "lio_iter3_streaming"
OUT = RUNS / "iteration_comparison"
WINDOW = (480, 512)
NS = 10**9
STAMP_TOLERANCE_NS = 1000  # Text/ROS rounding only, never bridge different scans.
XYZ, Q = ["x", "y", "z"], ["qx", "qy", "qz", "qw"]
FIELDS = re.compile(r"(\w+)=(-?\d+(?:\.\d+)?)")
ITERATION = re.compile(r"effective feature num: (\d+) average residual: (\S+)")


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return None
    return dict(mean=float(a.mean()), rms=float(np.sqrt(np.mean(a**2))),
                **dict(zip(("p50", "p95", "p99", "max"), np.percentile(a, [50, 95, 99, 100]).tolist())))


def parse_fields(line):
    fields = dict(FIELDS.findall(line))
    sec, frac = fields.pop("stamp").split(".")
    return int(sec) * NS + int(frac.ljust(9, "0")), {k: float(v) for k, v in fields.items()}


def load_run(path):
    summary = json.loads((path / "summary.json").read_text(encoding="utf-8"))
    start = summary["replay"]["source_start_ns"]
    wall_start = summary["replay"]["wall_start_mono_ns"]
    odom = pd.read_csv(path / "backlog/odom.csv", usecols=["source_ns", "source_age_s", *XYZ, *Q])
    traj = pd.read_csv(path / "trajectory.csv", usecols=["utc_ns", "x_m", "y_m", "z_m", *Q])
    assert np.array_equal(odom.source_ns, traj.utc_ns), path
    np.testing.assert_allclose(odom[XYZ + Q], traj[["x_m", "y_m", "z_m", *Q]], atol=1e-12, rtol=0)
    odom["t"] = (odom.source_ns - start) / NS
    odom["age_ms"] = odom.source_age_s * 1000

    frames, observations, init_lines = [], [], []
    with (path / "lio.log").open(encoding="utf-8", errors="replace") as log:
        for line in log:
            if "[LIO_ADAPTIVE]" in line:
                stamp, current = parse_fields(line)
                iterations = []
            elif "Raw feature num:" in line:
                match = ITERATION.search(line)
                iterations.append((int(match[1]), float(match[2])))
            elif "[LIO_FRAME]" in line or "[LIO_MAP]" in line:
                stage_stamp, stage_fields = parse_fields(line)
                assert stage_stamp == stamp, line
                current.update(stage_fields)
                if "[LIO_MAP]" in line:
                    frames.append(dict(source_ns=stamp, iterations=len(iterations), **current))
                    for i, (count, residual) in enumerate(iterations, 1):
                        observations.append((stamp, len(iterations), i, count, residual))
            elif "IMU Initial" in line or "Gravity Alignment" in line:
                init_lines.append(line.rstrip())

    frames = pd.DataFrame(frames)
    assert len(frames) == len(odom) == summary["odom"]["samples"], path
    assert np.all(np.abs(frames.source_ns.to_numpy() - odom.source_ns.to_numpy()) <= STAMP_TOLERANCE_NS), path
    frames["t"] = (frames.source_ns - start) / NS
    frames["age_ms"] = odom.age_ms
    iterations = pd.DataFrame(observations, columns=["source_ns", "frame_iterations", "iteration",
                                                    "effective_features", "mean_abs_residual"])

    resources = pd.read_csv(path / "resources.csv")
    pids = dict(line.split("=") for line in (path / "pids.txt").read_text().splitlines())
    lio = resources.loc[resources.pid == int(pids["lio"])].copy()
    lio["t"] = (lio.monotonic_ns - wall_start) / NS
    return dict(odom=odom, frames=frames, iterations=iterations, summary=summary, lio=lio,
                init_lines=init_lines)


def compare_paths(ref, trial):
    # Pair exact stamps (or a unique nearest stamp within the rounding tolerance).
    a, b = ref.source_ns.to_numpy(), trial.source_ns.to_numpy()
    assert np.all(np.diff(a) > 0) and np.all(np.diff(b) > 0)
    pos = np.searchsorted(b, a)
    lo, hi = np.maximum(pos - 1, 0), np.minimum(pos, len(b) - 1)
    nearest = np.where(np.abs(b[lo] - a) < np.abs(b[hi] - a), lo, hi)
    inside = (a >= b[0] - STAMP_TOLERANCE_NS) & (a <= b[-1] + STAMP_TOLERANCE_NS)
    i = np.flatnonzero(inside & (np.abs(b[nearest] - a) <= STAMP_TOLERANCE_NS))
    j = nearest[i]
    assert len(j) and np.all(np.diff(j) > 0), "No one-to-one source-stamp pairing"
    p, q = ref[XYZ].to_numpy()[i], trial[XYZ].to_numpy()[j]
    r, s = Rotation.from_quat(ref[Q].to_numpy()[i]), Rotation.from_quat(trial[Q].to_numpy()[j])
    heading = np.arctan2(r.as_matrix()[0, 1, 0], r.as_matrix()[0, 0, 0])
    heading_trial = np.arctan2(s.as_matrix()[0, 1, 0], s.as_matrix()[0, 0, 0])
    yaw = (heading - heading_trial + np.pi) % (2 * np.pi) - np.pi
    anchor = Rotation.from_rotvec([0, 0, yaw])
    aligned = anchor.apply(q - q[0]) + p[0]
    pairs = pd.DataFrame(dict(source_ns=a[i], trial_source_ns=b[j], t=ref.t.to_numpy()[i],
                              raw_separation_m=np.linalg.norm(q - p, axis=1),
                              anchored_separation_m=np.linalg.norm(aligned - p, axis=1),
                              anchored_horizontal_m=np.linalg.norm((aligned - p)[:, :2], axis=1),
                              anchored_z_trial_minus_ref_m=aligned[:, 2] - p[:, 2],
                              anchored_z_absolute_m=np.abs(aligned[:, 2] - p[:, 2])))
    metadata = dict(
        matched_count=len(i), exact_count=int(np.sum(a[i] == b[j])),
        unmatched_ref=len(a) - len(i), unmatched_trial=len(b) - len(j),
        max_stamp_difference_ns=int(np.max(np.abs(a[i] - b[j]))), interpolation=False,
        source_seconds_first_last=pairs.t.iloc[[0, -1]].tolist(),
        trial_to_ref_initial_yaw_deg=float(np.rad2deg(yaw)),
        initial_ref_xyz_m=p[0].tolist(), initial_trial_xyz_m=q[0].tolist(),
        initial_ref_minus_trial_xyz_m=(p[0] - q[0]).tolist(),
        initial_orientation_separation_deg=float(np.rad2deg((r[0].inv() * s[0]).magnitude())),
        metrics={col: dict(**stats(pairs[col]), endpoint=float(pairs[col].iloc[-1]))
                 for col in pairs.columns[3:]})
    # Relative SE(3) increments in each run's starting body frame for the segment.
    # Skip horizons with no nearby matched scan; no interpolation/extrapolation.
    t = pairs.t.to_numpy()
    relative = {}
    for horizon in (0.1, 1.0, 10.0):
        end = np.searchsorted(t, t + horizon)
        lo, hi = np.maximum(end - 1, 0), np.minimum(end, len(t) - 1)
        end = np.where(np.abs(t[lo] - t - horizon) < np.abs(t[hi] - t - horizon), lo, hi)
        begin = np.flatnonzero((t + horizon <= t[-1]) & (end > np.arange(len(t))) &
                               (np.abs(t[end] - t - horizon) <= .06))
        end = end[begin]
        u, v = r[begin], s[begin]
        translation = u.inv().apply(p[end] - p[begin]) - v.inv().apply(q[end] - q[begin])
        rotation = (u.inv() * r[end]).inv() * (v.inv() * s[end])
        relative[str(horizon)] = dict(
            pairs=len(begin), actual_horizon_s=stats(t[end] - t[begin]),
            relative_translation_difference_m=stats(np.linalg.norm(translation, axis=1)),
            relative_rotation_difference_deg=stats(np.rad2deg(rotation.magnitude())))
    metadata["body_frame_relative_motion"] = relative
    return pairs, metadata, aligned


def describe(run, limit):
    f, it, s = run["frames"], run["iterations"], run["summary"]
    timing = ["total_ms", "icp_ms", "map_ms", "downsample_ms", "cleanup_ms", "age_ms"]
    window = f[f.t.between(*WINDOW)]
    steady = f[f.t >= 30]
    active_lio = run["lio"][run["lio"].t.between(30, f.t.iloc[-1])]
    before_cap = it[it.frame_iterations == limit]
    cap_pairs = before_cap[before_cap.iteration == limit].merge(
        before_cap[before_cap.iteration == 3], on="source_ns", suffixes=("_final", "_3"))
    return dict(
        iteration_cap=limit, frames=len(f),
        iteration_histogram={int(k): int(v) for k, v in f.iterations.value_counts().sort_index().items()},
        per_iteration={int(k): dict(rows=len(g), **{col: stats(g[col]) for col in
                       ("effective_features", "mean_abs_residual")}) for k, g in it.groupby("iteration")},
        cap_hit_per_iteration={int(k): dict(rows=len(g), **{col: stats(g[col]) for col in
                               ("effective_features", "mean_abs_residual")})
                               for k, g in before_cap.groupby("iteration")},
        cap_hit_final_minus_iter3={
            "rows": len(cap_pairs),
            **{col: stats(cap_pairs[f"{col}_final"] - cap_pairs[f"{col}_3"]) for col in
               ("effective_features", "mean_abs_residual")},
            **{f"absolute_{col}": stats(np.abs(cap_pairs[f"{col}_final"] - cap_pairs[f"{col}_3"]))
               for col in ("effective_features", "mean_abs_residual")}},
        full_timing={k: stats(f[k]) for k in timing},
        source_ge_30s_timing={k: stats(steady[k]) for k in timing},
        replay_wall_30s_to_source_end_lio_resources={col: stats(active_lio[col]) for col in
                                                    ("cpu_percent_one_core", "rss_mib")},
        spike_window_source_s=list(WINDOW), spike_window_frames=len(window),
        spike_window_timing={k: stats(window[k]) for k in timing},
        source_seconds_at_peak_age=float(f.loc[f.age_ms.idxmax(), "t"]),
        source_seconds_at_peak_total=float(f.loc[f.total_ms.idxmax(), "t"]),
        frames_total_over_50ms=int((f.total_ms > 50).sum()),
        frames_total_over_50ms_fraction=float((f.total_ms > 50).mean()),
        frames_total_over_100ms=int((f.total_ms > 100).sum()),
        frames_age_over_100ms=int((f.age_ms > 100).sum()),
        lio_input_and_output=dict(run=s["run"], replay=s["replay"], input=s["input"],
                                  lidar_sender=s["lidar_sender"], imu_sender=s["imu_sender"],
                                  odom=s["odom"]),
        imu_sender_nonincreasing=s["imu_sender_nonincreasing"], native_errors=s["native_errors"],
        lio_resources={col: stats(run["lio"][col]) for col in ("cpu_percent_one_core", "rss_mib")},
        init_lines=run["init_lines"])


def plot_paths(ref, trial, pairs, aligned):
    fig, ax = plt.subplots(2, 2, figsize=(13, 9), layout="constrained")
    r, s = ref["odom"], trial["odom"]
    ax[0, 0].plot(r.x, r.y, label="Max 5", color="#23558b")
    ax[0, 0].plot(s.x, s.y, label="Max 3", color="#ad4a2c", alpha=.75)
    ax[0, 0].set(xlabel="X (m)", ylabel="Y (m)", title="Raw XY (separate odom frames)")
    ax[0, 1].plot(r.x, r.y, label="Max 5", color="#23558b")
    ax[0, 1].plot(aligned[:, 0], aligned[:, 1], label="Max 3, start aligned", color="#ad4a2c", alpha=.75)
    ax[0, 1].set(xlabel="X (m)", ylabel="Y (m)", title="XY with starting translation and yaw only")
    for axis in ax[0]:
        axis.axis("equal")
    ax[1, 0].plot(r.t, r.z, label="Max 5", color="#23558b")
    ax[1, 0].plot(s.t, s.z, label="Max 3", color="#ad4a2c")
    ax[1, 0].set(xlabel="Source elapsed (s)", ylabel="Z (m)", title="Raw estimated height")
    ax[1, 1].plot(pairs.t, pairs.raw_separation_m, label="Raw", color="#9c744d")
    ax[1, 1].plot(pairs.t, pairs.anchored_separation_m, label="Start aligned", color="#38427e")
    ax[1, 1].set(xlabel="Source elapsed (s)", ylabel="3D separation (m)",
                 title="Paired path separation (max 5 is not ground truth)")
    for axis in ax.flat:
        axis.legend(loc="best")
    fig.savefig(OUT / "trajectories.png", dpi=150)
    plt.close(fig)


def plot_timing(ref, trial, window=None):
    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True, layout="constrained")
    for label, color, run in (("Max 5", "#23558b", ref), ("Max 3", "#ad4a2c", trial)):
        f = run["frames"]
        if window:
            f = f[f.t.between(*window)]
        for axis, col in zip(ax, ("total_ms", "icp_ms", "age_ms")):
            axis.plot(f.t, f[col], color=color, lw=.75, alpha=.85, label=label)
    ax[0].axhline(100, color="grey", ls="--", lw=.7, label="Nominal scan period")
    ax[0].set(ylabel="Total (ms)", title="Native handleLIO time (not callback-to-output time)")
    ax[1].set(ylabel="ICP (ms)", title="Matching and iterated filter")
    ax[2].set(ylabel="Source age (ms)", xlabel="Source elapsed (s)",
              title="Odometry freshness proxy (not pure queue delay)")
    for axis in ax:
        axis.legend(loc="upper right")
        if window:
            axis.set_xlim(window)
    fig.savefig(OUT / ("timing_500s.png" if window else "timing.png"), dpi=150)
    plt.close(fig)


def early_divergence(ref, trial, pairs):
    # Inspect the observed initial divergence; this is not a pre-registered interval.
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True, layout="constrained")
    view = pairs[pairs.t.between(10, 22)]
    ax[0].plot(view.t, view.anchored_separation_m, color="#38427e", label="Start-aligned separation")
    report, joined = {}, []
    for label, color, run in (("max5", "#23558b", ref), ("max3", "#ad4a2c", trial)):
        f = run["frames"]
        it = run["iterations"].merge(f[["source_ns", "t"]], on="source_ns")
        final = it[it.iteration == it.frame_iterations]
        for k in (3, 5):
            stage = it[it.t.between(10, 22) & (it.iteration == k)]
            if len(stage):
                ax[1].plot(stage.t, stage.effective_features, color=color,
                           ls="--" if k == 5 else "-", label=f"{label}, iteration {k}")
                ax[2].plot(stage.t, stage.mean_abs_residual * 1000, color=color,
                           ls="--" if k == 5 else "-", label=f"{label}, iteration {k}")
        local = f[f.t.between(10, 22)]
        ax[3].plot(local.t, local.age_ms, color=color, label=label)
        report[label] = {}
        for lo, hi in ((12, 14), (14, 18), (14, 20), (18, 22)):
            stage = f[f.t.between(lo, hi, inclusive="left")]
            obs = it[it.source_ns.isin(stage.source_ns)]
            last = final[final.source_ns.isin(stage.source_ns)]
            third = obs[obs.iteration == 3]
            d = last.merge(third, on="source_ns", suffixes=("_final", "_3"))
            cols = ["effective_features", "mean_abs_residual"]
            report[label][f"{lo}–{hi}"] = dict(
                frames=len(stage),
                means={k: float(stage[k].mean()) for k in ["input", "kept", "leaf", "icp_ms", "age_ms"]},
                iterations={int(k): g[cols].mean().to_dict() for k, g in obs.groupby("iteration")},
                final_minus_3={k: stats(d[f"{k}_final"] - d[f"{k}_3"]) for k in cols},
                absolute_final_minus_3={k: stats(np.abs(d[f"{k}_final"] - d[f"{k}_3"])) for k in cols})
        joined.append(f[f.t.between(14, 20, inclusive="left")])
    matched = joined[0].merge(joined[1], on="source_ns", suffixes=("_5", "_3"))
    report["matched_14_to_20_s"] = dict(
        rows=len(matched),
        **{col: dict(exact=int((matched[f"{col}_3"] == matched[f"{col}_5"]).sum()),
                     absolute_difference=stats(np.abs(matched[f"{col}_3"] - matched[f"{col}_5"])))
           for col in ["input", "kept", "leaf"]})
    for axis, label in zip(ax, ("Separation (m)", "Effective features", "Native mean abs. residual (mm)",
                               "Source age (ms)")):
        axis.set(ylabel=label, xlim=(10, 22))
        axis.axvspan(14, 18, alpha=.08, color="#ad4a2c")
        axis.legend(loc="best", ncols=2)
    ax[0].set_title("Early divergence: same source stamps, distinct LIO estimates")
    ax[-1].set_xlabel("Source elapsed (s)")
    fig.savefig(OUT / "early_divergence.png", dpi=150)
    plt.close(fig)
    return report


def main():
    ref = load_run(REF)
    if os.environ.get("LIO_ITERATION_SELFTEST") == "1":
        # Baseline identity plus independent artificial yaw/translation; write no experiment output.
        r = ref["odom"]
        _, meta, _ = compare_paths(r, r.copy())
        assert meta["matched_count"] == len(r)
        assert meta["metrics"]["raw_separation_m"]["max"] == 0
        artificial = r.copy()
        yaw = Rotation.from_rotvec([0, 0, .25])
        artificial[XYZ] = yaw.apply(r[XYZ]) + [3, 5, -7]
        artificial[Q] = (yaw * Rotation.from_quat(r[Q])).as_quat()
        artificial["source_ns"] += 256
        _, meta, _ = compare_paths(r, artificial)
        assert meta["matched_count"] == len(r) and meta["exact_count"] == 0
        assert meta["metrics"]["raw_separation_m"]["max"] > 1
        assert meta["metrics"]["anchored_separation_m"]["max"] < 1e-10
        for horizon in meta["body_frame_relative_motion"].values():
            assert horizon["relative_translation_difference_m"]["max"] < 1e-10
            assert horizon["relative_rotation_difference_deg"]["max"] < 1e-10
        assert describe(ref, 5)["iteration_histogram"] == {2: 1, 3: 72, 4: 322, 5: 6758}
        print("Synthetic baseline self-comparison passed (identity, yaw/translation, 256 ns stamp offset); no output written.")
        return

    trial = load_run(TRIAL)
    assert ref["summary"]["replay"]["source_start_ns"] == trial["summary"]["replay"]["source_start_ns"]
    pairs, meta, aligned = compare_paths(ref["odom"], trial["odom"])
    output = dict(
        max5=describe(ref, 5), max3=describe(trial, 3), paths=meta,
        notes=[
            "Max 5 is a comparison reference, not ground truth. No full-path fit, scale or tilt correction.",
            "Only first matched position and yaw anchor the max-3 path. Relative motion uses each segment's initial body frame.",
            "Stamps paired one-to-one within 1 us to tolerate serialization rounding; no interpolation.",
            "Native average residual uses the current effective set; membership can change even at equal count.",
            "Residual is not a fixed objective and does not measure the state increment, which is not logged.",
            "handleLIO excludes callbacks/preprocessing and IMU deskew; observed source age is a freshness proxy.",
        ])
    OUT.mkdir(parents=True, exist_ok=True)
    pairs.to_csv(OUT / "paired_paths.csv", index=False)
    for run, limit in ((ref, 5), (trial, 3)):
        run["iterations"].to_csv(OUT / f"max{limit}_iterations.csv", index=False)
        run["frames"].to_csv(OUT / f"max{limit}_frames.csv", index=False)
    (OUT / "comparison.json").write_text(json.dumps(output, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plt.style.use("seaborn-v0_8-whitegrid")
    plot_paths(ref, trial, pairs, aligned)
    plot_timing(ref, trial)
    plot_timing(ref, trial, WINDOW)
    early = early_divergence(ref, trial, pairs)
    (OUT / "early_divergence.json").write_text(json.dumps(early, indent=2, allow_nan=False) + "\n",
                                               encoding="utf-8")
    print(OUT / "comparison.json")


if __name__ == "__main__":
    main()
