#!/usr/bin/env python3
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAW_DIR = os.path.expanduser("~/outdoor_navigation/logs/lio_crop_viz_20261124")
OUT_DIR = os.path.expanduser("~/outdoor_navigation/tests/foliage_filter/out")
FRAMES = ["60s", "120s", "200s", "280s", "360s", "500s", "620s"]

RAW_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2"), ("pad", "<u2")])

# Colors for channels: 1=Ground(dodgerblue), 2=Plane(cyan), 3=Trunk(gold), 4=LowObj(orange/magenta)
CH_COLORS = {
    1: "#3b82f6",  # Ground - blue
    2: "#22d3ee",  # Plane - cyan
    3: "#facc15",  # Trunk - yellow
    4: "#f97316",  # LowObj (Car/E-bike) - orange
}

def load_frame(fr):
    a = np.fromfile(os.path.join(RAW_DIR, f"raw_{fr}.bin"), dtype=RAW_DT)
    r2 = a["x"]**2 + a["y"]**2 + a["z"]**2
    valid = r2 >= 0.25
    return a["x"], a["y"], a["z"], valid

def load_lbl(fr, preset):
    return np.fromfile(os.path.join(OUT_DIR, f"lbl_{fr}_{preset}.bin"), dtype=np.uint8)

def make_bev_plot(preset_a="dual_ch", preset_b="full_strict", suffix=""):
    fig, axes = plt.subplots(len(FRAMES), 4, figsize=(22, 34), facecolor="#0b0f17")
    plt.subplots_adjust(left=0.04, right=0.98, top=0.96, bottom=0.02, wspace=0.08, hspace=0.14)
    fig.suptitle(f"7-Frame Full BEV [-25m, +25m]: RAW vs {preset_a} vs {preset_b} (Channel & Height)",
                 color="white", fontsize=18, fontweight="bold")

    col_titles = [
        "RAW (stride=1, colored by z)",
        f"{preset_a}: Blue=Gnd Cyan=Pln Yel=Trk (Red=Drop)",
        f"{preset_b}: +Org=Car/Bike (Red=Drop)",
        f"{preset_b}: KEPT ONLY (colored by z, check leaves!)",
    ]
    for ci, t in enumerate(col_titles):
        axes[0, ci].set_title(t, color="white", fontsize=12, pad=8)

    for ri, fr in enumerate(FRAMES):
        x, y, z, valid = load_frame(fr)
        la = load_lbl(fr, preset_a)
        lb = load_lbl(fr, preset_b)
        in_box = valid & (np.abs(x) <= 25) & (np.abs(y) <= 25)

        # Notice in previous plots, LiDAR X is right/left or forward? Let's plot (-y, x) or (x, y) consistently.
        # In s2_multiframe_full_bev.png, robot forward is +Y (actually let's check: in jt128_lio.yaml extrinsic_R is +90 yaw, so LiDAR X is right, Y is forward!)
        # Wait: let's plot (x, y) — x horizontal, y vertical!
        for ci in range(4):
            ax = axes[ri, ci]
            ax.set_facecolor("#0f172a")
            ax.set_xlim(-25, 25)
            ax.set_ylim(-25, 25)
            ax.set_aspect("equal")
            ax.tick_params(colors="#94a3b8", labelsize=7)
            ax.grid(color="#1e293b", linewidth=0.5)
            ax.plot(0, 0, "^", color="white", markersize=5, zorder=10)
            if ci == 0:
                ax.set_ylabel(f"t = {fr}", color="white", fontsize=12, fontweight="bold")

        # Col 0: RAW by z
        m0 = in_box
        axes[ri, 0].scatter(x[m0], y[m0], c=np.clip(z[m0], -0.5, 12.0), cmap="turbo", s=0.4, alpha=0.8, linewidths=0)
        axes[ri, 0].text(-24, 22, f"RAW={valid.sum():,}\nz>6m={(valid & (z>6)).sum():,}", color="white", fontsize=8,
                         bbox=dict(facecolor="#0f172a", alpha=0.75, edgecolor="#334155"))

        # Col 1 & 2: Channel colored + faint dropped
        for ci, lbl in [(1, la), (2, lb)]:
            ax = axes[ri, ci]
            drop = in_box & (lbl == 0)
            ax.scatter(x[drop], y[drop], c="#7f1d1d", s=0.25, alpha=0.25, linewidths=0)
            for ch in [1, 2, 4, 3]:
                mc = in_box & (lbl == ch)
                if mc.any():
                    ax.scatter(x[mc], y[mc], c=CH_COLORS[ch], s=0.55 if ch != 3 else 0.9, alpha=0.85, linewidths=0)
            ax.text(-24, 20.5,
                    f"Kept={(lbl>0).sum():,} ({100*(lbl>0).sum()/valid.sum():.1f}%)\n"
                    f"G:{(lbl==1).sum()} P:{(lbl==2).sum()} T:{(lbl==3).sum()} O:{(lbl==4).sum()}",
                    color="white", fontsize=8, bbox=dict(facecolor="#0f172a", alpha=0.8, edgecolor="#334155"))

        # Col 3: Kept only colored by z
        mk = in_box & (lb > 0)
        axes[ri, 3].scatter(x[mk], y[mk], c=np.clip(z[mk], -0.5, 12.0), cmap="turbo", s=0.6, alpha=0.9, linewidths=0)
        z3 = (valid & (lb > 0) & (z > 3.0)).sum()
        z6 = (valid & (lb > 0) & (z > 6.0)).sum()
        axes[ri, 3].text(-24, 21.5, f"Kept z>3m: {z3:,}\nKept z>6m: {z6:,}", color="white", fontsize=8,
                         bbox=dict(facecolor="#0f172a", alpha=0.8, edgecolor="#334155"))

    out_path = os.path.join(OUT_DIR, f"viz_full_bev_7frames{suffix}.png")
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    print("Saved:", out_path)

def make_detail_plot(preset="full_strict", suffix=""):
    fig, axes = plt.subplots(len(FRAMES), 3, figsize=(21, 32), facecolor="#0b0f17")
    plt.subplots_adjust(left=0.04, right=0.98, top=0.96, bottom=0.02, wspace=0.10, hspace=0.16)
    fig.suptitle(f"7-Frame Near-Ground [-15,+15] (z<=3.5m) & Side Profile (Y vs Z): {preset}",
                 color="white", fontsize=17, fontweight="bold")

    col_titles = [
        "Near-Ground [-15,+15], z<=3.5m (Blue=Gnd Cyan=Pln Yel=Trk Org=Car/Bike Red=Drop)",
        "RAW Side Profile (Y vs Z, |X|<=20m)",
        f"{preset} Side Profile (Kept by Channel, Faint Gray=Dropped Canopy)",
    ]
    for ci, t in enumerate(col_titles):
        axes[0, ci].set_title(t, color="white", fontsize=11, pad=8)

    for ri, fr in enumerate(FRAMES):
        x, y, z, valid = load_frame(fr)
        lb = load_lbl(fr, preset)

        # Col 0: Near-ground
        ax = axes[ri, 0]
        ax.set_facecolor("#0f172a")
        ax.set_xlim(-15, 15); ax.set_ylim(-15, 15); ax.set_aspect("equal")
        ax.grid(color="#1e293b", linewidth=0.5); ax.tick_params(colors="#94a3b8", labelsize=7)
        ax.set_ylabel(f"t = {fr}", color="white", fontsize=12, fontweight="bold")
        ng = valid & (np.abs(x) <= 15) & (np.abs(y) <= 15) & (z <= 3.5)
        drop = ng & (lb == 0)
        ax.scatter(x[drop], y[drop], c="#ef4444", s=0.45, alpha=0.45, linewidths=0)
        for ch in [1, 2, 4, 3]:
            mc = ng & (lb == ch)
            if mc.any():
                ax.scatter(x[mc], y[mc], c=CH_COLORS[ch], s=0.75 if ch != 3 else 1.2, alpha=0.9, linewidths=0)
        ax.plot(0, 0, "^", color="white", markersize=6, zorder=10)
        g_raw = (ng & (z <= 0.1)).sum()
        g_kept = (ng & (z <= 0.1) & (lb > 0)).sum()
        obj_raw = (ng & (z > 0.1) & (z <= 2.0)).sum()
        obj_kept = (ng & (z > 0.1) & (z <= 2.0) & (lb > 0)).sum()
        ax.text(-14.2, 12.2, f"Gnd(z<=0.1): {100*g_kept/max(1,g_raw):.1f}%\nLowObj(0.1-2m): {100*obj_kept/max(1,obj_raw):.1f}%",
                color="white", fontsize=8, bbox=dict(facecolor="#0f172a", alpha=0.8, edgecolor="#334155"))

        # Col 1 & 2: Side profile (Y vs Z, |X|<=20)
        side = valid & (np.abs(x) <= 20) & (np.abs(y) <= 25) & (z >= -1.0) & (z <= 18.0)
        for ci in [1, 2]:
            ax = axes[ri, ci]
            ax.set_facecolor("#0f172a")
            ax.set_xlim(-25, 25); ax.set_ylim(-1, 18)
            ax.grid(color="#1e293b", linewidth=0.5); ax.tick_params(colors="#94a3b8", labelsize=7)
            ax.axhline(0.0, color="#334155", linewidth=0.6)
            ax.axhline(2.2, color="#475569", linewidth=0.6, linestyle="--")
            ax.axhline(6.0, color="#475569", linewidth=0.6, linestyle=":")

        axes[ri, 1].scatter(y[side], z[side], c=np.clip(z[side], -0.5, 12.0), cmap="turbo", s=0.45, alpha=0.75, linewidths=0)
        s_drop = side & (lb == 0)
        axes[ri, 2].scatter(y[s_drop], z[s_drop], c="#475569", s=0.25, alpha=0.22, linewidths=0)
        for ch in [1, 2, 4, 3]:
            mc = side & (lb == ch)
            if mc.any():
                axes[ri, 2].scatter(y[mc], z[mc], c=CH_COLORS[ch], s=0.65 if ch != 3 else 1.0, alpha=0.9, linewidths=0)

    out_path = os.path.join(OUT_DIR, f"viz_detail_7frames{suffix}.png")
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    print("Saved:", out_path)

if __name__ == "__main__":
    suf = sys.argv[1] if len(sys.argv) > 1 else ""
    p_a = sys.argv[2] if len(sys.argv) > 2 else "dual_ch"
    p_b = sys.argv[3] if len(sys.argv) > 3 else "full_strict"
    make_bev_plot(p_a, p_b, suf)
    make_detail_plot(p_b, suf)
