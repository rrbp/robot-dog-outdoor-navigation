#!/usr/bin/env python3
"""Interactive Open3D viewer for the 7 real JT128 frames & multi-channel foliage filter masks.

Usage:
  python3 view_open3d.py [--raw-dir DIR] [--out-dir DIR] [--frame 200s]

Hotkeys inside Open3D window:
  1 : RAW valid points
  2 : Dual-Channel (Ground + 2D Planes + 1D Trunks)
  3 : Full-Channel (Ground + 2D Planes + 1D Trunks + Cars/E-Bikes)
  C : Color kept points by semantic channel (Blue=Gnd, Cyan=Plane, Yellow=Trunk, Orange=Car/Bike)
  Z : Color kept points by height z (turbo colormap)
  D : Toggle dropped foliage overlay (faint dark red)
  N / P : Next / Previous frame (60s, 120s, 200s, 280s, 360s, 500s, 620s)
"""
import argparse
import os
import numpy as np
import open3d as o3d

FRAMES = ["60s", "120s", "200s", "280s", "360s", "500s", "620s"]
RAW_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2"), ("pad", "<u2")])

CHANNEL_RGB = {
    0: np.array([0.45, 0.08, 0.08], dtype=np.float64),  # Dropped foliage (dark red)
    1: np.array([0.23, 0.51, 0.96], dtype=np.float64),  # Ground (blue)
    2: np.array([0.13, 0.83, 0.93], dtype=np.float64),  # 2D Plane (cyan)
    3: np.array([0.98, 0.80, 0.08], dtype=np.float64),  # 1D Trunk/Pole (yellow)
    4: np.array([0.98, 0.45, 0.09], dtype=np.float64),  # Low Solid Object: Car/E-bike (orange)
}


def z_to_rgb(z):
    t = np.clip((z + 0.5) / 12.5, 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4.0 * t - 3.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * t - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * t - 1.0), 0.0, 1.0)
    return np.stack([r, g, b], axis=-1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw-dir", default=os.path.expanduser("~/outdoor_navigation/logs/lio_crop_viz_20261124"))
    ap.add_argument("--out-dir", default=os.path.expanduser("~/outdoor_navigation/tests/foliage_filter/out"))
    ap.add_argument("--frame", default="200s", choices=FRAMES)
    args = ap.parse_args()

    state = {
        "frame_idx": FRAMES.index(args.frame),
        "mode": "v2_full",     # "raw", "v2_dual", "v2_full"
        "color": "channel",    # "channel", "z"
        "show_dropped": False,
    }

    pcd = o3d.geometry.PointCloud()

    def refresh(vis=None):
        fr = FRAMES[state["frame_idx"]]
        raw = np.fromfile(os.path.join(args.raw_dir, f"raw_{fr}.bin"), dtype=RAW_DT)
        xyz = np.stack([raw["x"], raw["y"], raw["z"]], axis=-1).astype(np.float64)
        valid = np.sum(xyz * xyz, axis=1) >= 0.25

        if state["mode"] == "raw":
            pts = xyz[valid]
            cols = z_to_rgb(pts[:, 2])
            title = f"t={fr} | RAW ({len(pts):,} pts)"
        else:
            lbl = np.fromfile(os.path.join(args.out_dir, f"lbl_{fr}_{state['mode']}.bin"), dtype=np.uint8)
            mask = valid if state["show_dropped"] else (valid & (lbl > 0))
            pts = xyz[mask]
            mlbl = lbl[mask]
            if state["color"] == "channel":
                cols = np.zeros((len(pts), 3), dtype=np.float64)
                for k, rgb in CHANNEL_RGB.items():
                    cols[mlbl == k] = rgb
            else:
                cols = z_to_rgb(pts[:, 2])
                if state["show_dropped"]:
                    cols[mlbl == 0] = CHANNEL_RGB[0]
            kept = int((valid & (lbl > 0)).sum())
            title = (f"t={fr} | {state['mode']} | kept={kept:,}/{int(valid.sum()):,} "
                     f"| color={state['color']} | drop_overlay={state['show_dropped']}")

        pcd.points = o3d.utility.Vector3dVector(pts)
        pcd.colors = o3d.utility.Vector3dVector(cols)
        print(title)
        if vis is not None:
            vis.update_geometry(pcd)
            vis.update_renderer()

    refresh()
    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window(window_name="JT128 Multi-Channel Foliage Filter (1:RAW 2:Dual 3:Full C:Ch Z:Height D:Drop N/P:Frame)", width=1440, height=900)
    vis.add_geometry(pcd)
    opt = vis.get_render_option()
    opt.background_color = np.array([0.05, 0.07, 0.10])
    opt.point_size = 2.0

    def bind(key, fn):
        def cb(v):
            fn()
            refresh(v)
            return False
        vis.register_key_callback(ord(key), cb)

    bind("1", lambda: state.update(mode="raw"))
    bind("2", lambda: state.update(mode="v2_dual"))
    bind("3", lambda: state.update(mode="v2_full"))
    bind("C", lambda: state.update(color="channel"))
    bind("Z", lambda: state.update(color="z"))
    bind("D", lambda: state.update(show_dropped=not state["show_dropped"]))
    bind("N", lambda: state.update(frame_idx=(state["frame_idx"] + 1) % len(FRAMES)))
    bind("P", lambda: state.update(frame_idx=(state["frame_idx"] - 1) % len(FRAMES)))

    vis.run()
    vis.destroy_window()


if __name__ == "__main__":
    main()
