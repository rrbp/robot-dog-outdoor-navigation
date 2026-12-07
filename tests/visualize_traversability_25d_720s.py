import json, math, sqlite3, zlib
from pathlib import Path
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import sys
sys.path.insert(0, '/home/zhaolab/outdoor_navigation/application')
from outdoor_navigation.traversability_25d_core import Traversability25DGrid

BASE = Path('/home/zhaolab/outdoor_navigation/tests/output/raw_720_20261113/lio_rtab_crop8_online')
RAW_DS = Path('/home/zhaolab/Data/benchmark_data/20261113_104031_698724_outdoor_walk')
OUT = Path('/tmp/vis_25d_720s_v3')
OUT.mkdir(parents=True, exist_ok=True)

TARGETS = [
    (187,  'fence_curb_pedestrians'),
    (1122, 'moving_scooter_parked_cars'),
    (1309, 'right_curb_hedge_road'),
    (2244, 'right_raised_sidewalk_tiles'),
    (2992, 'ebikes_curbs_parked_cars'),
    (3179, 'pedestrian_curbs_cars'),
]
WINDOW_NODES = 45


def load_poses(path):
    poses = {}
    for line in path.read_text().splitlines():
        if not line or line.startswith('#'):
            continue
        p = line.split()
        nid = int(p[0])
        stamp = float(p[1])
        vals = [float(x) for x in p[3:15]]
        R = np.array([[vals[0], vals[1], vals[2]],
                      [vals[4], vals[5], vals[6]],
                      [vals[8], vals[9], vals[10]]], dtype=np.float64)
        t = np.array([vals[3], vals[7], vals[11]], dtype=np.float64)
        poses[nid] = (stamp, R, t)
    return poses


def load_extrinsics(path):
    tr_list = yaml.safe_load(path.read_text())['transforms']
    cam = next(t for t in tr_list if t['child'] == 'camera_color_optical_frame')
    lid = next(t for t in tr_list if t['child'] == 'lidar')
    return (Rotation.from_quat(cam['quaternion']).as_matrix(),
            np.array(cam['translation'], dtype=np.float64),
            np.array(lid['translation'], dtype=np.float64))


def load_static_grid(base_dir):
    meta = yaml.safe_load((base_dir / 'nav_grid.yaml').read_text())
    pgm = cv2.imread(str(base_dir / meta['image']), cv2.IMREAD_UNCHANGED)
    return pgm, float(meta['resolution']), meta['origin']


def ego_sample_grid(grid, now_ns, rx, ry, ryaw, size_m=10.0, res=0.05):
    n = int(round(size_m / res))
    xs = (size_m / 2.0) - (np.arange(n) + 0.5) * res
    ys = (size_m / 2.0) - (np.arange(n) + 0.5) * res
    ex, ey = np.meshgrid(xs, ys, indexing='ij')
    c, s = math.cos(ryaw), math.sin(ryaw)
    wx = rx + c * ex - s * ey
    wy = ry + s * ex + c * ey

    ox = grid.origin_ix * grid.resolution
    oy = grid.origin_iy * grid.resolution
    gcells = grid.ground_z.shape[0]
    gx = np.floor((wx - ox) / grid.resolution).astype(np.int32)
    gy = np.floor((wy - oy) / grid.resolution).astype(np.int32)
    inb = (gx >= 0) & (gx < gcells) & (gy >= 0) & (gy < gcells)
    gx_c = np.clip(gx, 0, gcells - 1)
    gy_c = np.clip(gy, 0, gcells - 1)

    valid_g, steps_m, dyn_m, free_m = grid._compute_masks(now_ns)
    elev = np.full((n, n), np.nan, dtype=np.float32)
    valid_s = inb & valid_g[gx_c, gy_c]
    elev[valid_s] = (grid.ground_z[gx_c, gy_c] - grid.z_ref)[valid_s]

    cls_img = np.full((n, n, 3), 45, dtype=np.uint8)
    cls_img[inb & valid_g[gx_c, gy_c]] = (110, 115, 120)
    cls_img[inb & free_m[gx_c, gy_c]] = (60, 200, 90)
    cls_img[inb & dyn_m[gx_c, gy_c]] = (245, 155, 35)
    cls_img[inb & steps_m[gx_c, gy_c]] = (230, 45, 45)
    return elev, cls_img, wx, wy, inb & free_m[gx_c, gy_c], inb & steps_m[gx_c, gy_c], inb & dyn_m[gx_c, gy_c]


def sample_static_ego(pgm, s_res, s_orig, wx, wy, free_mask, step_mask, dyn_mask):
    h, w = pgm.shape
    mx = np.floor((wx - s_orig[0]) / s_res).astype(np.int32)
    my = np.floor((wy - s_orig[1]) / s_res).astype(np.int32)
    inb = (mx >= 0) & (mx < w) & (my >= 0) & (my < h)
    row = np.clip(h - 1 - my, 0, h - 1)
    col = np.clip(mx, 0, w - 1)
    pix = np.where(inb, pgm[row, col], 205)
    s_free = pix >= 250
    s_occ = pix <= 50
    img = np.full((*wx.shape, 3), 25, dtype=np.uint8)
    img[s_free] = (205, 205, 205)
    img[s_occ] = (85, 85, 95)
    unlocked = s_occ & free_mask
    img[unlocked] = (40, 210, 235)
    img[dyn_mask] = (245, 155, 35)
    img[step_mask] = (230, 45, 45)
    return img, int(unlocked.sum()), int((~s_free & ~s_occ & free_mask).sum())


def draw_robot_overlay(ax):
    rect = Rectangle((-0.22, -0.46), 0.44, 0.71, fill=False, edgecolor='white', linewidth=1.8, zorder=5)
    pad = Rectangle((-0.26, -0.50), 0.52, 0.79, fill=False, edgecolor='white', linewidth=0.9, linestyle=':', zorder=5)
    ax.add_patch(rect)
    ax.add_patch(pad)
    ax.arrow(0.0, 0.0, 0.0, 0.45, head_width=0.14, head_length=0.14, fc='yellow', ec='yellow', zorder=6)
    fov_r = 4.2
    ang = math.radians(41.0)
    ax.plot([0, fov_r * math.sin(ang)], [0.10, 0.10 + fov_r * math.cos(ang)], 'c--', lw=0.9, alpha=0.8)
    ax.plot([0, -fov_r * math.sin(ang)], [0.10, 0.10 + fov_r * math.cos(ang)], 'c--', lw=0.9, alpha=0.8)
    ax.set_xlabel('Left (+Y)  <---  m  --->  Right (-Y)', fontsize=8)
    ax.set_ylabel('Forward (+X, m)', fontsize=8)


def main():
    poses = load_poses(BASE / 'localization/optimized_poses.txt')
    R_bc, t_bc, t_bl = load_extrinsics(BASE / 'localization/extrinsics.yaml')
    cam_cal = json.loads((RAW_DS / 'calibration/camera.json').read_text())['rgb']['intrinsic']
    fx, fy, cx, cy = cam_cal['fx'], cam_cal['fy'], cam_cal['cx'], cam_cal['cy']
    pgm, s_res, s_orig = load_static_grid(BASE)

    conn = sqlite3.connect(f'file:{BASE}/localization/rtabmap.db?mode=ro', uri=True)
    all_ids = [r[0] for r in conn.execute('SELECT id FROM Node ORDER BY id').fetchall()]
    t0 = poses[all_ids[0]][0]
    v_grid, u_grid = np.mgrid[0:480:2, 0:640:2]

    for target_id, tag in TARGETS:
        idx = all_ids.index(target_id)
        win_ids = all_ids[max(0, idx - WINDOW_NODES + 1): idx + 1]
        grid = Traversability25DGrid()
        rgb_target = None
        last_pose = None
        last_ns = 0
        for nid in win_ids:
            if nid not in poses:
                continue
            stamp_s, R_wb, t_wb = poses[nid]
            now_ns = int(round(stamp_s * 1e9))
            fwd = R_wb @ np.array([1.0, 0.0, 0.0])
            yaw = math.atan2(fwd[1], fwd[0])
            lidar_origin_w = R_wb @ t_bl + t_wb

            row = conn.execute('SELECT image, depth, scan FROM Data WHERE id=?', (nid,)).fetchone()
            if row is None:
                continue
            img_b, dep_b, scan_b = row
            if nid == target_id:
                rgb_target = cv2.cvtColor(cv2.imdecode(np.frombuffer(img_b, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
                last_pose = (t_wb[0], t_wb[1], yaw)
                last_ns = now_ns

            if scan_b:
                pts_b = np.frombuffer(zlib.decompress(scan_b), np.float32).reshape(-1, 4)[:, :3]
                pts_w = pts_b.astype(np.float64) @ R_wb.T + t_wb
                grid.update('lidar', pts_w, (t_wb[0], t_wb[1]), yaw, float(lidar_origin_w[2]), now_ns)

            if dep_b:
                dep_raw = cv2.imdecode(np.frombuffer(dep_b, np.uint8), cv2.IMREAD_UNCHANGED)
                d = np.ascontiguousarray(dep_raw).view(np.float32).reshape(dep_raw.shape[:2])
                z = d[::2, ::2]
                valid = np.isfinite(z) & (z > 0.25) & (z < 4.8)
                if np.any(valid):
                    zv, uv, vv = z[valid], u_grid[valid], v_grid[valid]
                    pts_c = np.column_stack(((uv - cx) * zv / fx, (vv - cy) * zv / fy, zv))
                    pts_b = pts_c @ R_bc.T + t_bc
                    pts_w = pts_b @ R_wb.T + t_wb
                    grid.update('rgbd', pts_w, (t_wb[0], t_wb[1]), yaw, float(lidar_origin_w[2]), now_ns)

        rx, ry, ryaw = last_pose
        diag = grid.diagnostics(last_ns)
        elev, cls_img, wx, wy, free_m, pers_m, dyn_m = ego_sample_grid(grid, last_ns, rx, ry, ryaw)
        static_img, unlocked_cnt, unk_overlap = sample_static_ego(pgm, s_res, s_orig, wx, wy, free_m, pers_m, dyn_m)

        fig, axes = plt.subplots(2, 2, figsize=(13, 10.5), dpi=120)
        t_rel = poses[target_id][0] - t0
        fig.suptitle(
            f'720s v3 Scene id={target_id} (t={t_rel:.1f}s) [{tag}] | slope<=22deg jump>=10cm vert>=12cm | '
            f'free={diag["confirmed_free_cells"]}, persistent={diag["persistent_obstacle_cells"]}, '
            f'dynamic={diag["dynamic_obstacle_cells"]}, unlocked={unlocked_cnt}',
            fontsize=10.5, fontweight='bold')

        axes[0, 0].imshow(rgb_target)
        axes[0, 0].set_title('1. Front RGB View (Real Camera)', fontsize=10)
        axes[0, 0].axis('off')

        im_e = axes[0, 1].imshow(elev, extent=[5, -5, -5, 5], cmap='coolwarm', vmin=-0.25, vmax=0.25, interpolation='nearest')
        axes[0, 1].set_facecolor('#222222')
        draw_robot_overlay(axes[0, 1])
        axes[0, 1].set_title(f'2. 2.5D Fused Relative Elevation (rgbd<=4.2m, z_disp={grid.z_ref:.2f}m)', fontsize=10)
        plt.colorbar(im_e, ax=axes[0, 1], fraction=0.046, pad=0.04, label='m')

        axes[1, 0].imshow(cls_img, extent=[5, -5, -5, 5], interpolation='nearest')
        draw_robot_overlay(axes[1, 0])
        axes[1, 0].set_title('3. Traversability25DGrid v3 (Zero-z_ref Slope/Jump + ever_free)', fontsize=10)
        axes[1, 0].legend(handles=[
            Patch(facecolor='#3cc85a', label='Confirmed Free (slope<=22°, jump<10cm)'),
            Patch(facecolor='#e62d2d', label='Persistent Obs (steep/jump/never-free, 12s)'),
            Patch(facecolor='#f59b23', label='Dynamic Obs (was free, 0.45s)'),
            Patch(facecolor='#6e7378', label='Ground (unconfirmed)'),
            Patch(facecolor='#2d2d2d', label='No Ground / Void'),
        ], loc='lower right', fontsize=7.5, framealpha=0.85)

        axes[1, 1].imshow(static_img, extent=[5, -5, -5, 5], interpolation='nearest')
        draw_robot_overlay(axes[1, 1])
        axes[1, 1].set_title(f'4. 0.3m Static Map + Live Unlock (unlocked={unlocked_cnt} cells)', fontsize=10)
        axes[1, 1].legend(handles=[
            Patch(facecolor='#cdcdcd', label='Static Free'),
            Patch(facecolor='#55555f', label='Static Occupied'),
            Patch(facecolor='#191919', label='Static Unknown (LOCKED)'),
            Patch(facecolor='#28d2eb', label='Static Occ UNLOCKED'),
            Patch(facecolor='#e62d2d', label='Persistent Obs'),
            Patch(facecolor='#f59b23', label='Dynamic Obs'),
        ], loc='lower right', fontsize=7.5, framealpha=0.85)

        plt.tight_layout(rect=[0, 0, 1, 0.96])
        out_file = OUT / f'scene_v3_{target_id}_{tag}.png'
        fig.savefig(out_file)
        plt.close(fig)
        print(f'Rendered {out_file.name}: free={diag["confirmed_free_cells"]} persistent={diag["persistent_obstacle_cells"]} dyn={diag["dynamic_obstacle_cells"]} unlocked={unlocked_cnt}', flush=True)
    print('DONE_ALL_6')


if __name__ == '__main__':
    main()
