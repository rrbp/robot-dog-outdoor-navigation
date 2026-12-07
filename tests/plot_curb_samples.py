"""Plot exported native labels; no semantic model, interpolation or reclassification."""
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from matplotlib.path import Path as PolygonPath
import numpy as np
import pandas as pd
from PIL import Image
import yaml

OUT = Path(__file__).parent / 'output/curb_geometry_720'
NODES = [1546, 2510, 3008]
BOXES = {1546: (385, 640, 250, 335), 2510: (450, 640, 275, 375), 3008: (0, 320, 270, 470)}
COLORS = ['#19bb50', '#ec3434', '#e5b635']
NAMES = ['native ground', 'native obstacle', 'unclassified']
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'savefig.facecolor': 'white'})
points = np.load(OUT / 'roi_voxels.npz')['points']
raw = np.load(OUT / 'roi_prevoxel.npz')['points']
trace = pd.read_csv(OUT / 'trace_points.csv')
clusters = pd.read_csv(OUT / 'trace_clusters.csv')
grid = np.array(Image.open(OUT / 'final_nav_grid.pgm'))
gridmeta = yaml.safe_load((OUT / 'final_nav_grid.yaml').read_text())
origin = np.array(gridmeta['origin'][:2]); resolution = gridmeta['resolution']
legend = [Line2D([], [], marker='o', ls='', color=c, label=n) for c, n in zip(COLORS, NAMES)]

def transform(m):
    result = np.eye(4); result[:3] = np.array(m).reshape(3, 4)
    return result

def project(base, meta):
    c = np.linalg.inv(transform(meta['base_from_camera_3x4']))
    xyz = base @ c[:3, :3].T + c[:3, 3]
    k = np.array(meta['K']).reshape(3, 3)
    uv = xyz[:, :2] / xyz[:, 2, None] * np.diag(k)[:2] + k[:2, 2]
    return uv, xyz

def labels(v):
    flag = v[:, 11].astype(int)
    return np.where(flag & 1, 0, np.where(flag & 2, 1, 2))

summary = []
overview, ax = plt.subplots(3, 3, figsize=(17, 13))
for row, nid in enumerate(NODES):
    meta = json.loads((OUT / f'node_{nid}.json').read_text())
    rgb = np.array(Image.open(OUT / f'node_{nid}_rgb.png'))
    depth = np.fromfile(OUT / f'node_{nid}_depth.f32', dtype='<f4').reshape(meta['height'], meta['width'])
    p = points[(points[:, 0] == nid) & (points[:, 1] == 1)]
    uv, optical = project(p[:, 8:11], meta); lab = labels(p)
    t = trace[(trace.node_id == nid) & (trace.sensor == 1)].set_index('point_index').loc[p[:, 2].astype(int)]
    x0, x1, y0, y1 = BOXES[nid]
    roi = (uv[:, 0] >= x0) & (uv[:, 0] < x1) & (uv[:, 1] >= y0) & (uv[:, 1] < y1)
    ax[row, 0].imshow(rgb); ax[row, 0].set_title(f'Node {nid}: stored RGB')
    ax[row, 0].add_patch(Rectangle((x0, y0), x1-x0, y1-y0, fill=False, ec='#00a6ff', lw=2))
    cm = plt.get_cmap('turbo').copy(); cm.set_bad('#171c27')
    ax[row, 1].imshow(np.ma.masked_less_equal(depth, 0), vmin=0, vmax=15, cmap=cm)
    ax[row, 1].set_title('Stored registered depth (0-15m)\nDark = no depth')
    ax[row, 2].imshow(rgb, alpha=.4)
    for k, color in enumerate(COLORS):
        s = lab == k
        ax[row, 2].scatter(uv[s, 0], uv[s, 1], s=1.4, c=color, linewidths=0)
    ax[row, 2].set_title('Native RGB-D labels (full view)\n45deg / stride2 / local 5cm')
    for a in ax[row]:
        a.set_xlim(0, 640); a.set_ylim(480, 0); a.set_xticks([]); a.set_yticks([])

    fig, axes = plt.subplots(2, 3, figsize=(18, 9))
    axes[0, 0].imshow(rgb); axes[0, 0].set_title('Curb ROI: original RGB')
    axes[0, 1].imshow(rgb, alpha=.35); axes[0, 1].set_title('Same ROI: native final labels')
    for k, color in enumerate(COLORS):
        s = roi & (lab == k)
        axes[0, 1].scatter(uv[s, 0], uv[s, 1], s=7, c=color, linewidths=0)
    axes[0, 2].imshow(rgb, alpha=.3)
    flat = t.flat_candidate.to_numpy() == 1
    axes[0, 2].scatter(uv[roi & ~flat, 0], uv[roi & ~flat, 1], s=6, c='#ed3c40', linewidths=0, label='normal fails 45deg')
    axes[0, 2].scatter(uv[roi & flat, 0], uv[roi & flat, 1], s=6, c='#26aacb', linewidths=0, label='normal passes 45deg')
    axes[0, 2].set_title('Native normal check (before clustering)'); axes[0, 2].legend(fontsize=8)
    for a in axes[0]:
        a.set_xlim(x0, x1); a.set_ylim(y1, y0); a.set_xlabel('pixel u'); a.set_ylabel('pixel v')

    # Plot ROI points in camera forward distance versus gravity-leveled height.
    for k, color in enumerate(COLORS):
        s = roi & (lab == k)
        axes[1, 0].scatter(optical[s, 2], t.leveled_z.to_numpy()[s], s=8, c=color, linewidths=0)
    axes[1, 0].set_xlabel('Optical forward distance (m)'); axes[1, 0].set_ylabel('Gravity-leveled height relative to base (m)')
    axes[1, 0].set_title('ROI 3D heights: not a fitted ground plane'); axes[1, 0].grid(alpha=.2)
    mp = transform(meta['map_from_base_3x4'])
    xyzmap = p[:, 8:11] @ mp[:3, :3].T + mp[:3, 3]
    roi_xy = xyzmap[roi, :2]
    bounds = [roi_xy[:, 0].min()-.5, roi_xy[:, 0].max()+.5, roi_xy[:, 1].min()-.5, roi_xy[:, 1].max()+.5]
    extent = [origin[0], origin[0]+resolution*grid.shape[1], origin[1], origin[1]+resolution*grid.shape[0]]
    for a in axes[1, 1:]:
        a.imshow(grid, cmap='gray', vmin=0, vmax=254, extent=extent, interpolation='nearest')
        a.set_xlim(bounds[:2]); a.set_ylim(bounds[2:]); a.set_aspect('equal'); a.set_xlabel('Map X (m)'); a.set_ylabel('Map Y (m)')
    axes[1, 1].scatter(xyzmap[roi, 0], xyzmap[roi, 1], facecolors='none', edgecolors='#00a6ff', s=7, linewidths=.4)
    axes[1, 1].set_title('Saved final 0.30m grid\nBlue: projected RGB ROI footprint')
    for k, color in enumerate(COLORS):
        s = roi & (lab == k)
        axes[1, 2].scatter(xyzmap[s, 0], xyzmap[s, 1], s=7, c=color, linewidths=0)
    axes[1, 2].set_title('Same grid + this frame native labels\nGrid contains all frames and both sensors')
    fig.suptitle(f'Node {nid}: native geometry diagnosis; raw odometry levels classification, optimized pose places results', fontsize=13)
    fig.legend(handles=legend, loc='lower center', ncol=3)
    fig.tight_layout(rect=[0, .035, 1, .95], h_pad=2.6); fig.savefig(OUT / f'curb_{nid}.png', dpi=150); plt.close(fig)
    cells = np.floor((xyzmap[:, :2]-origin)/resolution).astype(int)
    raster = grid[grid.shape[0]-1-cells[:, 1], cells[:, 0]]
    cc = clusters[(clusters.node_id == nid) & (clusters.sensor == 1)]
    summary.append({'node': nid, 'roi_pixel_xyxy': [x0, x1, y0, y1],
                    'roi_counts': {NAMES[k]: int((roi & (lab == k)).sum()) for k in range(3)},
                    'roi_normal_passes': int((roi & flat).sum()),
                    'roi_obstacle_points_projecting_into_final_free_cells': int((roi & (lab == 1) & (raster == 254)).sum()),
                    'roi_ignored_points_in_nonground_components_lt10': int((roi & (lab == 2) & (t.nonground_component_size_min1.to_numpy() < 10)).sum()),
                    'reference_flat_cluster': cc[cc.is_reference == 1].to_dict('records')})
    if nid == 2510:
        polygons = {'upper_surface': [(510,298),(632,308),(632,326),(510,315)],
                    'curb_face': [(510,325),(632,339),(632,354),(510,338)],
                    'lower_road': [(510,350),(632,370),(632,390),(510,370)]}
        masks = {name: PolygonPath(poly).contains_points(uv) for name, poly in polygons.items()}
        detail = {}
        for name, s in masks.items():
            detail[name] = {'manual_pixel_polygon': polygons[name], 'points': int(s.sum()),
                            'ground': int((s & (lab == 0)).sum()), 'obstacle': int((s & (lab == 1)).sum()),
                            'median_level_z_m': float(np.median(t.leveled_z.to_numpy()[s])),
                            'flat_cluster_ids': t.loc[s, 'flat_cluster'].unique().tolist(),
                            'projected_final_free_points': int((s & (raster == 254)).sum()),
                            'projected_grid_cells_col_row': np.unique(cells[s], axis=0).tolist()}
        detail['upper_minus_road_median_m'] = detail['upper_surface']['median_level_z_m'] - detail['lower_road']['median_level_z_m']
        detail['height_interpretation'] = 'Difference of nearby patch medians, not an independently calibrated curb height; patches differ in position/slope.'
        detail['face_cell_support_in_this_frame'] = []
        for col, cellrow in np.unique(cells[masks['curb_face']], axis=0):
            s = (cells[:,0] == col) & (cells[:,1] == cellrow)
            detail['face_cell_support_in_this_frame'].append({'col': int(col), 'row': int(cellrow),
                'rgbd_ground_points': int((s & (lab == 0)).sum()), 'rgbd_obstacle_points': int((s & (lab == 1)).sum()),
                'final_pgm_value': int(grid[grid.shape[0]-1-cellrow, col])})
        (OUT / 'curb_face_evidence.json').write_text(json.dumps(detail, indent=2))

        focus, fa = plt.subplots(2, 2, figsize=(13, 9))
        fa[0,0].imshow(rgb)
        for name, poly in polygons.items():
            polygon = np.array(poly + [poly[0]])
            fa[0,0].plot(polygon[:,0], polygon[:,1], color='#00a6ff', lw=1.2)
        fa[0,0].set_title('A. Three manually selected patches (not model labels)')
        fa[0,1].imshow(rgb, alpha=.3)
        for k, color in enumerate(COLORS):
            s = lab == k
            fa[0,1].scatter(uv[s,0], uv[s,1], s=10, c=color, linewidths=0)
        fa[0,1].set_title('B. Native classification: face 27 obstacle / 1 ground')
        for a in fa[0]:
            a.set_xlim(495,640); a.set_ylim(395,290); a.set_xlabel('Pixel u'); a.set_ylabel('Pixel v')
        stripe = (uv[:,0] > 550) & (uv[:,0] < 570) & (uv[:,1] > 300) & (uv[:,1] < 380)
        for k, color in enumerate(COLORS):
            s = stripe & (lab == k)
            fa[1,0].scatter(optical[s,2], t.leveled_z.to_numpy()[s], c=color, s=30, linewidths=0)
        fa[1,0].set_title('C. Narrow 20-pixel stripe across the step\nTwo level patches remain native ground')
        fa[1,0].set_xlabel('Camera forward distance (m)'); fa[1,0].set_ylabel('Gravity-leveled Z relative to base (m)'); fa[1,0].grid(alpha=.2)
        fa[1,1].imshow(grid, cmap='gray', vmin=0, vmax=254, extent=extent, interpolation='nearest')
        facecells = np.unique(cells[masks['curb_face']], axis=0)
        for col, cellrow in facecells:
            corner = origin + resolution*np.array([col,cellrow])
            fa[1,1].add_patch(Rectangle(corner,resolution,resolution,fill=False,edgecolor='#00a6ff',lw=2))
        for k, color in enumerate(COLORS):
            s = (lab == k)
            fa[1,1].scatter(xyzmap[s,0], xyzmap[s,1], c=color, s=9, linewidths=0)
        lo = origin+resolution*facecells.min(axis=0)-.3
        hi = origin+resolution*(facecells.max(axis=0)+1)+.3
        fa[1,1].set_xlim(lo[0],hi[0]); fa[1,1].set_ylim(lo[1],hi[1]);fa[1,1].set_aspect('equal')
        fa[1,1].set_xlabel('Map X (m)'); fa[1,1].set_ylabel('Map Y (m)')
        fa[1,1].set_title('D. All 3 face cells are Free in the saved map\nGround and obstacle evidence share these 0.30m cells')
        focus.suptitle('Observed failure is not just missing obstacle detection: node 2510, ~330s',fontsize=13)
        focus.legend(handles=legend,loc='lower center',ncol=3)
        focus.tight_layout(rect=[0,.035,1,.95],h_pad=2)
        focus.savefig(OUT / 'curb_evidence.png',dpi=160);plt.close(focus)
overview.suptitle('Latest 720s recording: three road / sidewalk / raised-edge observations\nGeometry unchanged; no semantic model or global-map regeneration', fontsize=15)
overview.legend(handles=legend, loc='lower center', ncol=3); overview.tight_layout(rect=[0,.03,1,.95])
overview.savefig(OUT / 'rgb_depth_labels.png', dpi=150); plt.close(overview)
(OUT / 'visual_analysis.json').write_text(json.dumps(summary, indent=2))
original = pd.read_csv(OUT.parent / 'raw_720_20261113/lio_rtab_crop8_online/node_nav.csv').set_index('id')
repeated = pd.read_csv(OUT / 'node_counts.csv').groupby('node_id')[['ground_points','obstacle_points']].sum()
comparison = {'nodes': NODES,
              'repeated_native_counts': repeated.to_dict('index'),
              'original_online_counts': original.loc[NODES, ['ground_points','obstacle_points']].to_dict('index'),
              'all_six_counts_match': bool((repeated == original.loc[repeated.index, repeated.columns]).to_numpy().all())}
(OUT / 'online_count_comparison.json').write_text(json.dumps(comparison, indent=2))
print(json.dumps(summary, indent=2))
