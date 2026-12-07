"""Plot two saved B observations; consume native labels without reclassification."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.colors import LogNorm
import numpy as np
import pandas as pd
from PIL import Image
import yaml

ROOT = Path(__file__).parent / 'output/depth_stride_samples'
STRIDES = [1, 2, 4]
NODES = [1654, 3633]
REGIONS = {1654: [-45, -36, -104, -99], 3633: [-5, 5, -5, 5]}
ZOOMS = {1654: [210, 455, 275, 335], 3633: [150, 370, 260, 325]}
COLORS = ['#18bd62', '#ed4c43', '#e9b72f']
NAMES = ['ground', 'obstacle', 'ignored']
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'savefig.facecolor': 'white'})


def project(points, meta):
    """Map points -> saved candidate optical frame -> pixel centres."""
    mb, bc = np.eye(4), np.eye(4)
    mb[:3] = np.array(meta['map_from_base_3x4']).reshape(3, 4)
    bc[:3] = np.array(meta['base_from_camera_3x4']).reshape(3, 4)
    cm = np.linalg.inv(mb @ bc)
    camera = points @ cm[:3, :3].T + cm[:3, 3]
    k = np.array(meta['K']).reshape(3, 3)
    return camera[:, :2] / camera[:, 2, None] * np.diag(k)[:2] + k[:2, 2]


# Retain full-frame counts separately from ROI-only points and native trace.
voxels, traces, counts, components = {}, {}, {}, {}
summary = {'source_bundle': 'B', 'nodes': [], 'notes': [
    'Two historical B observations and fixed B optimized poses, not generation C samples.',
    'Only depth decimation changes. Native 45deg/5cm/radius10cm/min10/normalK20/height0/range20m.',
    'Classification is full-view; stored point overlays and spatial statistics cover only fixed ROIs.',
    'Ground is a native geometric label, not semantic truth or a measured error rate.',
    '30cm coverage uses floor(map_xy/0.3), one fixed analysis lattice, not the exported map lattice.',
    'Each covered cell is at most one single-frame support; not an 8-support Free decision.',
    'min1 components are extra native diagnostics only; classification still uses min10.',
    'Component IDs and voxel point_index are independent across strides; no point pairing.',
    'Native timing includes trace instrumentation and is not real-time performance.',
    'Candidate camera optical extrinsics remain physically unaccepted; no depth filling or smoothing.']}
for stride in STRIDES:
    folder = ROOT / f'stride_{stride}'
    voxels[stride] = np.load(folder / 'roi_voxels.npz')['points']
    traces[stride] = pd.read_csv(folder / 'trace_points.csv.gz')
    counts[stride] = pd.read_csv(folder / 'node_counts.csv')
    components[stride] = pd.read_csv(folder / 'trace_components.csv.gz')

legend = [Line2D([], [], marker='o', color=c, linestyle='', label=n) for c, n in zip(COLORS, NAMES)]
fig, axes = plt.subplots(2, 5, figsize=(22, 10))
zoomfig, zoomaxes = plt.subplots(2, 3, figsize=(16, 6.5))
cmap = plt.get_cmap('turbo').copy(); cmap.set_bad('#18202b')
for row, node in enumerate(NODES):
    photo = ROOT / 'photos_raw'
    meta = json.loads((photo / f'node_{node}.json').read_text())
    rgb = np.asarray(Image.open(photo / f'node_{node}_rgb.png'))
    depth = np.fromfile(photo / f'node_{node}_depth.f32', dtype='<f4').reshape(meta['height'], meta['width'])
    axes[row, 0].imshow(rgb); axes[row, 0].set_title(f'B node {node}: original RGB')
    axes[row, 1].imshow(np.ma.masked_where(~np.isfinite(depth) | (depth <= 0), depth), cmap=cmap, vmin=0, vmax=20)
    axes[row, 1].set_title('Unchanged raw depth, Z 0-20m\nDark = missing depth')
    record = {'node_id': node, 'roi_bounds_xxyy_m': REGIONS[node], 'strides': {}}
    spatial, sa = plt.subplots(2, 3, figsize=(16, 10))
    for col, stride in enumerate(STRIDES):
        p = voxels[stride]; p = p[(p[:, 0] == node) & (p[:, 1] == 1)]
        flags = p[:, 11].astype(int)
        labels = np.where(flags & 1, 0, np.where(flags & 2, 1, 2))
        uv = project(p[:, 5:8], meta)
        t = traces[stride]; t = t[(t.node_id == node) & (t.sensor == 1)]
        full = counts[stride][counts[stride].node_id == node]
        full_records = full.to_dict('records')
        roi = {}
        for sensor, name in [(0, 'lidar'), (1, 'rgbd')]:
            v = voxels[stride]; v = v[(v[:, 0] == node) & (v[:, 1] == sensor)]
            f = v[:, 11].astype(int)
            g = (f & 1) != 0; o = (f & 2) != 0
            tt = traces[stride]; tt = tt[(tt.node_id == node) & (tt.sensor == sensor)]
            ground_cells = np.unique(np.floor(v[g, 5:7] / .3).astype(int), axis=0)
            cc = components[stride]; cc = cc[(cc.node_id == node) & (cc.sensor == sensor)]
            roi[name] = {'input_voxels': len(v), 'ground': int(g.sum()), 'obstacle': int(o.sum()),
                'ignored': int((~g & ~o).sum()), 'ground_30cm_cells_single_frame': len(ground_cells),
                'flat_candidate_points': int(tt.flat_candidate.sum()),
                'flat_candidate_points_in_native_components_lt10': int(((tt.flat_component_size_min1 > 0) & (tt.flat_component_size_min1 < 10)).sum()),
                'native_flat_obstacle_points': int(tt.flat_obstacle.sum()),
                'full_frame_flat_components': len(cc), 'full_frame_flat_components_lt10': int((cc.points < 10).sum()),
                'largest_full_frame_flat_component': int(cc.points.max())}
        record['strides'][str(stride)] = {'full_frame_sensor_counts': full_records, 'roi': roi}
        for axis, detail in [(axes[row, col+2], False), (zoomaxes[row, col], True)]:
            axis.imshow(rgb, alpha=.36)
            for k, color in enumerate(COLORS):
                chosen = labels == k
                axis.scatter(uv[chosen, 0], uv[chosen, 1], c=color, s=5 if detail else 1.5, linewidths=0, alpha=.85)
            axis.set_title(f'Stride {stride} | ROI labels only\nG/O/I {roi["rgbd"]["ground"]:,}/{roi["rgbd"]["obstacle"]:,}/{roi["rgbd"]["ignored"]:,}')
            if detail:
                z = ZOOMS[node]; axis.set_xlim(z[:2]); axis.set_ylim(z[3], z[2])
                axis.set_xlabel('RGB pixel u'); axis.set_ylabel(f'B {node}: pixel v')
        for k, color in enumerate(COLORS):
            chosen = labels == k
            sa[0, col].scatter(p[chosen, 5], p[chosen, 6], c=color, s=4, linewidths=0)
        sa[0, col].set_title(f'Stride {stride}: native labels\n{roi["rgbd"]["ground_30cm_cells_single_frame"]} ground-covered 30cm cells')
        sa[1, col].scatter(t.map_x, t.map_y, c='#d7dce1', s=4, linewidths=0)
        flat = t.flat_candidate == 1
        im = sa[1, col].scatter(t.loc[flat, 'map_x'], t.loc[flat, 'map_y'],
            c=t.loc[flat, 'flat_component_size_min1'], cmap='viridis', norm=LogNorm(1, 10000), s=5, linewidths=0)
        small = flat & (t.flat_component_size_min1 < 10)
        sa[1, col].scatter(t.loc[small, 'map_x'], t.loc[small, 'map_y'], facecolors='none', edgecolors='#cf29b8', s=22, linewidths=.7)
        sa[1, col].set_title(f'Native flat-component sizes (min1 diagnostic)\n{small.sum()} ROI flat points in components <10')
        bounds = REGIONS[node]
        for axis in sa[:, col]:
            axis.set_xlim(bounds[:2]); axis.set_ylim(bounds[2:]); axis.set_aspect('equal')
            axis.set_xlabel('Map X (m)'); axis.set_ylabel('Map Y (m)'); axis.grid(alpha=.15)
    summary['nodes'].append(record)
    spatial.suptitle(f'B node {node}: RGB-D only, fixed world ROI; classification used the complete frame\nLower panels: extra native min1 diagnostics; magenta rings = components below unchanged min10 gate', fontsize=13)
    spatial.legend(handles=legend, loc='lower center', bbox_to_anchor=(.48, .025), ncol=3, frameon=False)
    spatial.tight_layout(rect=[.02, .09, .91, .90], h_pad=2.5)
    cax = spatial.add_axes([.94, .15, .012, .25]); spatial.colorbar(im, cax=cax, label='Flat-component size (points)')
    spatial.savefig(ROOT / f'roi_connectivity_{node}.png', dpi=160, bbox_inches='tight', pad_inches=.35); plt.close(spatial)
for axis in axes.flat:
    axis.set_xlim(0, meta['width']-1); axis.set_ylim(meta['height']-1, 0); axis.set_xticks([]); axis.set_yticks([])
fig.suptitle('Same saved B RGB-D observations: only depth sampling stride changes\nGreen/red/yellow overlay = native labels within fixed world ROI, not full-image segmentation', fontsize=15)
fig.legend(handles=legend, loc='lower center', ncol=3, frameon=False)
fig.tight_layout(rect=[0, .045, 1, .92], h_pad=3.0); fig.savefig(ROOT / 'rgb_depth_native_comparison.png', dpi=160); plt.close(fig)
zoomfig.suptitle('Image detail: native RGB-D ROI labels; original RGB unchanged\nDifferent strides have different voxel centres; no point-to-point label transitions implied', fontsize=13)
zoomfig.legend(handles=legend, loc='lower center', ncol=3, frameon=False)
zoomfig.tight_layout(rect=[0, .055, 1, .90]); zoomfig.savefig(ROOT / 'image_detail_comparison.png', dpi=160); plt.close(zoomfig)
(ROOT / 'analysis_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
print(ROOT)
# Compare aggregate geometry only: RGB-D voxel identities are not paired across strides.
for node in summary['nodes']:
    runs = node['strides']
    comparison = {}
    for other in ['1', '4']:
        two = runs['2']['roi']['rgbd']; ref = runs[other]['roi']['rgbd']
        comparison[f'stride2_vs{other}'] = {key+'_delta': two[key]-ref[key] for key in [
            'input_voxels', 'ground', 'obstacle', 'ignored', 'ground_30cm_cells_single_frame',
            'flat_candidate_points_in_native_components_lt10', 'native_flat_obstacle_points']}
        full2 = [r for r in runs['2']['full_frame_sensor_counts'] if r['sensor'] == 1][0]
        fullref = [r for r in runs[other]['full_frame_sensor_counts'] if r['sensor'] == 1][0]
        comparison[f'stride2_vs{other}']['full_rgbd_prevoxel_ratio'] = full2['prevoxel_points']/fullref['prevoxel_points']
        comparison[f'stride2_vs{other}']['full_rgbd_voxel_ratio'] = full2['input_points']/fullref['input_points']
    node['aggregate_comparisons'] = comparison
    lidar = [voxels[s][(voxels[s][:, 0] == node['node_id']) & (voxels[s][:, 1] == 0)] for s in STRIDES]
    node['lidar_roi_coordinates_flags_exactly_equal_all_strides'] = all(np.array_equal(lidar[0], x) for x in lidar[1:])
(ROOT / 'analysis_summary.json').write_text(json.dumps(summary, indent=2)+'\n')

# Regenerate fixed legacy target diagnostics from the saved native outputs.
target = {'target_cells_on_legacy_diagnostic_lattice': [], 'diagnostic_lattices': {},
    'scope': 'Fixed old diagnostic col/row, not current B/C global grid cell IDs. RGB-D only, a single frame contributes at most one support; not a Free/Occupied decision.'}
for stride in STRIDES:
    config = yaml.safe_load((ROOT / f'stride_{stride}/diagnostic_config.yaml').read_text())
    target['diagnostic_lattices'][str(stride)] = {key: config[key] for key in ['origin', 'resolution', 'width']}
    for node, col, row in [(1654, 115, 93), (3633, 244, 435)]:
        p = voxels[stride]
        p = p[(p[:, 0] == node) & (p[:, 1] == 1) & (p[:, 3] == col) & (p[:, 4] == row)]
        flags = p[:, 11].astype(int)
        t = traces[stride]
        t = t[(t.node_id == node) & (t.sensor == 1) & (t.col == col) & (t.row == row)]
        target['target_cells_on_legacy_diagnostic_lattice'].append({'node': node, 'stride': stride,
            'diagnostic_col_row': [col, row], 'voxels': len(p), 'ground': int(((flags & 1) != 0).sum()),
            'obstacle': int(((flags & 2) != 0).sum()), 'ignored': int(((flags & 3) == 0).sum()),
            'normal_pass': int(t.flat_candidate.sum()),
            'min1_component_sizes': sorted(t.loc[t.flat_candidate == 1, 'flat_component_size_min1'].unique().astype(int).tolist())})
(ROOT / 'target_cell_summary.json').write_text(json.dumps(target, indent=2)+'\n')
summary['legacy_target_cell_diagnostic'] = target
summary['notes'].append('Legacy target-cell ground points provide one frame support only; counts do not decide Free or Occupied.')
(ROOT / 'analysis_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
