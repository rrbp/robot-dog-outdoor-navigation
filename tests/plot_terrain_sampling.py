"""Compare saved native height support on common axes; do not infer free space."""
from pathlib import Path
import hashlib
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, LogNorm
import numpy as np
import yaml


ROOT = Path(__file__).parent.parent
OUTPUT = ROOT / 'tests/output/terrain_sampling'
BASELINE = ROOT / 'maps/lite3_480s_frozen'
EVALUATION_RESOLUTION = 0.3  # Common XY bins for retained ground-point density, not a new height map.
ZOOM_WIDTH = 16.0  # One identical map-frame window centred on the shared optimized trajectory.
CASES = [
    ('saved_baseline', 'Historical saved map', BASELINE, BASELINE / 'global_ground.pcd', None),
    ('matched_control', 'Same graph: depth stride 4', OUTPUT / 'matched_control',
        OUTPUT / 'grid_coarse/global_ground.pcd', OUTPUT / 'matched_control/native_pcl_metrics.json'),
    ('depth_full', 'A: depth stride 1', OUTPUT / 'depth_full',
        OUTPUT / 'depth_full/global_ground.pcd', OUTPUT / 'depth_full/native_pcl_metrics.json'),
    ('grid_coarse', 'B: depth stride 4', OUTPUT / 'grid_coarse',
        OUTPUT / 'grid_coarse/global_ground.pcd', OUTPUT / 'grid_coarse/native_pcl_metrics.json'),
]

# Reuse the existing saved-bag reader. Importing it does not initialize a ROS node.
sys.path.insert(0, str(ROOT / 'application/scripts'))
from export_saved_viewer import read_grid


# Decode each original native result using its own actual bag layout and geometry.
grids, metrics, ground_by_path = {}, {}, {}
for key, title, directory, pcd_path, pcl_metrics_path in CASES:
    bag = directory / 'global_elevation_bag'
    bag_metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    message = read_grid(bag, bag_metadata['storage_identifier'])
    layer = message.data[message.layers.index('elevation')]
    shape = (layer.layout.dim[1].size, layer.layout.dim[0].size)
    starts = (message.outer_start_index, message.inner_start_index)
    height = np.roll(np.asarray(layer.data, dtype=np.float32).reshape(shape, order='F'),
                     (-starts[0], -starts[1]), axis=(0, 1))
    valid = np.isfinite(height)
    resolution = message.info.resolution
    p, q = message.info.pose.position, message.info.pose.orientation
    center = np.array([p.x, p.y])
    length = np.array([message.info.length_x, message.info.length_y])
    lower, upper = center - length / 2, center + length / 2
    grids[key] = {'height': height, 'valid': valid, 'lower': lower, 'upper': upper}
    metrics[key] = {
        'bag': str(bag), 'ground_pcd': str(pcd_path), 'frame': message.header.frame_id,
        'resolution_m': resolution, 'shape': list(shape), 'length_xy_m': length.tolist(),
        'center_xyz_m': [p.x, p.y, p.z], 'pose_quaternion_xyzw': [q.x, q.y, q.z, q.w],
        'start_indices': list(starts), 'finite_height_cells': int(valid.sum()),
        'total_cells': int(height.size), 'unknown_cells': int((~valid).sum()),
        'finite_height_cell_area_m2': float(valid.sum() * resolution ** 2),
        'grid_rectangle_area_m2': float(height.size * resolution ** 2),
        'height_min_max_m': [float(height[valid].min()), float(height[valid].max())],
        'pcl_native_metrics': None if pcl_metrics_path is None else json.loads(pcl_metrics_path.read_text()),
    }
    # Existing export_map writes binary XYZ float32. Reuse B's original PCD for
    # the matched control rather than saving or counting a duplicate point cloud.
    if pcd_path not in ground_by_path:
        with pcd_path.open('rb') as stream:
            while stream.readline().strip() != b'DATA binary':
                pass
            ground_by_path[pcd_path] = np.frombuffer(stream.read(), dtype='<f4').reshape(-1, 3)
    points = ground_by_path[pcd_path]
    metrics[key]['retained_ground_points'] = len(points)
    with pcd_path.open('rb') as stream:
        metrics[key]['ground_pcd_sha256'] = hashlib.file_digest(stream, 'sha256').hexdigest()

# One world-aligned evaluation lattice separates point support from the native
# 10/30 cm height-cell test. Its bounds are the union of the saved grid rectangles.
lower = np.floor(np.min([g['lower'] for g in grids.values()], axis=0) / EVALUATION_RESOLUTION) * EVALUATION_RESOLUTION
upper = np.ceil(np.max([g['upper'] for g in grids.values()], axis=0) / EVALUATION_RESOLUTION) * EVALUATION_RESOLUTION
edges = [np.arange(lower[i], upper[i] + EVALUATION_RESOLUTION / 2, EVALUATION_RESOLUTION) for i in [0, 1]]
density_by_path = {}
for key, title, directory, pcd_path, pcl_metrics_path in CASES:
    if pcd_path not in density_by_path:
        points = ground_by_path[pcd_path]
        counts, _, _ = np.histogram2d(points[:, 0], points[:, 1], bins=edges)
        density_by_path[pcd_path] = counts
    counts = density_by_path[pcd_path]
    supported = counts > 0
    metrics[key]['common_ground_support'] = {
        'evaluation_bin_width_m': EVALUATION_RESOLUTION,
        'points_in_common_extent': int(counts.sum()),
        'points_outside_common_extent': metrics[key]['retained_ground_points'] - int(counts.sum()),
        'nonempty_bins': int(supported.sum()),
        'nonempty_bin_area_m2': float(supported.sum() * EVALUATION_RESOLUTION ** 2),
        'points_per_nonempty_bin_p0_p25_p50_p75_p95_p100': np.percentile(counts[supported], [0, 25, 50, 75, 95, 100]).tolist(),
    }

# Nearest-cell rendering preserves unknown cells and native resolution. Every
# column has identical XY limits and height/density colour limits; no inpainting.
vmin = min(m['height_min_max_m'][0] for m in metrics.values())
vmax = max(m['height_min_max_m'][1] for m in metrics.values())
density_max = max(counts.max() for counts in density_by_path.values()) / EVALUATION_RESOLUTION ** 2
height_colors = plt.get_cmap('viridis').copy()
height_colors.set_bad('#f5f5f5')
density_colors = plt.get_cmap('magma').copy()
density_colors.set_bad('#f5f5f5')
mask_colors = ListedColormap(['#f5f5f5', '#297b9f'])
fig, axes = plt.subplots(3, len(CASES), figsize=(18, 13), constrained_layout=True)
for column, (key, title, directory, pcd_path, pcl_metrics_path) in enumerate(CASES):
    grid, item = grids[key], metrics[key]
    extent = [grid['lower'][0], grid['upper'][0], grid['lower'][1], grid['upper'][1]]
    height_image = axes[0, column].imshow(grid['height'][::-1, ::-1].T, origin='lower', extent=extent,
        interpolation='nearest', cmap=height_colors, vmin=vmin, vmax=vmax)
    axes[0, column].set_title(f"{title}\nNative cells: {item['resolution_m']:.2f} m", fontsize=11)
    axes[1, column].imshow(grid['valid'][::-1, ::-1].T, origin='lower', extent=extent,
        interpolation='nearest', cmap=mask_colors, vmin=0, vmax=1)
    axes[1, column].set_title(f"Finite height-cell area: {item['finite_height_cell_area_m2']:,.1f} m²\n"
                            f"{item['finite_height_cells']:,} cells; unknown stays blank", fontsize=10)
    counts = density_by_path[pcd_path]
    density_image = axes[2, column].imshow(np.ma.masked_where(counts.T == 0, counts.T / EVALUATION_RESOLUTION ** 2),
        origin='lower', extent=[edges[0][0], edges[0][-1], edges[1][0], edges[1][-1]], interpolation='nearest',
        cmap=density_colors, norm=LogNorm(vmin=1 / EVALUATION_RESOLUTION ** 2, vmax=density_max))
    support = item['common_ground_support']
    axes[2, column].set_title(f"{item['retained_ground_points']:,} retained ground points\n"
                            f"0.30 m supported-bin area: {support['nonempty_bin_area_m2']:,.1f} m²", fontsize=10)
    for axis in axes[:, column]:
        axis.set_xlim(lower[0], upper[0])
        axis.set_ylim(lower[1], upper[1])
        axis.set_aspect('equal')
        axis.set_xlabel('Map X (m)')
        axis.set_ylabel('Map Y (m)')
fig.colorbar(height_image, ax=axes[0, :], label='Height Z (m)', shrink=.8, pad=.015)
fig.colorbar(density_image, ax=axes[2, :], label='Retained ground points / m² (0.30 m bins; log scale)', shrink=.8, pad=.015)
fig.suptitle('480 s terrain sampling | native outputs, common XY bounds\n'
             'Height support and point density are not accuracy, obstacle clearance or Free space.', fontsize=15)
fig.supxlabel('Historical baseline has a different saved graph. The three new cases share one fixed graph; '
              'control and B reuse the same ground PCD. No smoothing or hole filling.', fontsize=10)
fig.savefig(OUTPUT / 'comparison.png', dpi=160)
plt.close(fig)

# Choose a trajectory-centred detail view, not a manually favourable crop. At
# each A cell centre, ask whether the containing control cell has a height. This
# directional support proxy tolerates different native grid origins; it is only
# used to select a view, not to report exact new ground area or traversability.
trajectory = json.loads((OUTPUT / 'shared/optimized_poses.json').read_text())
normal_nodes = sorted((node for node in trajectory['nodes'] if node['weight'] >= 0),
                      key=lambda node: node['stamp'])
candidate_xy = np.array([[node['map_from_base_link'][0][3], node['map_from_base_link'][1][3]]
                         for node in normal_nodes])
full, control = grids['depth_full'], grids['matched_control']
full_resolution = metrics['depth_full']['resolution_m']
control_resolution = metrics['matched_control']['resolution_m']
full_x = full['upper'][0] - (np.arange(full['height'].shape[0]) + .5) * full_resolution
full_y = full['upper'][1] - (np.arange(full['height'].shape[1]) + .5) * full_resolution
control_i = np.floor((control['upper'][0] - full_x) / control_resolution).astype(int)
control_j = np.floor((control['upper'][1] - full_y) / control_resolution).astype(int)
inside_i = (control_i >= 0) & (control_i < control['height'].shape[0])
inside_j = (control_j >= 0) & (control_j < control['height'].shape[1])
control_at_full_centres = np.zeros(full['height'].shape, dtype=bool)
control_at_full_centres[np.ix_(inside_i, inside_j)] = control['valid'][
    np.ix_(control_i[inside_i], control_j[inside_j])]
new_support = full['valid'] & ~control_at_full_centres

# Integral counts give the number of candidate new supports inside every 16 m
# square without repeatedly scanning all map cells. Arrays here increase in XY.
prefix = np.pad(new_support[::-1, ::-1].astype(np.int64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
candidate_lower, candidate_upper = candidate_xy - ZOOM_WIDTH / 2, candidate_xy + ZOOM_WIDTH / 2
lo_i = np.searchsorted(full_x[::-1], candidate_lower[:, 0])
hi_i = np.searchsorted(full_x[::-1], candidate_upper[:, 0])
lo_j = np.searchsorted(full_y[::-1], candidate_lower[:, 1])
hi_j = np.searchsorted(full_y[::-1], candidate_upper[:, 1])
scores = prefix[hi_i, hi_j] - prefix[lo_i, hi_j] - prefix[hi_i, lo_j] + prefix[lo_i, lo_j]
selected = int(np.argmax(scores))  # Earliest source-time candidate wins equal scores.
zoom_lower, zoom_upper = candidate_lower[selected], candidate_upper[selected]
zoom_cases = CASES[1:]
zoom_metrics, local_heights = {}, []
for key, title, directory, pcd_path, pcl_metrics_path in zoom_cases:
    grid, item = grids[key], metrics[key]
    x = grid['upper'][0] - (np.arange(grid['height'].shape[0]) + .5) * item['resolution_m']
    y = grid['upper'][1] - (np.arange(grid['height'].shape[1]) + .5) * item['resolution_m']
    window = grid['height'][np.ix_((x >= zoom_lower[0]) & (x < zoom_upper[0]),
                                  (y >= zoom_lower[1]) & (y < zoom_upper[1]))]
    finite = np.isfinite(window)
    local_heights.append(window[finite])
    zoom_metrics[key] = {'native_cell_centres_in_window': int(window.size),
                        'finite_native_cell_centres_in_window': int(finite.sum())}
zoom_min, zoom_max = float(np.concatenate(local_heights).min()), float(np.concatenate(local_heights).max())
fig, axes = plt.subplots(2, 3, figsize=(16, 10), constrained_layout=True)
for column, (key, title, directory, pcd_path, pcl_metrics_path) in enumerate(zoom_cases):
    grid, item = grids[key], metrics[key]
    extent = [grid['lower'][0], grid['upper'][0], grid['lower'][1], grid['upper'][1]]
    axes[0, column].imshow(grid['valid'][::-1, ::-1].T, origin='lower', extent=extent,
        interpolation='nearest', cmap=mask_colors, vmin=0, vmax=1)
    axes[0, column].set_title(f"{title}\nNative mask, {item['resolution_m']:.2f} m cells", fontsize=12)
    zoom_image = axes[1, column].imshow(grid['height'][::-1, ::-1].T, origin='lower', extent=extent,
        interpolation='nearest', cmap=height_colors, vmin=zoom_min, vmax=zoom_max)
    for axis in axes[:, column]:
        axis.plot(candidate_xy[:, 0], candidate_xy[:, 1], color='#d94b19', linewidth=.7,
                  linestyle='--', alpha=.8)
        axis.set_xlim(zoom_lower[0], zoom_upper[0])
        axis.set_ylim(zoom_lower[1], zoom_upper[1])
        axis.set_aspect('equal')
        axis.set_xlabel('Map X (m)')
        axis.set_ylabel('Map Y (m)')
fig.colorbar(zoom_image, ax=axes[1, :], label='Height Z (m), shared local colour scale', shrink=.8, pad=.015)
fig.suptitle('Same fixed graph | 16 m detail of native height support\n'
             'Blue: finite height; white: unknown; orange dashed: shared optimized trajectory.', fontsize=14)
fig.supxlabel('Window maximizes A-only support near the trajectory. This is a selected detail, not a '
              'route-wide coverage estimate or a test of safe passage. No filling or smoothing.', fontsize=10)
fig.savefig(OUTPUT / 'comparison_zoom.png', dpi=180)
plt.close(fig)

result = {
    'common_xy_bounds_m': {'lower': lower.tolist(), 'upper': upper.tolist()},
    'common_height_color_range_m': [vmin, vmax], 'cases': metrics,
    'zoom': {
        'width_m': ZOOM_WIDTH, 'lower_xy_m': zoom_lower.tolist(), 'upper_xy_m': zoom_upper.tolist(),
        'centre_node_id': normal_nodes[selected]['id'], 'centre_node_stamp': normal_nodes[selected]['stamp'],
        'candidate_normal_nodes': len(normal_nodes), 'selected_a_only_cell_centre_count': int(scores[selected]),
        'selection': 'Among squares centred on normal nodes of the shared optimized trajectory, maximize A finite cell centres whose containing control cell has no finite height; earliest source-time candidate breaks ties. The centre-membership proxy is for view selection, not exact added area.',
        'height_color_range_m': [zoom_min, zoom_max], 'cases': zoom_metrics,
    },
    'comparison_contract': {
        'depth_full_vs_matched_control': 'Same fixed graph and native 0.10 m cells; depth decimation 1 versus 4.',
        'grid_coarse_vs_matched_control': 'Identical ground PCD; native cell width 0.30 versus 0.10 m.',
        'saved_baseline': 'Historical reference only, not a single-variable counterpart to the new fixed graph.',
        'valid_area': 'Number of finite native height cells times cell area; coarser cells can increase this area without new ground points. Not true road coverage.',
        'density': 'Retained classified ground-point rows on common 0.30 m bins. No obstacle labels are inferred; blank may be unobserved or rejected, not necessarily an obstacle.',
        'resources': 'pcl_native_metrics retains the native helper wall phases and process peak_rss_kib. Shared acquisition/ground export and sampled process-group RSS are recorded separately by the runner; summed RSS is not unique physical memory.',
    },
    'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
}
(OUTPUT / 'comparison.json').write_text(json.dumps(result, indent=2))
print(OUTPUT / 'comparison.png')
print(OUTPUT / 'comparison_zoom.png')
print(OUTPUT / 'comparison.json')
