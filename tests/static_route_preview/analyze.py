"""Plot the existing downstream's native paths against the unchanged navigation grid."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import matplotlib.patheffects as pe
import numpy as np
from PIL import Image
import yaml


ROOT = Path(__file__).parents[2]
OUT = ROOT / 'tests/output/route_preview'
NAV = ROOT / 'tests/output/terrain_sampling/grid_coarse/navigation'
plt.rcParams.update({'font.family': 'Microsoft YaHei', 'axes.unicode_minus': False})
grid = yaml.safe_load((NAV / 'nav_grid.yaml').read_text(encoding='utf-8'))
image = np.array(Image.open(NAV / grid['image']))
annotations = yaml.safe_load((ROOT / 'annotations/navigation/annotations.yaml').read_text(encoding='utf-8'))
request = json.loads((OUT / 'request.json').read_text(encoding='utf-8'))
height, width = image.shape
resolution = grid['resolution']
ox, oy, _ = grid['origin']
extent = [ox, ox + width * resolution, oy, oy + height * resolution]
paths, statistics = {}, {}

# Resample only for measuring cells touched by the returned polyline, not for replanning.
for case in ['native', 'known_only']:
    result = json.loads((OUT / f'{case}.json').read_text(encoding='utf-8'))
    path = np.array([[v['pose']['position']['x'], v['pose']['position']['y']]
                     for v in result['path']['poses']])
    paths[case] = path
    segments = np.diff(path, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    samples = np.concatenate([a + (b - a) * np.linspace(0, 1, int(np.ceil(d / (resolution / 20))) + 1)[:, None]
                              for a, b, d in zip(path[:-1], path[1:], lengths)])
    cols = np.floor((samples[:, 0] - ox) / resolution).astype(int)
    rows = height - 1 - np.floor((samples[:, 1] - oy) / resolution).astype(int)
    cells = np.unique(np.column_stack([rows, cols]), axis=0)
    values = image[cells[:, 0], cells[:, 1]]
    costmap = np.load(OUT / f'{case}_costmap.npz')['data']
    # Native Costmap rows increase with map Y; the PGM rows decrease with Y.
    costs = costmap[height - 1 - cells[:, 0], cells[:, 1]]
    statistics[case] = {
        'status': result['status'], 'error_code': result['error_code'],
        'pose_count': len(path), 'length_m': float(lengths.sum()),
        'planning_ms': result['planning_time']['sec'] * 1000 + result['planning_time']['nanosec'] / 1e6,
        'action_wall_ms': result['action_wall_s'] * 1000,
        'start_offset_m': float(np.linalg.norm(path[0] - [request['start']['x'], request['start']['y']])),
        'goal_offset_m': float(np.linalg.norm(path[-1] - [request['goal']['x'], request['goal']['y']])),
        'polyline_sample_spacing_max_m': resolution / 20,
        'unique_sampled_cells': len(cells),
        'free_cells': int((values == 254).sum()),
        'occupied_cells': int((values == 0).sum()),
        'unknown_cells': int((values == 205).sum()),
        'native_cost_max': int(costs.max()),
        'native_inscribed_or_lethal_cells': int(((costs == 253) | (costs == 254)).sum()),
        'native_unknown_cells': int((costs == 255).sum()),
    }

summary = {'request': request, 'cases': statistics,
           'paths_exactly_equal': bool(np.array_equal(paths['native'], paths['known_only']))}
(OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')

# Show the original map and the actual downstream costmap, rather than drawing our own inflation.
classes = np.ones_like(image)
classes[image == 254] = 0
classes[image == 0] = 2
map_colors = ListedColormap(['#faf8f0', '#b7c4c9', '#303c43'])
cost_colors = plt.get_cmap('YlOrRd')(np.linspace(0.08, 1, 256))
cost_colors[0] = [250/255, 248/255, 240/255, 1]
cost_colors[253] = [0.40, 0.06, 0.05, 1]
cost_colors[254] = [0.19, 0.24, 0.26, 1]
cost_colors[255] = [183/255, 196/255, 201/255, 1]
fig, axes = plt.subplots(1, 2, figsize=(15, 9.5), constrained_layout=True)
axes[0].imshow(classes, origin='upper', extent=extent, cmap=map_colors, vmin=0, vmax=2, interpolation='nearest')
axes[1].imshow(np.load(OUT / 'known_only_costmap.npz')['data'], origin='lower', extent=extent,
               cmap=ListedColormap(cost_colors), vmin=0, vmax=255, interpolation='nearest')
path = paths['native']
distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
for ax in axes:
    ax.plot(path[:, 0], path[:, 1], color='#0079c8', lw=2.4,
            path_effects=[pe.Stroke(linewidth=4.1, foreground='white'), pe.Normal()], zorder=4)
    for d in np.arange(20, distance[-1], 30):
        i = np.searchsorted(distance, d)
        j = np.searchsorted(distance, d + 3)
        ax.annotate('', xy=path[j], xytext=path[i],
                    arrowprops={'arrowstyle': '-|>', 'color': '#0079c8', 'lw': 2}, zorder=5)
    for item in annotations['annotations']:
        vertices = np.array(item['vertices'])[:, :2]
        if item['type'] == 'polygon':
            closed = np.vstack([vertices, vertices[0]])
            ax.fill(vertices[:, 0], vertices[:, 1], color='#e89b26', alpha=.20, zorder=3)
            ax.plot(closed[:, 0], closed[:, 1], color='#cf7912', lw=1.5, zorder=5)
            xy = [request['goal']['x'], request['goal']['y']]
            ax.scatter(*xy, marker='*', s=160, c='#e17d10', edgecolors='white', zorder=6)
            ax.annotate('校门（区域中心，临时终点）', xy=xy, xytext=(-12, -22), textcoords='offset points',
                        ha='right', fontsize=9, bbox={'fc': 'white', 'ec': '#cf7912', 'alpha': .92}, zorder=7)
        else:
            xy = vertices[0]
            ax.scatter(*xy, s=60, c='#218557', edgecolors='white', zorder=6)
            name = item['name'] + ('（起点）' if item['name'] == '下坡' else '')
            ax.annotate(name, xy=xy, xytext=(-8, 7), textcoords='offset points', ha='right', fontsize=9,
                        bbox={'fc': 'white', 'ec': '#218557', 'alpha': .92}, zorder=7)
    ax.set(xlabel='map X / m', ylabel='map Y / m', xlim=extent[:2], ylim=extent[2:], aspect='equal')
    ax.grid(alpha=.12)
axes[0].set_title('原始正式0.3 m地图 + NavFn返回路线')
axes[1].set_title('下游实际代价地图：障碍膨胀0.6 m（暖色）')
axes[0].legend(handles=[Patch(fc='#faf8f0', ec='#888', label='Free'),
                        Patch(fc='#303c43', label='Occupied'), Patch(fc='#b7c4c9', label='Unknown'),
                        Line2D([0], [0], color='#0079c8', lw=2, label='原生规划路线')],
               loc='upper right', framealpha=.95)
fig.suptitle('下坡 → 校门：复用现有下游Nav2 / NavFn（仅静态规划，无机器人运动）\n'
             f'约{statistics["native"]["length_m"]:.1f} m · 允许/禁止未知区两组路线完全一致 · 原生求路约7 ms', fontsize=14)
fig.savefig(OUT / 'route.png', dpi=160)
plt.close(fig)
print(json.dumps(summary, ensure_ascii=False, indent=2))
