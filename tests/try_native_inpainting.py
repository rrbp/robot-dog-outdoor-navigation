"""Apply the installed Inpainting plugin to the original frozen global height grid."""
from pathlib import Path
import hashlib
import inspect
import json
import subprocess
import time

import cupy as cp
import cv2
import numpy as np
from elevation_mapping_cupy.plugins.inpainting import Inpainting


ROOT = Path('/home/zhaolab/outdoor_navigation')
MAP = ROOT / 'maps/lite3_480s_frozen'
OUTPUT = ROOT / 'tests/output/terrain_inpainting'
MAX_HOLE_AREAS = [64, 256]  # Cell counts, not a maximum hole width.
METHOD = 'telea'
INPAINT_RADIUS = 1.0  # OpenCV radius in pixels; one pixel is 0.10 m here.
FILL_BORDER_HOLES = False

# Decode the existing column-major GridMap buffer without creating a map copy on disk.
source_paths = [MAP / 'native_global.npz', MAP / 'native_global_summary.json']
before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
metadata = json.loads(source_paths[1].read_text())['native_global']
layout = metadata['layout'][0]
rows, cols = layout[1]['size'], layout[0]['size']
with np.load(source_paths[0]) as record:
    elevation = record['elevation'].reshape((rows, cols), order='F')
elevation = np.roll(elevation, (-metadata['outer_start_index'], -metadata['inner_start_index']), axis=(0, 1))
valid = np.isfinite(elevation)
cell_area = metadata['resolution'] ** 2

# The native plugin needs height in slot 0 and observed validity in slot 2.
# It accepts rectangular arrays directly; no ROS node, rolling map or PluginManager is constructed.
layer_names = ['elevation', 'variance', 'is_valid', 'traversability', 'time', 'upper_bound', 'is_upper_bound']
native_input = cp.zeros((7, rows, cols), dtype=cp.float32)
native_input[0] = cp.asarray(elevation)
native_input[2] = cp.asarray(valid, dtype=cp.float32)
empty_plugins = cp.empty((0, rows, cols), dtype=cp.float32)
outputs, results = {}, {}
for max_area in MAX_HOLE_AREAS:
    plugin = Inpainting(input_layer_name='elevation', method=METHOD,
        max_hole_area=max_area, fill_border_holes=FILL_BORDER_HOLES, inpaint_radius=INPAINT_RADIUS)
    cp.cuda.Stream.null.synchronize()
    started = time.perf_counter()
    derived = cp.asnumpy(plugin(native_input, layer_names, empty_plugins, [])).astype(np.float32)
    elapsed = time.perf_counter() - started
    filled = ~valid & np.isfinite(derived)
    unchanged = derived[valid] == elevation[valid]
    outputs[f'elevation_inpaint_{max_area}'] = derived
    outputs[f'filled_mask_{max_area}'] = filled
    results[str(max_area)] = {
        'parameters': {'input_layer_name': 'elevation', 'method': METHOD,
            'max_hole_area_cells': max_area, 'max_hole_area_m2': max_area * cell_area,
            'fill_border_holes': FILL_BORDER_HOLES, 'inpaint_radius_pixels': INPAINT_RADIUS},
        'filled_cells': int(filled.sum()), 'filled_area_m2': float(filled.sum() * cell_area),
        'finite_output_cells': int(np.isfinite(derived).sum()),
        'remaining_unknown_cells': int(np.isnan(derived).sum()),
        'original_valid_changed_cells': int((~unchanged).sum()),
        'original_valid_max_abs_difference_m': float(np.abs(derived[valid] - elevation[valid]).max()),
        'original_valid_all_identical': bool(unchanged.all()),
        'elapsed_call_seconds': elapsed,
    }

# Save only two derived layers and their prediction masks; the observed source remains in its original location.
OUTPUT.mkdir(parents=True, exist_ok=True)
np.savez_compressed(OUTPUT / 'inpainting_layers.npz', **outputs)
plugin_path = Path(inspect.getfile(Inpainting)).resolve()
repository = ROOT / 'third_party/elevation_mapping_cupy'
after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
summary = {
    'source_metadata': metadata, 'source_sha256_before': before, 'source_sha256_after': after,
    'source_hashes_unchanged': before == after,
    'source_shape': list(elevation.shape), 'source_dtype': str(elevation.dtype),
    'source_valid_cells': int(valid.sum()), 'source_unknown_cells': int((~valid).sum()),
    'source_valid_height_range_m': [float(elevation[valid].min()), float(elevation[valid].max())],
    'native_uint8_height_step_m': float((elevation[valid].max() - elevation[valid].min()) / 255),
    'array_contract': '2-D canonical native GridMap array: reshape order F then undo start indices; no transpose, flip, padding, crop or height offset. Output shape and direction match the decoded source.',
    'output_dtype': 'float32; native float64 return converted to source storage precision',
    'source_reconstruction': 'elevation_inpaint_64 with filled_mask_64 reset to NaN recovers the original observed layer; source height is not duplicated as a separate output.',
    'plugin': {'class': 'elevation_mapping_cupy.plugins.inpainting.Inpainting',
        'installed_source': str(plugin_path), 'source_sha256': hashlib.sha256(plugin_path.read_bytes()).hexdigest(),
        'repository_head': subprocess.check_output(['git', '-C', str(repository), 'rev-parse', 'HEAD'], text=True).strip(),
        'repository_status': subprocess.check_output(['git', '-C', str(repository), 'status', '--short'], text=True).strip(),
        'cupy_version': cp.__version__, 'opencv_version': cv2.__version__, 'numpy_version': np.__version__},
    'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    'results': results,
    'interpretation': 'Existing installed native plugin, not a newly implemented fill algorithm. Four-connected invalid components are bounded by area and array border; OpenCV receives the full invalid mask, while only selected components are copied back. Predicted heights use the native global-range uint8 conversion. Observed heights are retained. These are inferred display layers, not measured terrain, free space or verified traversability.',
}
(OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2))
print(json.dumps({'source_hashes_unchanged': before == after, 'results': results}, indent=2))
