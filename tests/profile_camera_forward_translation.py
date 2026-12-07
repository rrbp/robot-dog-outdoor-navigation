"""Profile an explicitly fixed forward position without treating CAD as truth."""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import estimate_camera_extrinsic as calibration

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_joint_audit'
INPUT = OUTPUT / 'input'
factory = json.loads((PROJECT / 'tests/recording_metadata/camera.json').read_text())
selection = json.loads((INPUT / 'selection.json').read_text())
scan_rows = [entry['scan'] for entry in selection]
depth_rows = [entry['depth'] for entry in selection]
calibration.DATASET = INPUT
calibration.SCANS = INPUT / 'decoded'
train = calibration.load_pairs([1., 3., 5., 180., 184., 188.], scan_rows, depth_rows, factory)
heldout = calibration.load_pairs([2., 4., 6., 181., 185., 189.], scan_rows, depth_rows, factory)
diagnostics = json.loads((OUTPUT / 'diagnostics.json').read_text())
seed = np.array(diagnostics['fits']['joint_all']['base_from_color_optical'])
initial = np.r_[Rotation.from_matrix(seed[:3, :3]).as_rotvec(), seed[:3, 3]]


def fixed_forward_residual(free, forward, source, target, normal):
    parameters = np.r_[free[:3], forward, free[3:]]
    return calibration.residual(parameters, source, target, normal)


report = dict(status='Sensitivity only; profile range is not a measured CAD tolerance',
              method='Fix body forward translation and refit the other five rigid parameters on training frames',
              profiles=[], joint_multistart=[])
for forward in [.10, .14, .17, .20, .23, .26]:
    fitted = initial.copy()
    fitted[3] = forward
    for _ in range(20):
        source, target, normal = calibration.correspondences(train, fitted)
        free = np.r_[fitted[:3], fitted[4:]]
        free = least_squares(fixed_forward_residual, free, args=(forward, source, target, normal),
                             loss='soft_l1', f_scale=.02, max_nfev=30).x
        fitted = np.r_[free[:3], forward, free[3:]]
    rows = calibration.metrics(heldout, fitted)
    report['profiles'].append(dict(forward_m=forward, parameters=fitted.tolist(), holdout=rows))
    print(forward, np.round(fitted[4:], 5), np.round([r['point_plane_rmse_m'] for r in rows], 5), flush=True)
for name in ['initial_all', 'final_all']:
    matrix = np.array(diagnostics['fits'][name]['base_from_color_optical'])
    fitted = np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]
    for _ in range(20):
        source, target, normal = calibration.correspondences(train, fitted)
        fitted = least_squares(calibration.residual, fitted, args=(source, target, normal),
                               loss='soft_l1', f_scale=.02, max_nfev=30).x
    report['joint_multistart'].append(dict(seed=name, parameters=fitted.tolist(), holdout=calibration.metrics(heldout, fitted)))
    print('joint_from', name, fitted[3:], flush=True)
(OUTPUT / 'forward_profile.json').write_text(json.dumps(report, indent=2) + '\n')
