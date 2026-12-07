"""Export explicitly selected test TFs; never install application extrinsics."""
import csv
import hashlib
import json

import numpy as np
from scipy.spatial.transform import Rotation

import estimate_camera_extrinsic as calibration

ROOT = calibration.PROJECT / 'tests/output'
OUTPUT = ROOT / 'calibration_candidates'
SCANS = ROOT / 'outdoor_walk01_full_v2/decoded'
OUTPUT.mkdir(parents=True, exist_ok=True)
reports = {name: json.loads((ROOT / f'camera_extrinsic_{name}_stationary/extrinsic_estimate.json').read_text())
           for name in ['initial', 'final']}
with (SCANS / 'scans.csv').open() as file:
    scan_rows = list(csv.DictReader(file))
with (calibration.DATASET / 'depth.csv').open() as file:
    depth_rows = list(csv.DictReader(file))
factory = json.loads((calibration.DATASET / 'calibration/camera.json').read_text())
calibration.SCANS = SCANS
observations = {name: calibration.load_pairs(seconds, scan_rows, depth_rows, factory)
                for name, seconds in [('initial', [2., 4., 6.]), ('final', [181., 185., 189.])]}
cross = {candidate: {view: calibration.metrics(pairs, np.array(reports[candidate]['fitted_parameters']))
                     for view, pairs in observations.items()} for candidate in reports}
(OUTPUT / 'cross_view_residuals.json').write_text(json.dumps(cross, indent=2) + '\n')

summary = dict(status='UNCONFIRMED; candidates for software-interface replay only',
               reason='Independent static views yield different translations despite repeatable local fits',
               dataset=str(calibration.DATASET), candidates={})
for name, report in reports.items():
    transform = np.array(report['base_from_camera_color_optical'])
    quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat().tolist()
    source = ROOT / f'camera_extrinsic_{name}_stationary/extrinsic_estimate.json'
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    provenance = (f'candidate_{name}; saved-depth/LiDAR point-plane fit; {source}; '
                  'not factory calibration, not measured truth; nominal body IMU proxy; '
                  'independent-view translation discrepancy remains; use for interface tests only')
    text = '\n'.join([
        'status: TEST_ONLY_UNCONFIRMED_OPTICAL_EXTRINSICS',
        'source_report: ' + json.dumps(str(source)),
        'source_sha256: ' + digest,
        'transforms:',
        '  - parent: base_link', '    child: lidar',
        '    translation: [0.10011, 0.0, 0.09874]',
        '    quaternion: [0.0, 0.0, 0.7071067811865476, 0.7071067811865476]',
        '    provenance: "Nominal JT128 mounting; body IMU bounding-box centre proxy, not measured MEMS centre"',
        '  - parent: base_link', '    child: camera_color_optical_frame',
        '    translation: ' + json.dumps(transform[:3, 3].tolist()),
        '    quaternion: ' + json.dumps(quaternion),
        '    provenance: ' + json.dumps(provenance), '',
    ])
    (OUTPUT / f'candidate_{name}.yaml').write_text(text)
    summary['candidates'][name] = dict(base_from_camera_color_optical=transform.tolist(),
                                      quaternion_xyzw=quaternion, source_sha256=digest,
                                      training_depth_frames=[row['depth_frame'] for row in report['training_fitted']],
                                      heldout_depth_frames=[row['depth_frame'] for row in report['heldout_fitted']],
                                      heldout_rmse_m=[row['point_plane_rmse_m'] for row in report['heldout_fitted']],
                                      other_view_rmse_m=[row['point_plane_rmse_m'] for row in cross[name]['final' if name == 'initial' else 'initial']])
summary['translation_difference_m'] = float(np.linalg.norm(np.array(reports['initial']['fitted_parameters'][3:]) -
                                                           np.array(reports['final']['fitted_parameters'][3:])))
(calibration.PROJECT / 'tests/recording_metadata/calibration_estimates.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps(summary, indent=2))
