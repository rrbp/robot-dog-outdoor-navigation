"""Evaluate an unchanged calibration candidate on later saved observations.

Moving LiDAR scans are not deskewed here; the final low-motion observations
separate that motion limitation from a different static viewing direction.
"""
import csv
import json

import numpy as np

import estimate_camera_extrinsic as calibration

SECONDS = [10., 20., 40., 60., 90., 120., 150., 170., 180., 185., 190.]
SCANS = calibration.PROJECT / 'tests/output/outdoor_walk01_full_v2/decoded'
ESTIMATE = calibration.PROJECT / 'tests/output/camera_extrinsic_initial_stationary/extrinsic_estimate.json'

with (SCANS / 'scans.csv').open() as file:
    scan_rows = list(csv.DictReader(file))
with (calibration.DATASET / 'depth.csv').open() as file:
    depth_rows = list(csv.DictReader(file))
factory = json.loads((calibration.DATASET / 'calibration/camera.json').read_text())
estimate = json.loads(ESTIMATE.read_text())
calibration.SCANS = SCANS
pairs = calibration.load_pairs(SECONDS, scan_rows, depth_rows, factory)
report = dict(method='unchanged initial-stationary fit; moving scans are raw, not deskewed',
              times_seconds=SECONDS,
              cad_seed=calibration.metrics(pairs, np.array(estimate['initial_parameters'])),
              initial_stationary_fit=calibration.metrics(pairs, np.array(estimate['fitted_parameters'])),
              full_decoded_scans=len(scan_rows), first_scan=scan_rows[0], last_scan=scan_rows[-1])
(ESTIMATE.parent / 'other_view_evaluation.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
