"""Run the actual integration block on analytic signals, without real sensors."""
import hashlib
import json
from pathlib import Path
import resource
import time

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

source = Path(__file__).with_name('compare_imu.py').read_text()
block = source[source.index('stamps = timing.'):source.index('first = INITIAL_SAMPLES - 1')]
N, INIT, DT, G = 2500, 500, .005, 9.81
bias = np.array([.01, -.02, .015])
results = []
for case in ['stationary', 'tilted_stationary', 'constant_acceleration', 'yaw_rotation']:
    acceleration = np.tile([0., 0., G], (N, 1))
    gyroscope = np.tile(bias, (N, 1))
    if case == 'tilted_stationary':
        acceleration[:] = [G*np.sin(.25), 0., G*np.cos(.25)]
    if case == 'constant_acceleration':
        acceleration[INIT:, 0] = 1.
    if case == 'yaw_rotation':
        gyroscope[INIT:, 2] += .2
    imu = pd.DataFrame(np.c_[gyroscope, acceleration],
                       columns=['gx_raw','gy_raw','gz_raw','ax_raw','ay_raw','az_raw'])
    timing = pd.DataFrame({'replay_mapped_utc_ns': np.arange(N, dtype=np.int64)*5_000_000})
    env = dict(np=np, pd=pd, Rotation=Rotation, time=time, resource=resource,
               imu=imu, timing=timing, INITIAL_SAMPLES=INIT, GRAVITY=G)
    exec(compile(block, 'compare_imu.py:integration_block', 'exec'), env)
    expected_p = np.zeros(3)
    duration = (N-INIT)*DT
    if case == 'constant_acceleration':
        # First post-initialization acceleration interval ramps from zero to one.
        expected_p[0] = .5*duration**2 - .5*DT*duration + .25*DT**2
    position_error = float(np.max(np.abs(env['position'][-1]-expected_p)))
    expected_yaw = .2*(duration-.5*DT) if case == 'yaw_rotation' else 0.
    rotation = Rotation.from_quat(env['attitude'][-1]).as_matrix()
    yaw_error = abs(float(np.arctan2(rotation[1,0], rotation[0,0]))-expected_yaw)
    assert position_error < 1e-8 and yaw_error < 1e-8
    results.append(dict(case=case, position_error_max_m=position_error, yaw_error_rad=yaw_error))
out = Path('/home/zhaolab/outdoor_navigation/tests/output/raw_720_20261113/imu_only')
result = dict(integration_block_sha256=hashlib.sha256(block.encode()).hexdigest(), tests=results,
              limitation='Checks implementation against analytic signals; does not validate real sensor biases, units or stationary assumption.')
(out/'validation.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
