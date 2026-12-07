"""Existing LIO versus unaided IMU strapdown integration on the same 720 s capture.

Same midpoint-gyro / trapezoidal-integration method as the historical
scripts/reconstruction/compare_odometry_imu.py, adapted to current raw units,
500-sample initialization and the causal timestamps actually sent in this run.
No ROS, camera, LiDAR decoder, RTAB, vendor attitude updates, or motion commands.
"""
import hashlib
import json
from pathlib import Path
import resource
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

ROOT = Path('/home/zhaolab/outdoor_navigation')
DATASET = Path('/home/zhaolab/Data/benchmark_data/20261113_104031_698724_outdoor_walk')
LIO = ROOT / 'tests/output/raw_720_20261113/lio_only_streaming'
OUT = ROOT / 'tests/output/raw_720_20261113/imu_only'
INITIAL_SAMPLES = 500
GRAVITY = 9.81
OUT.mkdir(parents=True, exist_ok=True)

raw_path, times_path = DATASET / 'imu.csv', LIO / 'imu_input.csv'
raw_columns = ['session', 'seq', 'raw_ms', 'gx_raw', 'gy_raw', 'gz_raw', 'ax_raw', 'ay_raw', 'az_raw']
imu = pd.read_csv(raw_path, usecols=raw_columns)
timing = pd.read_csv(times_path, usecols=['session', 'seq', 'raw_ms', 'replay_mapped_utc_ns'])
# This validates the offline file join, not measurement admission. Every row is retained.
assert len(imu) == len(timing)
for key in ['session', 'seq', 'raw_ms']:
    assert np.array_equal(imu[key], timing[key])
stamps = timing.replay_mapped_utc_ns.to_numpy(dtype=np.int64)
gyro = imu[['gx_raw', 'gy_raw', 'gz_raw']].to_numpy()
accel = imu[['ax_raw', 'ay_raw', 'az_raw']].to_numpy()
dt = np.diff(stamps) / 1e9
mean_accel = accel[:INITIAL_SAMPLES].mean(axis=0)
gyro_bias = gyro[:INITIAL_SAMPLES].mean(axis=0)
accel_scale = GRAVITY / np.linalg.norm(mean_accel)
up = mean_accel / np.linalg.norm(mean_accel)
q0 = np.r_[np.cross(up, [0., 0., 1.]), 1. + up[2]]
rotation = Rotation.from_quat(q0).as_matrix()
q0 = Rotation.from_matrix(rotation).as_quat()

n = len(imu)
position, velocity, attitude = np.zeros((n, 3)), np.zeros((n, 3)), np.empty((n, 4))
attitude[:INITIAL_SAMPLES] = q0
gravity = np.array([0., 0., GRAVITY])
previous_accel = rotation @ (accel[INITIAL_SAMPLES - 1] * accel_scale) - gravity
started, cpu_started = time.perf_counter(), time.process_time()
for i in range(INITIAL_SAMPLES, n):
    h = dt[i - 1]
    angular_step = ((gyro[i - 1] + gyro[i]) * .5 - gyro_bias) * h
    rotation = rotation @ Rotation.from_rotvec(angular_step).as_matrix()
    world_accel = rotation @ (accel[i] * accel_scale) - gravity
    mean_world_accel = (previous_accel + world_accel) * .5
    velocity[i] = velocity[i - 1] + mean_world_accel * h
    position[i] = position[i - 1] + (velocity[i - 1] + velocity[i]) * .5 * h
    attitude[i] = Rotation.from_matrix(rotation).as_quat()
    previous_accel = world_accel
loop_wall, loop_cpu = time.perf_counter() - started, time.process_time() - cpu_started
integration_rss_mib = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024

first = INITIAL_SAMPLES - 1
trajectory = pd.DataFrame({'source_ns': stamps[first:], 'seq': imu.seq.iloc[first:].to_numpy(),
                           'raw_ms': imu.raw_ms.iloc[first:].to_numpy()})
for names, values in [('xyz', position), (['vx', 'vy', 'vz'], velocity), (['qx', 'qy', 'qz', 'qw'], attitude)]:
    for j, key in enumerate(names):
        trajectory[key] = values[first:, j]
trajectory.to_csv(OUT / 'trajectory.csv', index=False)

baseline = pd.read_csv(LIO / 'trajectory.csv')
target = baseline.utc_ns.to_numpy(dtype=np.int64)
assert stamps[first] <= target[0] and target[-1] <= stamps[-1]
# First forward crossing in original receive order. No sorting/deduplication of
# IMU inputs, including the seven tiny backward steps; only plot-time sampling.
sampled_position = np.empty((len(target), 3))
right = first + 1
for j, stamp in enumerate(target):
    while stamps[right] < stamp:
        right += 1
    left = right - 1
    assert stamps[left] <= stamp <= stamps[right] and stamps[right] > stamps[left]
    weight = (stamp - stamps[left]) / (stamps[right] - stamps[left])
    sampled_position[j] = position[left] * (1 - weight) + position[right] * weight
    if j == 0:
        a, b = Rotation.from_quat(attitude[left]), Rotation.from_quat(attitude[right])
        imu_start_rotation = (a * Rotation.from_rotvec((a.inv() * b).as_rotvec() * weight)).as_matrix()

lio_position = baseline[['x_m', 'y_m', 'z_m']].to_numpy()
lio_start_rotation = Rotation.from_quat(baseline[['qx', 'qy', 'qz', 'qw']].iloc[0]).as_matrix()
imu_yaw = float(np.arctan2(imu_start_rotation[1, 0], imu_start_rotation[0, 0]))
lio_yaw = float(np.arctan2(lio_start_rotation[1, 0], lio_start_rotation[0, 0]))
# Keep both gravity-up Z axes; align only each method's starting yaw and origin.
imu_aligned = (sampled_position - sampled_position[0]) @ Rotation.from_euler('z', imu_yaw).as_matrix()
lio_aligned = (lio_position - lio_position[0]) @ Rotation.from_euler('z', lio_yaw).as_matrix()
seconds = (target - target[0]) / 1e9
delta = imu_aligned - lio_aligned
xy_separation, separation = np.linalg.norm(delta[:, :2], axis=1), np.linalg.norm(delta, axis=1)
table = pd.DataFrame({'source_ns': target, 'elapsed_common_s': seconds})
for name, data in [('lio', lio_aligned), ('imu', imu_aligned)]:
    for j, axis in enumerate('xyz'):
        table[f'{name}_{axis}_m'] = data[:, j]
table['xy_separation_m'], table['z_difference_m'], table['separation_3d_m'] = xy_separation, delta[:, 2], separation
table.to_csv(OUT / 'comparison.csv', index=False)

checkpoints = []
for requested in [10, 30, 60, 120, 300, 600, float(seconds[-1])]:
    i = int(np.argmin(abs(seconds - requested)))
    checkpoints.append(dict(elapsed_common_s=float(seconds[i]), lio_xyz_m=lio_aligned[i].tolist(),
                            imu_xyz_m=imu_aligned[i].tolist(), xy_separation_m=float(xy_separation[i]),
                            z_difference_m=float(delta[i, 2]), separation_3d_m=float(separation[i])))
replay = json.loads((LIO / 'raw_replay.json').read_text())
summary = dict(
    methods=['Existing FAST LIO-only', 'Unaided IMU integration'], samples=n, propagated_samples=n-INITIAL_SAMPLES,
    source_files_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                         for path in [raw_path, times_path, LIO / 'trajectory.csv']},
    initialization=dict(samples=INITIAL_SAMPLES, duration_s=float((stamps[first]-stamps[0])/1e9),
                        end_source_elapsed_s=float((stamps[first]-replay['source_start_ns'])/1e9),
                        gravity_m_s2=GRAVITY, mean_accel_m_s2=mean_accel.tolist(),
                        accel_normalization_scale=float(accel_scale), gyro_bias_rad_s=gyro_bias.tolist(),
                        gyro_initial_std_rad_s=gyro[:INITIAL_SAMPLES].std(axis=0).tolist(),
                        accel_initial_std_m_s2=accel[:INITIAL_SAMPLES].std(axis=0).tolist(),
                        body_to_gravity_world_quaternion_xyzw=q0.tolist(), initial_velocity=[0.,0.,0.],
                        assumptions='Initial 500 samples treated as stationary; initial heading is an arbitrary gauge.',
                        limitation='Not exact FAST-with-update-disabled ablation: native FAST initializes gyro bias to zero, this IMU baseline estimates a fixed bias from the initial window.'),
    integration=dict(orientation='SO(3) exponential of midpoint gyro minus fixed initial bias',
                     translation='Gravity removal; trapezoidal acceleration/velocity integration',
                     accelerometer='Raw m/s^2 normalized once to 9.81, matching native gravity magnitude',
                     gyro='Raw values rad/s, same interpretation as the LIO replay; no old-capture 180/pi factor',
                     timing='Causal live ImuClock timestamps from the existing replay; original receive order',
                     nonpositive_dt=int((dt<=0).sum()), dt_min_s=float(dt.min()), dt_max_s=float(dt.max()),
                     negative_dt_handling='Signed integration steps; no sample rejection, reorder or timestamp repair',
                     ongoing_updates='None: no LiDAR, image, vendor RPY, ZUPT, velocity/position correction or endpoint fitting'),
    comparison=dict(common_start_source_s=float((target[0]-replay['source_start_ns'])/1e9),
                    duration_s=float(seconds[-1]), samples=len(target),
                    alignment='Starting translation and yaw only; no scale/path fit. Both positions at body IMU origin.',
                    input_lio_yaw_rad=lio_yaw, input_imu_yaw_rad=imu_yaw,
                    endpoint_xy_separation_m=float(xy_separation[-1]), endpoint_z_difference_m=float(delta[-1,2]),
                    endpoint_3d_separation_m=float(separation[-1]), checkpoints=checkpoints,
                    lio_xyz_min_m=lio_aligned.min(axis=0).tolist(),lio_xyz_max_m=lio_aligned.max(axis=0).tolist(),
                    imu_xyz_min_m=imu_aligned.min(axis=0).tolist(),imu_xyz_max_m=imu_aligned.max(axis=0).tolist(),
                    caveat='Trajectory disagreement is not absolute error; no external position ground truth.'),
    computation=dict(loop_wall_seconds=loop_wall, loop_cpu_seconds=loop_cpu,
                     mean_us_per_propagated_sample=loop_wall/(n-INITIAL_SAMPLES)*1e6,
                     peak_process_rss_before_plots_mib=integration_rss_mib,
                     caveat='Offline Python computation, excludes parsing/export/plotting; not a 1x live latency/resource benchmark.'),
)
(OUT / 'summary.json').write_text(json.dumps(summary, indent=2)+'\n')

plt.style.use('seaborn-v0_8-whitegrid')
fig, axes = plt.subplots(2, 2, figsize=(12, 9), layout='constrained')
for name, data, color in [('LIO', lio_aligned, '#2364a5'), ('IMU-only', imu_aligned, '#bd4a38')]:
    for axis in axes[0]:
        axis.plot(data[:,0],data[:,1],color=color,label=name,lw=1.5)
        axis.scatter(data[-1,0],data[-1,1],color=color,s=18)
    axes[1,0].plot(seconds,data[:,2],color=color,label=name,lw=1.4)
for axis in axes[0]:
    axis.set_aspect('equal',adjustable='box')
    axis.set(xlabel='X (m)',ylabel='Y (m)')
axes[0,0].set_title('XY: both trajectories at true scale')
low, high = lio_aligned[:,:2].min(axis=0)-10,lio_aligned[:,:2].max(axis=0)+10
axes[0,1].set(xlim=(low[0],high[0]),ylim=(low[1],high[1]),title='XY: zoom to LIO extent (IMU may leave view)')
axes[1,0].set(xlabel='Elapsed from common start (s)',ylabel='Z (m)',title='Height: same metre scale, no endpoint fitting')
axes[1,1].plot(seconds,separation,color='#8d4a66',label='3D separation')
axes[1,1].plot(seconds,xy_separation,color='#b27725',label='XY separation')
axes[1,1].set(xlabel='Elapsed from common start (s)',ylabel='Separation (m)',title='Difference from LIO, not ground-truth error')
for axis in axes.flat:
    axis.legend(frameon=True,facecolor='white',framealpha=.95)
fig.suptitle('720 s capture: LIO versus unaided IMU\nInitial 500-sample calibration; initial-origin/yaw alignment only')
fig.savefig(OUT/'comparison_xy_z.png',dpi=150)
plt.close(fig)

fig,axes=plt.subplots(1,2,figsize=(12,4.8),layout='constrained')
early=seconds<=60
for name,data,color in [('LIO',lio_aligned,'#2364a5'),('IMU-only',imu_aligned,'#bd4a38')]:
    axes[0].plot(data[early,0],data[early,1],color=color,label=name)
    axes[1].plot(seconds[early],data[early,2],color=color,label=name)
axes[0].set_aspect('equal',adjustable='box')
axes[0].set(xlabel='X (m)',ylabel='Y (m)',title='First 60 s: XY')
axes[1].set(xlabel='Elapsed from common start (s)',ylabel='Z (m)',title='First 60 s: Z')
for axis in axes:axis.legend()
fig.savefig(OUT/'comparison_first60s.png',dpi=150)
plt.close(fig)
print(json.dumps({'output':str(OUT),'initialization':summary['initialization'],
                  'comparison':summary['comparison'],'computation':summary['computation']},indent=2),flush=True)
