"""Analyze completed raw-stream LIO+RTAB replay; no ROS, sensors or replay."""
import json
import os
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np
import pandas as pd
from PIL import Image
import yaml

from compare_iterations import stats

OUT = Path(os.environ['LIO_ANALYSIS_OUTPUT'])
raw = json.loads((OUT / 'raw_replay.json').read_text())
start, wall = raw['source_start_ns'], raw['wall_start_mono_ns']
maps = pd.read_csv(OUT / 'online/map.csv')
info = pd.read_csv(OUT / 'online/info.csv')
graph = pd.read_csv(OUT / 'online/graph.csv')
odom = pd.read_csv(OUT / 'backlog/odom.csv', usecols=['source_ns', 'recv_monotonic_ns', 'source_age_s', 'x', 'y', 'z'])
camera = pd.read_csv(OUT / 'rgbd_input.csv')
resources = pd.read_csv(OUT / 'resources.csv')
process_ids = {k: int(v) for k, v in (line.split('=') for line in (OUT / 'pids.txt').read_text().splitlines())}
native = json.loads((OUT / 'native_nav_metrics.json').read_text())
poses = np.loadtxt(OUT / 'localization/optimized_poses.txt')
pose_t = poses[:, 1] - start / 1e9
pose_xyz = poses[:, [6, 10, 14]]
odom_t = (odom.source_ns.to_numpy() - start) / 1e9
lio_at_nodes = np.column_stack([np.interp(pose_t, odom_t, odom[axis]) for axis in ['x', 'y', 'z']])
pose_delta = pose_xyz - lio_at_nodes
log = (OUT / 'system.log').read_text(errors='replace')
cache = pd.DataFrame([dict(re.findall(r'(\w+)=([^\s]+)', line))
                      for line in log.splitlines() if 'ONLINE_NAV stamp=' in line]).astype(float)
cache.to_csv(OUT / 'cache_work.csv', index=False)
final = np.load(OUT / 'online/map_final.npz')
saved = np.array(Image.open(OUT / 'nav_grid.pgm'))
expected = np.flipud(np.where(final['grid'] == 100, 0, np.where(final['grid'] == 0, 254, 205))).astype(np.uint8)
grid_meta = yaml.safe_load((OUT / 'nav_grid.yaml').read_text())


def freshness(table):
    # Independent wall clock keeps exposing lag after the replay /clock stops.
    source = table.source_ns.to_numpy(dtype=np.int64)
    mono = table.mono_ns.to_numpy(dtype=np.int64)
    age = ((mono - wall) - (source - start)) / 1e9
    gaps = np.diff(mono) / 1e9
    return dict(messages=len(table), source_range_s=((source[[0, -1]] - start) / 1e9).tolist(),
                age_wall_based_s=stats(age), receive_gap_s=stats(gaps),
                gaps_over_5s=[dict(gap_s=float(gaps[i]), previous_source_s=float((source[i]-start)/1e9),
                                  next_source_s=float((source[i+1]-start)/1e9))
                              for i in np.flatnonzero(gaps > 5)])


clock = pd.read_csv(OUT / 'online/clock.csv')
lidar_dispatch = pd.read_csv(OUT / 'lidar_sender.csv')
imu_dispatch = pd.read_csv(OUT / 'imu_input.csv', usecols=['receive_ns'])
input_end = max(int(lidar_dispatch.capture_ns.iloc[-1]), int(imu_dispatch.receive_ns.iloc[-1]), int(camera.receive_ns.iloc[-1]))
# The runner intentionally drains for 20 s before sealing. Do not call that
# no-new-input period an online mapping backlog; retain all-publication stats too.
active_clock = clock[clock.source_ns <= input_end]
last = np.searchsorted(maps.mono_ns, active_clock.mono_ns, side='right') - 1
valid = last >= 0
held_age = (active_clock.source_ns.to_numpy()[valid] - maps.source_ns.to_numpy()[last[valid]]) / 1e9
streaming_maps = maps.iloc[:-1]  # Last publication is the explicit finalization service.
roles = ['lio', 'rtab', 'lidar', 'camera', 'replay']
usage = {role: resources[resources.pid == process_ids[role]] for role in roles}
errors = [line for line in log.splitlines() if any(word in line for word in
          ['[ERROR]', '[FATAL]', 'process has died', 'terminate called', 'double free', 'corruption'])]
db = json.loads((OUT / 'db_check.json').read_text())
summary = dict(
    map=freshness(maps), streaming_map=freshness(streaming_maps), rtab=freshness(info), final=native, database=db,
    input_dispatch_span_s=(input_end-start)/1e9,
    first_map_wall_s=float((maps.mono_ns.iloc[0] - wall) / 1e9),
    held_map_age_while_inputs_active_s=stats(held_age),
    loop_info_events=int((info.loop_id > 0).sum()), proximity_info_events=int((info.proximity_id > 0).sum()),
    graph_pose_change_events=int((graph.pose_shift_max_m > .01).sum()),
    raw_frame_pose_difference=dict(xy_m=stats(np.linalg.norm(pose_delta[:, :2], axis=1)),
                                   abs_z_m=stats(np.abs(pose_delta[:, 2])),
                                   interpretation='Native map vs odom frames at node times, no fitted alignment; not ground-truth error.'),
    cache=dict(first_classifications=int(cache.classified.sum()), reclassifications=int(cache.reclassified.sum()),
               fusion_rebuilds=int(cache.rebuilt.sum()), classification_batch_s=stats(cache.classify_s),
               fusion_s=stats(cache.fusion_s), snapshot_s=stats(cache.snapshot_s)),
    last_published_equals_saved=dict(pixels=bool(np.array_equal(saved, expected)),
                                    origin=bool(np.allclose(final['origin'], grid_meta['origin'][:2])),
                                    resolution=bool(np.isclose(float(final['cell_m']), grid_meta['resolution']))),
    camera=dict(framesets=len(camera), rgb=int(camera.rgb_published.sum()), depth=int(camera.depth_published.sum()),
                timing_ms={k: stats(camera[k]) for k in ['schedule_lateness_ms', 'png_load_ms', 'sdk_and_rectify_ms', 'ros_publish_ms']}),
    resources={role: {k: stats(data[k]) for k in ['cpu_percent_one_core', 'rss_mib']} for role, data in usage.items()},
    finalization_call_s=(int((OUT/'finalize_end_ns').read_text())-int((OUT/'drain_end_ns').read_text()))/1e9,
    rtab_errors=errors,
    interpretation='Input/scheduling/continuity/map evidence only; no ground truth or navigation-safety acceptance. Historical LIO-only crop used 10 m, current combined run uses 8 m and an unloaded model; not a single-variable timing comparison.')
(OUT / 'mapping_summary.json').write_text(json.dumps(summary, indent=2) + '\n')

plt.style.use('seaborn-v0_8-whitegrid')
fig, ax = plt.subplots(1, 2, figsize=(13, 5.5), layout='constrained')
ax[0].plot(odom.x, odom.y, lw=1, label='LIO (odom)')
ax[0].plot(pose_xyz[:, 0], pose_xyz[:, 1], lw=1, label='RTAB optimized (map)')
ax[0].scatter([odom.x.iloc[0]], [odom.y.iloc[0]], s=30, color='green', label='LIO start')
ax[0].set(xlabel='X (m)', ylabel='Y (m)', title='XY trajectories; native frames, no fitted alignment')
ax[0].axis('equal'); ax[0].legend()
ax[1].plot(odom_t, odom.z, lw=1, label='LIO (odom)')
ax[1].plot(pose_t, pose_xyz[:, 2], lw=1, label='RTAB optimized (map)')
ax[1].set(xlabel='Source elapsed (s)', ylabel='Z (m)', title='Height; no ground truth')
ax[1].legend()
fig.savefig(OUT / 'mapping_trajectories.png', dpi=165); plt.close(fig)

fig, ax = plt.subplots(3, 1, figsize=(13, 10), layout='constrained')
ax[0].plot(odom_t, odom.source_age_s*1000, lw=.8, label='LIO source age')
ax[0].axhline(100, color='grey', ls='--', label='100 ms')
ax[0].set(ylabel='LIO age (ms)', xlabel='Source elapsed (s)'); ax[0].legend()
for table, label in [(info, 'RTAB info'), (streaming_maps, 'Formal map publication')]:
    age=((table.mono_ns-wall)-(table.source_ns-start))/1e9
    ax[1].plot((table.mono_ns-wall)/1e9, age, lw=.8, label=label)
ax[1].plot((active_clock.mono_ns.to_numpy()[valid]-wall)/1e9, held_age, lw=.7, alpha=.6, label='Last displayed map age (active input)')
ax[1].set(ylabel='Age (s)', xlabel='Wall elapsed (s)'); ax[1].legend()
ax[2].plot((maps.source_ns-start)/1e9, maps.free*.09, label='Free')
ax[2].plot((maps.source_ns-start)/1e9, maps.occupied*.09, label='Occupied')
ax[2].set(xlabel='Map source elapsed (s)', ylabel='Area (m²)', title='Formal 0.3 m grid growth')
ax[2].legend()
fig.savefig(OUT / 'mapping_freshness.png', dpi=165); plt.close(fig)

fig, ax = plt.subplots(2, 1, figsize=(13, 7), sharex=True, layout='constrained')
for role, data in usage.items():
    ax[0].plot(data.elapsed_s, data.cpu_percent_one_core, lw=.85, label=role)
    ax[1].plot(data.elapsed_s, data.rss_mib/1024, lw=.85, label=role)
ax[0].set(ylabel='CPU (% of one core)', title='Observed process resources; 4 OMP threads, not 4-core CPU affinity')
ax[0].legend(ncols=5); ax[1].set(xlabel='Runner wall elapsed (s)', ylabel='RSS (GiB)')
fig.savefig(OUT / 'mapping_resources.png', dpi=165); plt.close(fig)

snapshots = sorted((OUT / 'online').glob('map_[0-9]*s.npz'))
chosen = [snapshots[i] for i in np.linspace(0,len(snapshots)-1,5).astype(int)] + [OUT/'online/map_final.npz']
origin = final['origin']; cell = float(final['cell_m']); height,width=final['grid'].shape
extent=[origin[0],origin[0]+width*cell,origin[1],origin[1]+height*cell]
fig, axes=plt.subplots(2,3,figsize=(15,10),layout='constrained')
for ax,path in zip(axes.flat,chosen):
    snap=np.load(path); grid=snap['grid']; x,y=snap['origin']; cell=float(snap['cell_m']); h,w=grid.shape
    display=np.where(grid==0,1,np.where(grid==100,2,0))
    ax.imshow(display,origin='lower',extent=[x,x+w*cell,y,y+h*cell],interpolation='nearest',
              cmap=ListedColormap(['#b9c1c8','#ffffff','#26333d']),vmin=0,vmax=2)
    ax.set(xlim=extent[:2],ylim=extent[2:],xlabel='Map X (m)',ylabel='Map Y (m)',
           title=f"Source {(int(snap['source_ns'])-start)/1e9:.1f} s | Free {(grid==0).sum()*.09:.0f} m²")
    ax.set_aspect('equal'); ax.grid(False); ax.set_facecolor('#b9c1c8')
axes.flat[-1].plot(pose_xyz[:,0],pose_xyz[:,1],lw=.7,color='#d98526')
fig.suptitle('Online formal grid: white free / dark occupied / grey unknown; final graph in orange')
fig.savefig(OUT/'map_evolution.png',dpi=165);plt.close(fig)
print(json.dumps({k:v for k,v in summary.items() if k not in ['final','rtab_errors']},indent=2))
