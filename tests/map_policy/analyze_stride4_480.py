"""480s stride4 + adaptive + LRU60000 versus retained B references; no replay/refitting."""
import csv
import json
import re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

PROJECT = Path(__file__).parents[2]
ROOT = PROJECT / 'tests/output/map_policy/480s_stride4'
REFERENCE = PROJECT / 'maps/lite3_480s_b/localization'
INTERRUPTED = False  # Player completion is distinct from complete source coverage.


def stats(values):
    a = np.asarray(values, dtype=float)
    return dict(count=len(a), p50=float(np.median(a)), p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)), max=float(a.max()),
                gt100=int(sum(a>100)), gt200=int(sum(a>200)), gt300=int(sum(a>300)))


def interpolate(poses, stamps):
    xyz = np.column_stack([np.interp(stamps, poses[:,0], poses[:,i]) for i in (1,2,3)])
    rotations = Slerp(poses[:,0], Rotation.from_quat(poses[:,4:8]))(stamps)
    return xyz, rotations


def disagreement(a_xyz, a_rot, b_xyz, b_rot, stamps):
    delta = a_xyz-b_xyz
    yaw_a = np.arctan2(a_rot.as_matrix()[:,1,0],a_rot.as_matrix()[:,0,0])
    yaw_b = np.arctan2(b_rot.as_matrix()[:,1,0],b_rot.as_matrix()[:,0,0])
    yaw = np.degrees(abs(np.arctan2(np.sin(yaw_a-yaw_b),np.cos(yaw_a-yaw_b))))
    rows = np.column_stack([stamps,np.linalg.norm(delta[:,:2],axis=1),delta[:,2],abs(delta[:,2]),yaw])
    return rows, {k:stats(rows[:,i]) for i,k in enumerate(('stamp','xy_m','dz_m','absolute_z_m','absolute_yaw_deg')) if i}


# Native frame and map diagnostics share scan-end stamps, not receive times.
frames, maps, adaptive = [], {}, {}
lines = (ROOT/'lio.log').read_text().splitlines()
for line in lines:
    if any(tag in line for tag in ('[LIO_FRAME]','[LIO_MAP]','[LIO_ADAPTIVE]')):
        values = {k:(float(v) if re.fullmatch(r'[\d.eE+\-]+',v) else v)
                  for k,v in re.findall(r'(\w+)=([^\s,]+)',line)}
        if '[LIO_MAP]' in line: maps[values['stamp']] = values
        elif '[LIO_ADAPTIVE]' in line: adaptive[values['stamp']] = values
        else: frames.append(values)
for row in frames:
    for extra in (maps[row['stamp']],adaptive[row['stamp']]):
        row.update({k:v for k,v in extra.items() if k!='stamp'})
keys = sorted(set().union(*(r.keys() for r in frames)))
with (ROOT/'frames.csv').open('w',newline='') as stream:
    w=csv.DictWriter(stream,keys);w.writeheader();w.writerows(frames)
odom = list(csv.DictReader((ROOT/'odom.csv').open()))
new = np.array([[int(r['source_ns'])/1e9]+[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw')] for r in odom])
old = np.array(json.loads((REFERENCE/'odometry.json').read_text()))
graph_doc=json.loads((REFERENCE/'optimized_poses.json').read_text())
nodes=sorted(graph_doc['nodes'],key=lambda r:r['stamp'])
graph_t=np.array([r['stamp'] for r in nodes])
graph_T=np.array([r['map_from_base_link'] for r in nodes])
graph_xyz=graph_T[:,:3,3]; graph_rot=Rotation.from_matrix(graph_T[:,:3,:3])

# Map both LIO paths with one constant transform, derived only from the old reference.
anchor = max(old[0,0],graph_t[0])
old_xyz0,old_rot0=interpolate(old,np.array([anchor]))
graph_anchor=np.column_stack([graph_t,graph_xyz,graph_rot.as_quat()])
gx0,gr0=interpolate(graph_anchor,np.array([anchor]))
Crot=gr0[0]*old_rot0[0].inv(); Ct=gx0[0]-Crot.apply(old_xyz0[0])
C0=np.eye(4);C0[:3,:3]=Crot.as_matrix();C0[:3,3]=Ct
new_map=new.copy();old_map=old.copy()
for source,dest in ((new,new_map),(old,old_map)):
    dest[:,1:4]=Crot.apply(source[:,1:4])+Ct
    dest[:,4:8]=(Crot*Rotation.from_quat(source[:,4:8])).as_quat()

# JSON reference stamps have floating-second precision: pair by original source scan interval.
scans=list(csv.DictReader((PROJECT/'tests/output/lite3_480s_input/decoded/scans.csv').open()))
starts=np.array([int(r['start_utc_ns']) for r in scans],dtype=np.int64)
ends=np.array([int(r['end_utc_ns']) for r in scans],dtype=np.int64)
new_ns=np.array([int(r['source_ns']) for r in odom],dtype=np.int64)
new_idx=np.searchsorted(ends,new_ns)
old_ns=np.rint(old[:,0]*1e9).astype(np.int64);old_idx=np.searchsorted(ends,old_ns)
new_valid=(new_idx<len(scans)) & (new_ns>=starts[np.minimum(new_idx,len(scans)-1)])
old_valid=(old_idx<len(scans)) & (old_ns>=starts[np.minimum(old_idx,len(scans)-1)])
new_by={int(i):j for j,i in enumerate(new_idx) if new_valid[j]}
old_by={int(i):j for j,i in enumerate(old_idx) if old_valid[j]}
common=sorted(new_by.keys() & old_by.keys());ni=[new_by[i] for i in common];oi=[old_by[i] for i in common]
raw_rows,raw_stats=disagreement(new_map[ni,1:4],Rotation.from_quat(new_map[ni,4:8]),old_map[oi,1:4],Rotation.from_quat(old_map[oi,4:8]),new[ni,0])
right=np.searchsorted(new[:,0],graph_t).clip(1,len(new)-1)
mask=(graph_t>=new[0,0]) & (graph_t<=new[-1,0]) & ((new[right,0]-new[right-1,0])<0.15)
nx,nr=interpolate(new_map,graph_t[mask])
graph_rows,graph_stats=disagreement(nx,nr,graph_xyz[mask],graph_rot[mask],graph_t[mask])
for name,rows in (('vs_old_raw',raw_rows),('vs_fixed_graph',graph_rows)):
    np.savetxt(ROOT/(name+'.csv'),rows,delimiter=',',header='stamp,xy_m,dz_m,absolute_z_m,absolute_yaw_deg',comments='')
active=[r for r in maps.values() if r['erased']>0]
process=list(csv.DictReader((ROOT/'process.csv').open()))
supported=sorted(new_by)
summary={'source_support':{'odom_count':len(new),'native_frames':len(frames),'first_last_index':[supported[0],supported[-1]],
    'unsupported':int(sum(~new_valid)),'duplicate_scan_matches':int(sum(new_valid)-len(new_by)),
    'missing_internal':sorted(set(range(supported[0],supported[-1]+1))-set(supported)),
    'missing_prefix':list(range(supported[0])),'missing_tail':list(range(supported[-1]+1,len(scans)))},
    'status':'interrupted' if INTERRUPTED else 'player completed; source coverage reported separately',
    'player_exit_code':None if INTERRUPTED else int((ROOT/'player_exit_code.txt').read_text()),
    'warnings':{key:sum(key in line.lower() for line in lines) for key in ('jump','loopback','loop back')},
    'stage_ms':{k:stats([r[k] for r in frames]) for k in ('total_ms','core_ms','downsample_ms','icp_ms','map_ms','cleanup_ms')},
    'active_cleanup':{'frames':len(active),'cleanup_ms':stats([r['cleanup_ms'] for r in active]),'erased':stats([r['erased'] for r in active])},
    'roots':{'capacity':60000,'roots_after':stats([r['roots_after'] for r in maps.values()]),'roots_before':stats([r['roots_before'] for r in maps.values()]),
        'frame_end_over_cap':sum(r['roots_after']>60000 for r in maps.values()),'pre_cleanup_over_cap_frames':sum(r['roots_before']>60000 for r in maps.values()),
        'max_pre_cleanup_excess':max(r['roots_before']-60000 for r in maps.values()),'erased_total':sum(r['erased'] for r in maps.values()),
        'first_eviction_source_stamp_s':min(r['stamp'] for r in active)},
    'rss_mib':stats([float(r['rss_kib'])/1024 for r in process]),'cpu_percent':stats([r['cpu_percent'] for r in process]),
    'source_age_s':stats([r['source_age_s'] for r in odom if int(r['latest_clock_ns'])]),
    'candidate_points_per_source_s':sum(r['kept'] for r in frames)/sum(r['dt'] for r in frames),
    'reference_raw':{'file':str(REFERENCE/'odometry.json'),'poses':len(old),'paired_source_scans':len(common),'stats':raw_stats,
        'method':'same original decoded source scan interval/index; old JSON stamps are float seconds, not exact nanoseconds',
        'max_pair_stamp_difference_s':float(max(abs(new[ni,0]-old[oi,0]))),'first_pair_delta_xyz_m':(new_map[ni[0],1:4]-old_map[oi[0],1:4]).tolist()},
    'reference_graph':{'file':str(REFERENCE/'optimized_poses.json'),'nodes':len(nodes),'paired_nodes':int(sum(mask)),
        'method':'linear position interpolation + quaternion SLERP at graph node stamps; common support only; no extrapolation or interpolation across >0.15s output gaps','stats':graph_stats},
    'constant_map_from_old_odom':C0.tolist(),'anchor_stamp':float(anchor),
    'interpretation':'One new stride4 + adaptive + LRU60000 LIO-only run versus two retained B references, not a new RTAB run. Differences are not ground truth. One C0 from old raw/reference graph applies to both old and new LIO; no full-trajectory fitting. Root cap is not all octree nodes, points, or a memory limit. Dynamic point budget60000/source-s is unrelated to root cap60000.'}
# Retained raw-to-graph disagreement shows the correction already present in B.
old_right=np.searchsorted(old[:,0],graph_t).clip(1,len(old)-1)
old_mask=(graph_t>=old[0,0]) & (graph_t<=old[-1,0]) & ((old[old_right,0]-old[old_right-1,0])<0.15)
ox,orr=interpolate(old_map,graph_t[old_mask])
old_graph_rows,old_graph_stats=disagreement(ox,orr,graph_xyz[old_mask],graph_rot[old_mask],graph_t[old_mask])
np.savetxt(ROOT/'old_raw_vs_fixed_graph.csv',old_graph_rows,delimiter=',',header='stamp,xy_m,dz_m,absolute_z_m,absolute_yaw_deg',comments='')
summary['old_raw_vs_fixed_graph']={'paired_nodes':int(sum(old_mask)),'stats':old_graph_stats,'interpretation':'B raw versus its retained optimized graph, not truth; one C0, no full-path fit'}
np.savetxt(ROOT/'paired_source_scans.csv',np.column_stack([common,new[ni,0],old[oi,0],new[ni,0]-old[oi,0]]),delimiter=',',header='scan_index,new_stamp,old_stamp,new_minus_old_stamp_s',comments='')

# Timers describe their actual boundaries; native handleLIO is not end-to-end latency.
play_start=int((ROOT/'play_start_wall_ns.txt').read_text());play_end=int((ROOT/'play_end_wall_ns.txt').read_text())
drain_end=int((ROOT/'drain_end_wall_ns.txt').read_text())
summary['wall_timing']={'player_wall_s':(play_end-play_start)/1e9,'post_player_drain_wall_s':(drain_end-play_end)/1e9,
    'player_plus_drain_wall_s':(drain_end-play_start)/1e9,'definition':'Local wall timestamps immediately around player wait and post-player drain; excludes preceding initialization and later cleanup',
    'native_total_ms_definition':'Instrumented handleLIO duration, not sensor-to-output or full end-to-end latency'}
if (ROOT/'run_start_wall_ns.txt').exists() and (ROOT/'run_end_wall_ns.txt').exists():
    run_start=int((ROOT/'run_start_wall_ns.txt').read_text());run_end=int((ROOT/'run_end_wall_ns.txt').read_text())
    summary['wall_timing'].update(runner_observed_total_wall_s=(run_end-run_start)/1e9,pre_player_wall_s=(play_start-run_start)/1e9,post_drain_cleanup_wall_s=(run_end-drain_end)/1e9,runner_total_definition='run_start to run_end files: runner-observed initialization, player, drain and cleanup; excludes SSH/upload/download')
peak_age=max((r for r in odom if int(r['latest_clock_ns'])),key=lambda r:float(r['source_age_s']))
summary['peak_source_age']={'value_s':float(peak_age['source_age_s']),'source_stamp_s':int(peak_age['source_ns'])/1e9,
    'definition':'Latest simulated /clock received by probe minus emitted odometry source stamp; not wall sensor-to-output latency'}
summary['stage_peak_source']={k:{'source_stamp_s':max(frames,key=lambda r:r[k])['stamp'],'seconds_from_reference_anchor':max(frames,key=lambda r:r[k])['stamp']-anchor,'value_ms':max(r[k] for r in frames)} for k in summary['stage_ms']}
summary['source_windows_note']='First three windows cover the earlier stride2 failure era; only same-configuration stride2/stride4 common prefixes isolate stride. Retained B 0.25x uses fixed spatial sampling and spatial sliding: complete B-vs-new trajectory differences do not isolate stride.'
summary['stats_threshold_note']='Generic gt100/gt200/gt300 are raw numeric thresholds; only stage_ms interprets them as >100/200/300 milliseconds, not metre/second/root-count timeout thresholds.'
summary['source_windows']={}
for label,lo,hi in (('0_to_30s',0,30),('30_to_80s',30,80),('80_to_102s',80,102),('102_to_240s',102,240),('240_to_480s',240,480)):
    selected=[r for r in frames if lo<=r['stamp']-anchor<hi]
    ages=[float(r['source_age_s']) for r in odom if lo<=int(r['source_ns'])/1e9-anchor<hi]
    summary['source_windows'][label]={'frames':len(selected),'bounds_seconds_from_reference_anchor':[lo,hi],
        'stage_ms':{k:stats([r[k] for r in selected]) for k in summary['stage_ms']},'candidate_points_per_source_s':sum(r['kept'] for r in selected)/sum(r['dt'] for r in selected),'source_age_s':stats(ages)}
(ROOT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')

new_visible=new_map.copy()
new_visible[np.r_[False,np.diff(new[:,0])>0.15],1:]=np.nan
fig,axes=plt.subplots(3,2,figsize=(15,13),constrained_layout=True)
for poses,label,color in ((old_map,'Retained raw LIO','#2368ae'),(new_visible,'New stride4 + adaptive + LRU60000','#9b45ae'),(graph_anchor,'Retained RTAB fixed graph','#26804d')):
    axes[0,0].plot(poses[:,1],poses[:,2],label=label,color=color,lw=1)
    axes[0,1].plot(poses[:,0]-anchor,poses[:,3],label=label,color=color,lw=1)
for rows,label,color in ((raw_rows,'new vs B raw','#2368ae'),(graph_rows,'new vs B fixed graph','#26804d'),(old_graph_rows,'B raw vs B fixed graph','#c47b20')):
    axes[1,0].plot(rows[:,0]-anchor,rows[:,1],label=label,color=color,lw=1)
    axes[1,1].plot(rows[:,0]-anchor,rows[:,2],label=label,color=color,lw=1)
t=np.array([r['stamp'] for r in frames])-anchor
axes[2,0].plot(t,[r['total_ms'] for r in frames],label='handleLIO total',lw=.6)
axes[2,0].plot(t,[r['cleanup_ms'] for r in frames],label='cleanup',lw=.8)
axes[2,0].axhline(100,color='black',ls=':',lw=1)
axes[2,1].plot(t,[r['roots_after'] for r in frames],label='frame-end root count',color='#9b45ae')
axes[2,1].plot(t,[r['roots_before'] for r in frames],label='pre-cleanup root count',alpha=.4,color='#c06432')
axes[2,1].axhline(60000,color='black',ls=':',label='root cap60000')
titles=('Retained B references and new stride4 LIO (not truth)','Vertical paths in one constant anchored map frame','Stride4 LIO XY disagreement','Stride4 LIO signed Z disagreement','Single-run frame time and cleanup','Root voxels, not total nodes or memory')
for ax,title,y in zip(axes.flat,titles,('Y (m)','Z (m)','XY (m)','Delta Z (m)','Milliseconds','Root count')):
    ax.set(title=title,xlabel='X (m)' if ax is axes[0,0] else 'Source seconds from reference anchor',ylabel=y);ax.grid(alpha=.25);ax.legend(fontsize=8)
axes[0,0].set_aspect('equal',adjustable='datalim');fig.savefig(ROOT/'comparison.png',dpi=180);plt.close(fig)
fig,ax=plt.subplots(figsize=(12,4),constrained_layout=True)
wall=np.array([int(r['wall_ns']) for r in process],dtype=np.int64)
ax.plot((wall-wall[0])/1e9,[float(r['rss_kib'])/1024 for r in process]);ax.set(title='Stride4 + adaptive + LRU60000: LIO PID resident memory',xlabel='Wall seconds from first process sample',ylabel='RSS (MiB)');ax.grid(alpha=.25)
fig.savefig(ROOT/'rss.png',dpi=180);plt.close(fig)

# A separate full-size top view preserves geometry without performance panels squeezing it.
fig,ax=plt.subplots(figsize=(12,10),constrained_layout=True)
for poses,label,color in ((old_map,'B raw LIO, original 0.25x','#2368ae'),(graph_anchor,'B RTAB fixed graph:13 visual +8 proximity','#26804d'),(new_visible,'New stride4 + adaptive + LRU60000,1x','#9b45ae')):
    ax.plot(poses[:,1],poses[:,2],label=label,color=color,lw=1)
    ax.scatter(poses[0,1],poses[0,2],s=30,color=color,marker='o')
    ax.scatter(poses[-1,1],poses[-1,2],s=40,color=color,marker='x')
ax.set(title='Three trajectories: one constant C0, no full-path fitting, not ground truth',xlabel='X (m)',ylabel='Y (m)')
ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.25);ax.legend();fig.savefig(ROOT/'three_trajectories_xy.png',dpi=180);plt.close(fig)
contract=json.loads((PROJECT/'tests/output/map_policy/480s_lru60000/reference_contract.json').read_text())
contract.update(new_run_playback_rate=1.0,new_run_status=summary['status'],new_run_configuration='stride4 + adaptive60000/source-s leaf0.1-0.5m + LRU60000',constant_map_from_old_odom=C0.tolist(),anchor_stamp=float(anchor))
(ROOT/'reference_contract.json').write_text(json.dumps(contract,indent=2)+'\n')
print(json.dumps(summary,indent=2))
