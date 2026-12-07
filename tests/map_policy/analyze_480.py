"""One 480s LRU run versus two retained references; no replay or refitting."""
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
ROOT = PROJECT / 'tests/output/map_policy/480s_lru60000/1x_failure'
REFERENCE = PROJECT / 'maps/lite3_480s_b/localization'
INTERRUPTED = True  # Closed 1x failure; set false only for a completed future run.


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
    'status':'interrupted partial failure' if INTERRUPTED else 'completed',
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
    'interpretation':'One new LRU-only run versus two retained references, not a new RTAB run. Differences are not ground truth. One C0 from old raw/reference graph applies to both old and new LIO; no full-trajectory fitting. Root cap is not all octree nodes, points, or a memory limit. Dynamic point budget60000/source-s is unrelated to root cap60000.'}
(ROOT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')

new_visible=new_map.copy()
new_visible[np.r_[False,np.diff(new[:,0])>0.15],1:]=np.nan
fig,axes=plt.subplots(3,2,figsize=(15,13),constrained_layout=True)
for poses,label,color in ((old_map,'Retained raw LIO','#2368ae'),(new_visible,'New LRU60000:1082 poses,38 missing scans','#9b45ae'),(graph_anchor,'Retained RTAB fixed graph','#26804d')):
    axes[0,0].plot(poses[:,1],poses[:,2],label=label,color=color,lw=1)
    axes[0,1].plot(poses[:,0]-anchor,poses[:,3],label=label,color=color,lw=1)
for rows,label,color in ((raw_rows,'vs retained raw LIO','#2368ae'),(graph_rows,'vs retained fixed graph','#26804d')):
    axes[1,0].plot(rows[:,0]-anchor,rows[:,1],label=label,color=color,lw=1)
    axes[1,1].plot(rows[:,0]-anchor,rows[:,2],label=label,color=color,lw=1)
t=np.array([r['stamp'] for r in frames])-anchor
axes[2,0].plot(t,[r['total_ms'] for r in frames],label='handleLIO total',lw=.6)
axes[2,0].plot(t,[r['cleanup_ms'] for r in frames],label='cleanup',lw=.8)
axes[2,0].axhline(100,color='black',ls=':',lw=1)
axes[2,1].plot(t,[r['roots_after'] for r in frames],label='frame-end root count',color='#9b45ae')
axes[2,1].plot(t,[r['roots_before'] for r in frames],label='pre-cleanup root count',alpha=.4,color='#c06432')
axes[2,1].axhline(60000,color='black',ls=':',label='root cap60000')
titles=('FAILED PARTIAL: retained references and emitted LIO segment (not truth)','Vertical paths in one constant anchored map frame','New LRU XY disagreement','New LRU signed Z disagreement','Single-run frame time and cleanup','Root voxels, not total nodes or memory')
for ax,title,y in zip(axes.flat,titles,('Y (m)','Z (m)','XY (m)','Delta Z (m)','Milliseconds','Root count')):
    ax.set(title=title,xlabel='X (m)' if ax is axes[0,0] else 'Source seconds from reference anchor',ylabel=y);ax.grid(alpha=.25);ax.legend(fontsize=8)
axes[0,0].set_aspect('equal',adjustable='datalim');fig.savefig(ROOT/'comparison.png',dpi=180);plt.close(fig)
fig,ax=plt.subplots(figsize=(12,4),constrained_layout=True)
wall=np.array([int(r['wall_ns']) for r in process],dtype=np.int64)
ax.plot((wall-wall[0])/1e9,[float(r['rss_kib'])/1024 for r in process]);ax.set(title='FAILED PARTIAL: LRU60000 LIO PID resident memory',xlabel='Wall seconds from first process sample',ylabel='RSS (MiB)');ax.grid(alpha=.25)
fig.savefig(ROOT/'rss.png',dpi=180);plt.close(fig)
# Closed-failure diagnostic: separate load growth before losses from the gapped tail.
first_missing = summary['source_support']['missing_internal'][0]
cut = starts[first_missing]/1e9
diagnosis = {}
for label,lo,hi in (('first_30s',new[0,0],new[0,0]+30),('30_to_80s',new[0,0]+30,new[0,0]+80),('80s_to_firstmissing',new[0,0]+80,cut),('after_firstmissing',cut,float('inf'))):
    selected=[r for r in frames if lo<=r['stamp']<hi]
    ages=[float(r['source_age_s']) for r in odom if lo<=int(r['source_ns'])/1e9<hi]
    diagnosis[label]={'frames':len(selected),'stage_ms':{k:stats([r[k] for r in selected]) for k in ('total_ms','core_ms','icp_ms','map_ms','cleanup_ms')},
        'kept':stats([r['kept'] for r in selected]),'dt_s':stats([r['dt'] for r in selected]),'candidate_rate_sumN_sumdt':sum(r['kept'] for r in selected)/sum(r['dt'] for r in selected),
        'leaf_min':min(r['leaf'] for r in selected),'leaf_max':max(r['leaf'] for r in selected),'leaf_at_max_fraction':sum(r['leaf']>=.499999 for r in selected)/len(selected),'source_age_s':stats(ages)}
jump_index=next(i for i,l in enumerate(lines) if 'imu time stamp Jumps' in l)
diagnosis['timeline']={'firstmissing_index':first_missing,'firstmissing_interval_start_s':cut,'seconds_after_first_frame':cut-new[0,0],
    'first_jump':lines[jump_index],'last_native_frame_before_first_jump':next(l for l in lines[:jump_index][::-1] if '[LIO_FRAME]' in l),
    'first_root_cap_s':min(r['stamp'] for r in maps.values() if r['erased']>0)}
(ROOT/'failure_diagnosis.json').write_text(json.dumps(diagnosis,indent=2)+'\n')
fig,axes=plt.subplots(4,1,figsize=(13,12),sharex=True,constrained_layout=True)
for k in ('total_ms','core_ms','icp_ms','map_ms','cleanup_ms'):axes[0].plot(t,[r[k] for r in frames],label=k,lw=.8)
axes[0].axhline(100,color='black',ls=':');axes[0].set(ylabel='Milliseconds',title='FAILED PARTIAL: rising core load precedes scan loss; cleanup is not the sole cost')
axes[1].plot(t,[r['kept']/r['dt'] for r in frames],label='kept / source dt',lw=.8);axes[1].axhline(60000,color='black',ls=':',label='soft target60000 points/source-s');axes[1].set(ylabel='Points / source-s')
axes[2].plot(t,[r['leaf'] for r in frames],label='adaptive leaf');axes[2].axhline(.5,color='black',ls=':',label='max leaf0.5m');axes[2].set(ylabel='Leaf (m)')
axes[3].plot(new[:,0]-anchor,[float(r['source_age_s']) for r in odom],label='latest received clock minus source');axes[3].set(ylabel='Source age (s)',xlabel='Source seconds from retained-reference anchor')
for ax in axes:ax.axvline(cut-anchor,color='red',ls='--',label='first missing scan');ax.grid(alpha=.25);ax.legend(fontsize=8)
fig.savefig(ROOT/'failure_load.png',dpi=180);plt.close(fig)
print(json.dumps(summary,indent=2))
