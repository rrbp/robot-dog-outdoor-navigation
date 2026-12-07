"""Diagnose the stopped full-pipeline prefix against retained stride4 LIO-only; no replay/map export."""
import csv
import json
import re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

PROJECT=Path(__file__).parents[2]
ROOT=PROJECT/'runs/mapping/480s_stride4'
PURE=PROJECT/'tests/output/map_policy/480s_stride4'


def frames(path):
    rows={};current=None
    for line in path.read_text().splitlines():
        if any(tag in line for tag in ('[LIO_ADAPTIVE]','[LIO_FRAME]','[LIO_MAP]')):
            values={k:float(v) for k,v in re.findall(r'(\w+)=([\d.eE+\-]+)',line)}
            stamp=values['stamp'];row=rows.setdefault(stamp,{'stamp':stamp,'iterations':0})
            row.update(values)
            if '[LIO_ADAPTIVE]' in line:current=stamp
        if 'Raw feature num:' in line:rows[current]['iterations']+=1
    return {k:v for k,v in rows.items() if 'total_ms' in v}


def stats(values):
    values=np.array(values,dtype=float)
    return dict(zip(('p50','p95','max'),map(float,np.percentile(values,[50,95,100]))))


pure=frames(PURE/'lio.log');full=frames(ROOT/'lio.log')
common=sorted(pure.keys()&full.keys())
same=[t for t in common if all(pure[t][k]==full[t][k] for k in ('input','kept','leaf','iterations'))]
summary={'status':'Incomplete native IMU-latched prefix, not a completed map or accuracy comparison',
    'matched_source_frames':len(common),'identical_input_kept_leaf_iterations_frames':len(same),
    'field_differences':{k:sum(pure[t][k]!=full[t][k] for t in common) for k in ('input','kept','leaf','iterations')},
    'common_source_span_s':common[-1]-common[0], 'stage_ms':{}}
for key in ('total_ms','core_ms','downsample_ms','icp_ms','map_ms','cleanup_ms'):
    summary['stage_ms'][key]={'all_matched':{'pure':stats([pure[t][key] for t in common]),'full':stats([full[t][key] for t in common])},
        'identical_workload':{'pure':stats([pure[t][key] for t in same]),'full':stats([full[t][key] for t in same])}}
rows=list(csv.DictReader((ROOT/'odom.csv').open()))
stamps=np.array([int(r['source_ns'])/1e9 for r in rows]);age=np.array([float(r['source_age_s']) for r in rows])
clock_started=np.array([int(r['latest_clock_ns'])>0 for r in rows])
scans=list(csv.DictReader((PROJECT/'tests/output/lite3_480s_input/decoded/scans.csv').open()))
ends=np.array([int(r['end_utc_ns']) for r in scans]);starts=np.array([int(r['start_utc_ns']) for r in scans])
ns=np.array([int(r['source_ns']) for r in rows]);indices=np.searchsorted(ends,ns)
summary['source_scan_support']={'first_last_index':[int(indices[0]),int(indices[-1])],
    'interval_matched':int(sum(ns>=starts[indices])),'unique_scans':len(set(indices)),
    'internal_missing':[i for i in range(int(indices[0]),int(indices[-1])+1) if i not in set(indices)]}
summary['source_age_s']=stats(age[clock_started])
summary['age_rows_before_first_clock_excluded']=int(sum(~clock_started))
summary['first_age_crossing']={str(limit):{'source_seconds_from_first_native':float(stamps[np.flatnonzero(age>limit)[0]]-stamps[0]),
    'age_s':float(age[np.flatnonzero(age>limit)[0]])} for limit in (.1,.5,1,5,10)}
# Native ROS wrapper logs retain update costs even though final Info JSON was not flushed.
timings=[];intermediate=False
for line in (ROOT/'system.log').read_text().splitlines():
    if 'Intermediate node added' in line:intermediate=True
    found=re.search(r'rtabmap \((\d+)\):.*Conversion=([\d.]+)s, RTAB-Map=([\d.]+)s, Maps update=([\d.]+)s pub=([\d.]+)s delay=([\d.]+)s',line)
    if found:
        timings.append([int(found[1]),int(intermediate)]+[float(found[k]) for k in range(2,7)])
        intermediate=False
with (ROOT/'prefix_rtab_timings.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['node_id','intermediate','conversion_s','native_update_s','maps_update_s','publish_s','delay_s']);writer.writerows(timings)
timings=np.array(timings)
summary['rtab_log_timings']={'updates':len(timings), 'normal_count':int(sum(timings[:,1]==0)),'intermediate_count':int(sum(timings[:,1]==1))}
for kind,mask in [('all',np.ones(len(timings),dtype=bool)),('normal',timings[:,1]==0),('intermediate',timings[:,1]==1)]:
    summary['rtab_log_timings'][kind]={key:stats(timings[mask,i]) for i,key in enumerate(('node_id','intermediate','conversion_s','native_update_s','maps_update_s','publish_s','delay_s')) if i>=2}
db=json.loads((ROOT/'prefix_db_inventory.json').read_text());nodes=db['nodes']
summary['prefix_database']={'nodes':len(nodes),'normal':sum(n['weight']>=0 for n in nodes),'intermediate':sum(n['weight']<0 for n in nodes),
    'payloads':db['payloads'],'directed_links':db['directed_links'],'unique_links_by_type':{str(k):sum(l[2]==k for l in db['unique_links']) for k in sorted({l[2] for l in db['unique_links']})}}
node_times=np.array([n['stamp'] for n in nodes]);normal_times=np.array([n['stamp'] for n in nodes if n['weight']>=0])
summary['prefix_database']['all_node_source_interval_s']=stats(np.diff(node_times))
summary['prefix_database']['normal_node_source_interval_s']=stats(np.diff(normal_times))
summary['prefix_database']['source_span_s']=float(node_times[-1]-node_times[0])
summary['prefix_database']['effective_saved_nodes_per_source_second']=(len(nodes)-1)/(node_times[-1]-node_times[0])
summary['limitations']=['No final Info JSON: event counts, native Info statistics and synchronization wait cannot be reconstructed from missing messages.',
    'Wrapper Conversion and RTAB-Map times are measured stages, not callback sync-queue waiting time.',
    'Same workload cost increases establish concurrent full-pipeline execution was slower, not the exact CPU/thermal/memory/scheduling cause.',
    'Best-effort probe cloud counts do not establish loss-free transport or identify the native IMU loss layer.']
with (ROOT/'prefix_stage_pairs.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['source_stamp','same_input_kept_leaf_iterations','pure_total_ms','full_total_ms','pure_icp_ms','full_icp_ms','pure_map_ms','full_map_ms'])
    writer.writerows([t,int(t in set(same)),pure[t]['total_ms'],full[t]['total_ms'],pure[t]['icp_ms'],full[t]['icp_ms'],pure[t]['map_ms'],full[t]['map_ms']] for t in common)
fig,axes=plt.subplots(3,1,figsize=(13,10),sharex=True)
x=np.array(common)-common[0]
for key,label in [('total_ms','total'),('icp_ms','ICP'),('map_ms','map update')]:
    axes[0].plot(x,[pure[t][key] for t in common],label='LIO-only '+label,alpha=.6,linewidth=.7)
    axes[0].plot(x,[full[t][key] for t in common],label='Full '+label,alpha=.8,linewidth=.7)
axes[0].axhline(100,color='black',linestyle=':',linewidth=.8);axes[0].set(ylabel='Native stage cost (ms)',title='Failed full-pipeline prefix: same source scans, not full-map comparison')
axes[1].plot(stamps[clock_started]-stamps[0],age[clock_started],label='Full clock-source age (after first clock)');axes[1].set(ylabel='Probe age (s)')
lookup={n['id']:n['stamp'] for n in nodes}
tx=np.array([lookup[int(n)] for n in timings[:,0]])-stamps[0]
axes[2].plot(tx,timings[:,3],label='Native RTAB update (s)');axes[2].plot(tx,timings[:,2],label='Conversion (s)');axes[2].plot(tx,timings[:,6],label='Wrapper delay (s)')
axes[2].set(xlabel='Source seconds from first native LIO output',ylabel='RTAB logged seconds')
for ax in axes:ax.grid(alpha=.2);ax.legend(ncol=3)
fig.tight_layout();fig.savefig(ROOT/'failure_prefix_diagnosis.png',dpi=180);plt.close(fig)
(ROOT/'failure_prefix_diagnosis.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
