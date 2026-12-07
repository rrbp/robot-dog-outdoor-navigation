
import json,re,numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
root=Path('runs/south_gate_audit');run=Path('runs/web_console/a9a32e00122143dfa4555a426dd4d896')
def project(q,p):
 a=p[:-1,:2];v=np.diff(p[:,:2],axis=0);vv=(v*v).sum(axis=1)
 u=np.clip(((q-a)*v).sum(axis=1)/np.maximum(vv,1e-12),0,1);pts=a+v*u[:,None]
 ds=np.linalg.norm(q-pts,axis=1);j=int(np.argmin(ds));tangent=v[j]/max(np.linalg.norm(v[j]),1e-9)
 delta=q-pts[j];signed=tangent[0]*delta[1]-tangent[1]*delta[0]
 return float(ds[j]),float(signed),pts[j],tangent
def summaries(v):
 v=np.asarray(v);return {'mean':float(np.mean(v)),'p95':float(np.quantile(v,.95)),'max':float(np.max(v))}
result={}
for which,epoch,log in [('first',1794454627.196,'controller_server_78162_1794454573915.log'),('second',1794454792.010,'controller_server_84861_1794454775120.log')]:
 d=json.loads((root/f'{which}.json').read_text());tracks=np.array(d['track']);ps=d['/plan_smoothed'];pt=np.array([r[0] for r in ps])
 txt=(run/'ros'/log).read_text()
 receipts=[float(re.search(r'\[(\d+\.\d+)\]',l).group(1))-epoch for l in txt.splitlines() if 'Received a goal, begin' in l or 'Passing new path to controller.' in l]
 receipt_rows=[]
 for t in receipts:
  idx=int(np.searchsorted(pt,t,side='right')-1)
  if idx<0:continue
  receipt_rows.append([t,idx,t-pt[idx]])
 print(which,'receipts',len(receipt_rows),'plans',len(ps),'delivery delay',summaries([r[2] for r in receipt_rows]))
 rr=np.array(receipt_rows)
 records=[];periods=[]
 for t,idx,delay in receipt_rows:
  idx=int(idx);p=np.array(ps[idx][2]);end=next((r[0] for r in receipt_rows if r[0]>t+.0001),t+1.05)
  tr=tracks[(tracks[:,0]>=t)&(tracks[:,0]<end)]
  if len(tr)==0:continue
  es=[project(q[1:3],p) for q in tr]
  periods.append({'receive':t,'end':end,'path_id':idx,'publish':ps[idx][0],'delay':delay,'first_error':es[0][0],'last_error':es[-1][0],'max_error':max(e[0] for e in es),'track':tr.tolist(),'path':p.tolist()})
  for row,e in zip(tr,es):
   records.append([float(row[0]),idx,e[0],e[1],project(row[1:3],np.array(ps[0][2]))[0]])
 records=np.array(records)
 ranges=[(0,35),(2,35),(35,60),(0,60)] if which=='first' else [(0,25),(25,48)]
 stats={}
 for a,b in ranges:
  vals=records[(records[:,0]>=a)&(records[:,0]<b)]
  stats[f'{a}-{b}']={'active_path_error_m':summaries(vals[:,2]),'first_path_error_m':summaries(vals[:,4]),'signed_mean':float(vals[:,3].mean())}
 # Integrate body velocities after rotating by recorded map->body orientation.
 motion={}
 for a,b in ([(2,10),(10,20),(20,30),(30,35),(2,35)] if which=='first' else [(2,20),(20,40)]):
  times=np.arange(a,b,.01);ti=np.searchsorted(tracks[:,0],times).clip(0,len(tracks)-1)
  rotations=Rotation.from_quat(tracks[ti,4:8])
  tr0=tracks[np.argmin(abs(tracks[:,0]-a))];tr1=tracks[np.argmin(abs(tracks[:,0]-b))]
  m={'actual_delta_xy':(tr1[1:3]-tr0[1:3]).tolist()}
  for name in ['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']:
   cmd=np.array(d[name]);ci=(np.searchsorted(cmd[:,0],times,side='right')-1).clip(0,len(cmd)-1)
   vec=np.column_stack([cmd[ci,1:3],np.zeros(len(times))])
   m[name]=(rotations.apply(vec)[:,:2].sum(axis=0)*.01).tolist()
  motion[f'{a}-{b}']=m
 result[which]={'stats':stats,'receipts':receipt_rows,'periods':periods,'samples':records.tolist(),'motion':motion}
 print(json.dumps(stats,indent=2));print('motion',json.dumps(motion))
 for p in periods:
  if which=='first' and p['path_id'] in [8,14,33]:print('PERIOD', {k:v for k,v in p.items() if k not in ['track','path']})
(root/'tracking_active_path_results.json').write_text(json.dumps(result))
