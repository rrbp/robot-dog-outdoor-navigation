from pathlib import Path
import json,math,datetime,collections
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/tracking')
def tm(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat(timespec='milliseconds')
def at(rows,t):return rows[max(0,np.searchsorted([r[0] for r in rows],t,side='right')-1)][1]
result=[]
for label in ['1726','1731','1736']:
 d=json.loads((R/(label+'.json')).read_text());print(label,{k:len(v) for k,v in d.items()})
 for t,p in d['/plan_smoothed']:
  pp=np.array(p['points']);n=0
  while n+1<len(pp) and np.linalg.norm(pp[n+1,:2]-pp[n,:2])<1e-5 and abs(pp[n+1,2]-pp[n,2])>1e-5:n+=1
  pose=at(d['/navigation/odom'],t);tf=at(d['/tf'],t)[0];c,s=math.cos(tf[2]),math.sin(tf[2]);mapxy=[tf[0]+c*pose[0]-s*pose[1],tf[1]+s*pose[0]+c*pose[1]]
  ds=[r for r in d['/navigation/controller_diagnostics'] if t<=r[0]<t+2.];modes=collections.Counter(x[1]['mode'] for x in ds)
  v={'session':label,'t':t,'time':tm(t),'initial_pivot_samples':n,'turn_rad':float(pp[n,2]-pp[0,2]),'initial_distance_m':float(np.linalg.norm(pp[0,:2]-mapxy)),'initial_velocity':pose[3:],'first_two_seconds_modes':dict(modes),'brake_distances':[x[1]['distance_to_stage_end'] for x in ds if x[1]['mode']=='braking_for_pivot']}
  result.append(v);print(json.dumps(v))
 (R/(label+'_modes.json')).write_text(json.dumps(collections.Counter(x[1]['mode'] for x in d['/navigation/controller_diagnostics']),indent=2))
(R/'path_updates.json').write_text(json.dumps(result,indent=2))
