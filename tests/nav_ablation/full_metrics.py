import json
from pathlib import Path
import numpy as np
root=Path('/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114')
records={}
for file in root.glob('full_*/result.json'):
    a=np.load(file.parent/'trajectory.npy');r=json.loads(file.read_text());speed=np.linalg.norm(a[:,4:6],axis=1)
    moving=(speed>.2)&(np.linalg.norm(a[:,1:3]-[8,6],axis=1)>.5)
    crab=np.degrees(abs(np.arctan2(a[moving,5],a[moving,4])))
    r.update(travel_body_heading_mean_deg=float(crab.mean()) if len(crab) else None,travel_body_heading_p95_deg=float(np.quantile(crab,.95)) if len(crab) else None,
             lateral_speed_mean=float(abs(a[moving,5]).mean()) if moving.any() else None,duration_s=float(a[-1,0]),
             heading_max_deg=float(np.degrees(abs(a[:,3])).max()))
    r['validation_pass']=bool(r.get('status')==4 and r.get('goal_distance',99)<.3 and r.get('body_contact_samples',99)==0 and np.linalg.norm(r.get('last_command',[1,1,1]))<1e-9 and np.linalg.norm(r.get('last_velocity',[1,1,1]))<.02 and r.get('plans',0)>1)
    dist=np.linalg.norm(a[:,1:3]-[8,6],axis=1);entry=np.flatnonzero(dist<.25)
    r['goal_excursion_after_entry_m']=float(dist[entry[0]:].max()) if len(entry) else None
    r['goal_forward_overshoot_m']=float(max(0,a[:,1].max()-8))
    dx=np.diff(a[:,1]);r['goal_return_distance_m']=float(np.maximum(0,-dx)[a[:-1,1]>7.5].sum())
    plans=json.loads((file.parent/'plans.json').read_text())
    if len(plans)==2:
        p=np.array(plans[-1]);v=np.diff(p,axis=0);l2=np.sum(v*v,axis=1);errors=[];angles=[]
        for row in a[moving & (a[:,1]>p[0,0]+.3)]:
            u=np.clip(np.sum((row[1:3]-p[:-1])*v,axis=1)/np.maximum(l2,1e-15),0,1)
            ds=np.sum((row[1:3]-p[:-1]-u[:,None]*v)**2,axis=1);ds[l2<1e-12]=np.inf;i=np.argmin(ds)
            normal=np.array([-v[i,1],v[i,0]])/np.sqrt(l2[i]);errors.append(float((row[1:3]-p[i]-u[i]*v[i])@normal))
            angle=row[3]-np.arctan2(v[i,1],v[i,0]);angles.append(float(np.arctan2(np.sin(angle),np.cos(angle))))
        if errors:
            state=0;swings=0
            for e in errors:
                new=1 if e>.03 else -1 if e<-.03 else state
                if state and new!=state:swings+=1
                state=new
            r['detour_tracking']={'mean_cross_error_m':float(np.abs(errors).mean()),'p95_cross_error_m':float(np.quantile(np.abs(errors),.95)),
                                 'heading_vs_path_mean_deg':float(np.degrees(np.abs(angles)).mean()),'side_crossings_3cm':swings}
    records[file.parent.name]=r
(root/'full_metrics.json').write_text(json.dumps(records,indent=2))
for name,r in records.items():print(name,r['status'],r['travel_body_heading_mean_deg'],r['travel_body_heading_p95_deg'],round(r['heading_max_deg'],2))
