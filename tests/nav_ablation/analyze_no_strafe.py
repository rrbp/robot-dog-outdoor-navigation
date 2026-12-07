import json,numpy as np
from pathlib import Path
from run_ablation import closest
root=Path('/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114');out=root/'no_strafe_native'
rows=json.loads((out/'results.json').read_text());assert len(rows)==24
for r in rows:
    a=np.load(out/r['name']/'trajectory.npy');p=np.load(out/r['name']/'original_path.npy');angles=[]
    for row in a:
        i,*_=closest(row[1:3],p);v=p[i+1,:2]-p[i,:2];theta=row[3]-np.arctan2(v[1],v[0]);angles.append(np.arctan2(np.sin(theta),np.cos(theta)))
    angles=np.array(angles);steady=(a[:,0]>=3)&(a[:,0]<8);after=a[:,0]>=16
    r['steady_heading_error_deg']=float(np.degrees(abs(angles[steady])).mean())
    r['after_heading_std_deg']=float(np.degrees(angles[after]).std()) if after.any() else None
    r['max_raw_vy']=float(np.abs(a[:,8]).max());r['max_body_vy']=float(np.abs(a[:,5]).max())
    r['after_cross_error_mean_m']=float(np.abs(a[after,10]).mean()) if after.any() else None
    speed=np.linalg.norm(a[:,4:6],axis=1);moving=speed>.2
    r['body_vs_commanded_motion_angle_deg']=float(np.degrees(np.abs(np.arctan2(a[moving,5],a[moving,4]))).mean())
    world=np.diff(a[:,1:3],axis=0)/.05;motion=np.linalg.norm(world,axis=1)>.2
    beta=np.arctan2(world[:,1],world[:,0])-a[:-1,3]
    r['body_vs_velocity_angle_deg']=float(np.degrees(np.abs(np.arctan2(np.sin(beta[motion]),np.cos(beta[motion])))).mean())
    state=0;count=0
    for e in a[after,10]:
        new=1 if e>.02 else -1 if e<-.02 else state
        if state and new!=state:count+=1
        state=new
    r['after_side_crossings_2cm']=count
    if r['mode']=='omni':
        original=root/r['name'].replace('_omni__','__')/'trajectory.npy'
        r['reproduces_original_omni']=bool(np.array_equal(a,np.load(original)))
    else:assert r['max_raw_vy']==r['max_body_vy']==0.
metrics=['mean_error_m','p95_error_m','recovery_to_10cm_s','progress_m','steady_heading_error_deg','after_heading_std_deg','after_cross_error_mean_m','after_side_crossings_2cm','body_vs_velocity_angle_deg','body_jerk_rms','curvature_rms']
groups={mode:{(r['original_scene'],r['condition']['name']):r for r in rows if r['mode']==mode}for mode in ('omni','diff')}
common=set(groups['omni'])&set(groups['diff']);good=[k for k in common if all(not groups[m][k]['errors'] for m in groups)]
summary={'count':len(rows),'success_pairs':len(good),'groups':{}}
for mode,g in groups.items():summary['groups'][mode]={'failed':[x['name'] for x in g.values() if x['errors']], 'metrics':{m:float(np.mean([g[k][m] for k in good if g[k][m] is not None]))for m in metrics}}
summary['diff_improved_mean_error_pairs']=sum(groups['diff'][k]['mean_error_m']<groups['omni'][k]['mean_error_m'] for k in good)
summary['omni_reproduced']=all(r.get('reproduces_original_omni',True) for r in rows)
(out/'analysis.json').write_text(json.dumps({'summary':summary,'runs':rows},indent=2));print(json.dumps(summary,indent=2))
