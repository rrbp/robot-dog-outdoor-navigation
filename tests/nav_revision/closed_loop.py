"""Installed native MPPI + recorded paths/costmaps + synthetic response plant.
No ROS velocity publisher, UDP sender or real base is created.
"""
import json,os,subprocess,collections,math,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');audit=root/'runs/nov14_field_audit';out=root/'runs/nav_revision_20261114'
base=yaml.safe_load((root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml').read_text())['controller_server']['ros__parameters']
robot=yaml.safe_load((out/'nav2_lite3_field.yaml').read_text())['controller_server']['ros__parameters']
def merge(a,b):
    a=dict(a)
    for k,v in b.items():a[k]=merge(a.get(k,{}),v) if isinstance(v,dict) else v
    return a
params=merge(base,robot)
report=[]
for case,t0,pathno in ((1,60,0),(3,130,10)):
    d=json.loads((audit/f'{case}.json').read_text());z=np.load(audit/f'{case}.npz');track=np.load(audit/f'{case}_track.npy')
    p=np.array(d['/plan_smoothed'][pathno][3]);a=p[:,:2];ph=Rotation.from_quat(p[:,3:]).as_euler('xyz')[:,2]
    maps=d['/global_costmap/costmap_raw'];m=maps[max(0,np.searchsorted([m[0] for m in maps],t0)-1)]
    grid=z[m[-1]];ny,nx=grid.shape;res=m[3];ox,oy=m[4][:2];binary=out/f'loop_case{case}.bin';grid.tofile(binary)
    row=track[max(0,np.searchsorted(track[:,0],t0)-1)];initial=np.r_[row[2:4],Rotation.from_quat(row[5:9]).as_euler('xyz')[2]]
    dist=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
    for variant in ('baseline','revised'):
        cfg=merge(params,{})
        if variant=='baseline':cfg['FollowPath']['critics']=[x for x in cfg['FollowPath']['critics'] if x!='LateralDampingCritic']
        flat={}
        def flatten(v,prefix=''):
            for k,val in v.items():
                if isinstance(val,dict):flatten(val,prefix+k+'.')
                else:flat[prefix+k]=val
        flatten(cfg)
        cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'map','robot_base_frame':'nav_base','resolution':res,
            'footprint':'[[.36,.22],[.36,-.22],[-.36,-.22],[-.36,.22]]','footprint_padding':.05}
        profile=out/f'loop_{case}_{variant}.yaml';profile.write_text(yaml.safe_dump({'nov13_mppi':{'ros__parameters':flat},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}))
        err=(out/f'loop_{case}_{variant}.stderr').open('w')
        proc=subprocess.Popen([str(root/'runs/nov13_field_audit/native_build/control'),'--ros-args','--params-file',str(profile)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1)
        pose=initial.copy();vel=np.zeros(3);samples=collections.deque();rows=[];first=0;errors=[];beg=time.monotonic()
        try:
            for step in range(800):
                t=step*.05
                last=np.searchsorted(dist,dist[first]+6,side='right')
                first+=int(np.argmin(np.linalg.norm(a[first:last]-pose[:2],axis=1)))
                end=max(first+2,np.searchsorted(dist,dist[first]+cfg['FollowPath']['prune_distance'],side='right'))
                plan=np.c_[a[first:end],ph[first:end]]
                if len(plan)<2:break
                sensed=vel.copy();sensed[2]+=.15*np.sin(2*np.pi*2.5*t)
                samples.append(sensed)
                if len(samples)>4:samples.popleft()
                feedback=np.mean(samples,axis=0) if variant=='revised' else sensed
                packet=[[t,*pose,*feedback,nx,ny,res,ox,oy,str(binary),len(plan)],*plan.tolist(),a[-1].tolist()]
                proc.stdin.write(''.join(' '.join(map(str,line))+'\n' for line in packet));proc.stdin.flush()
                while True:
                    line=proc.stdout.readline()
                    if not line:raise RuntimeError('native MPPI exited')
                    if line.startswith(('OUTPUT','ERROR')):break
                if line.startswith('ERROR'):
                    errors.append(line.strip());break
                cmd=np.array(list(map(float,line.split()[2:5])))
                # Response lag (synthetic): .20 s forward, .35 s lateral, .20 s yaw.
                # A bounded acceleration applies before integrating the pose.
                delta=(cmd-vel)*(1-np.exp(-.05/np.array([.2,.35,.2])))
                vel+=np.clip(delta,-.05,.05)
                c,s=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=.05*np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]])
                pose[2]+=.05*vel[2]
                near=a[max(0,first-5):min(len(a),first+15)];cross=float(np.min(np.linalg.norm(near-pose[:2],axis=1)))
                rows.append([t,*pose,*vel,*cmd,cross])
        finally:
            proc.stdin.close();proc.wait(timeout=10);err.close()
        rows=np.array(rows);np.save(out/f'loop_{case}_{variant}.npy',rows)
        item={'case':case,'variant':variant,'samples':len(rows),'elapsed_compute_s':time.monotonic()-beg,'errors':errors,
            'mean_error_after_5s_m':float(rows[100:,-1].mean()) if len(rows)>100 else None,
            'p95_error_after_5s_m':float(np.quantile(rows[100:,-1],.95)) if len(rows)>100 else None,
            'distance_m':float(np.linalg.norm(np.diff(rows[:,1:3],axis=0),axis=1).sum())}
        report.append(item);print(item,flush=True)
(out/'closed_loop.json').write_text(json.dumps(report,indent=2))
