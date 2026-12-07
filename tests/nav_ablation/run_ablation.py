"""Native MPPI ablation, recorded inputs and synthetic response only. No actuator publisher.

Controller/filter experiment: fixed recorded path/map or synthetic smooth path;
full 2x2 factorial, three paired response/noise conditions. Coordinate experiment:
recorded 3-D TF's equivalent horizontal reference at the recorded body altitude,
compared with the actual map path in the same otherwise empty costmap. This
isolates the reference error, not a complete replay of the old software stack.
"""
import os,json,subprocess,time,copy
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation as R
from outdoor_navigation.planar_geometry import PlanarProjection
from outdoor_navigation.field_profile import write_field_profile
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
ROOT=Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'runs/nav_ablation_20261114';AUDIT=ROOT/'runs/nov14_field_audit'
OUT.mkdir(exist_ok=True);write_field_profile(OUT)
def merge(a,b):
    c=copy.deepcopy(a)
    for k,v in b.items():c[k]=merge(c.get(k,{}),v) if isinstance(v,dict) else copy.deepcopy(v)
    return c
base=yaml.safe_load((ROOT/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml').read_text())['controller_server']['ros__parameters']
profile=yaml.safe_load((OUT/'nav2_lite3_field.yaml').read_text())['controller_server']['ros__parameters']
PARAMS=merge(base,profile)
DT=.05;STEPS=480
CONDITIONS=[dict(name='fast_clean',tau=[.15,.15,.15],noise=0.,seed=11),
            dict(name='nominal_noisy',tau=[.2,.35,.2],noise=.15,seed=23),
            dict(name='slow_noisy',tau=[.3,.6,.3],noise=.15,seed=37)]
def closest(p,path):
    a=path[:-1,:2];v=np.diff(path[:,:2],axis=0);l2=np.sum(v*v,axis=1)
    u=np.clip(np.sum((p-a)*v,axis=1)/np.maximum(l2,1e-15),0,1)
    q=a+u[:,None]*v;ds=np.sum((p-q)**2,axis=1);ds[l2<1e-12]=np.inf
    i=int(np.argmin(ds));normal=np.array([-v[i,1],v[i,0]])/np.sqrt(l2[i])
    error=float((p-q[i])@normal)
    return i,float(u[i]),error,normal,float(np.sqrt(ds[i]))
def free_grid(path):
    lo=path[:,:2].min(axis=0)-12;hi=path[:,:2].max(axis=0)+12
    res=.3;shape=np.ceil((hi-lo)/res).astype(int)
    return np.zeros((shape[1],shape[0]),dtype=np.uint8),res,lo.tolist()
def history(case,t0,pathno):
    d=json.loads((AUDIT/f'{case}.json').read_text());z=np.load(AUDIT/f'{case}.npz');tr=np.load(AUDIT/f'{case}_track.npy')
    p=np.array(d['/plan_smoothed'][pathno][3]);path=np.c_[p[:,:2],R.from_quat(p[:,3:]).as_euler('xyz')[:,2]]
    m=d['/global_costmap/costmap_raw'];m=m[max(0,np.searchsorted([a[0] for a in m],t0)-1)]
    row=tr[max(0,np.searchsorted(tr[:,0],t0)-1)]
    pose=np.r_[row[2:4],R.from_quat(row[5:9]).as_euler('xyz')[2]]
    return dict(name=f'history_{case}',path=path,pose=pose,grid=z[m[-1]],res=m[3],origin=m[4][:2],case=case,t0=t0),d,row
scenes=[]
for case,t0,no in ((1,60,0),(3,130,10)):
    scene,_,_=history(case,t0,no);scenes.append(scene)
x=np.arange(0,60.01,.1)
for name,y in [('straight',np.zeros_like(x)),('smooth_curve',2*np.sin(x/8)+np.sin(x/4))]:
    heading=np.arctan2(np.gradient(y),np.gradient(x));p=np.c_[x,y,heading];g,r,o=free_grid(p)
    scenes.append(dict(name=name,path=p,pose=p[0].copy(),grid=g,res=r,origin=o))
for case,t0 in ((4,48.),(5,185.)):
    scene,d,row=history(case,t0,0);z=row[4]
    tf=[a for a in d['/tf'] if a[2:4]==['map','odom']]
    tf=tf[max(0,np.searchsorted([a[1] for a in tf],row[1])-1)][4]
    mat=R.from_quat(tf[3:]).as_matrix();shift=mat[:2,2]*z/mat[2,2]
    scene.update(name=f'coordinate_{case}',shift=shift)
    scene['grid'],scene['res'],scene['origin']=free_grid(scene['path'])
    scenes.append(scene)

def metrics(rows,condition,errors,start_arc):
    a=np.array(rows);mask=a[:,0]>=5;err=np.abs(a[mask,10]);dt=DT
    pos=a[:,1:3];world_v=np.diff(pos,axis=0)/dt
    angle=np.unwrap(np.arctan2(world_v[:,1],world_v[:,0]));speeds=np.linalg.norm(world_v,axis=1)
    valid=(speeds[1:]>.2)&(speeds[:-1]>.2)
    curvature=np.diff(angle)[valid]/np.maximum((speeds[1:][valid]+speeds[:-1][valid])*dt/2,.01)
    command_acc=np.diff(a[:,7:10],axis=0)/dt;physical_acc=np.diff(a[:,4:7],axis=0)/dt
    recovery=None
    for i in np.flatnonzero(a[:,0]>=9):
        if i+20<=len(a) and np.all(np.abs(a[i:i+20,10])<.10):recovery=float(a[i,0]-9);break
    window=(a[:,0]>=8)&(a[:,0]<=16)
    return dict(samples=len(a),errors=errors,mean_error_m=float(err.mean()),p95_error_m=float(np.quantile(err,.95)),
        peak_error_m=float(err.max()),post_push_peak_m=float(np.abs(a[window,10]).max()),
        recovery_to_10cm_s=recovery,opposite_overshoot_m=float(max(0,-a[window,10].min())),
        progress_m=float(a[-1,11]-start_arc),travel_m=float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()),
        command_accel_rms=float(np.sqrt(np.mean(command_acc[:,:2]**2))),
        command_yaw_accel_rms=float(np.sqrt(np.mean(command_acc[:,2]**2))),
        body_jerk_rms=float(np.sqrt(np.mean((np.diff(physical_acc[:,:2],axis=0)/dt)**2))),
        curvature_rms=float(np.sqrt(np.mean(curvature**2))) if len(curvature) else None,
        true_path_mean_m=float(err.mean()),controller_reference_mean_m=float(np.abs(a[mask,12]).mean()))

def run(scene,condition,score,filter_on,coord=True,channels='all',window=.2):
    name=f'{scene["name"]}__{condition["name"]}__c{int(coord)}s{int(score)}f{int(filter_on)}'
    if channels!='all' or window!=.2:name+=f'_{channels}_{window}'
    target=OUT/name;target.mkdir(exist_ok=True)
    if (target/'result.json').exists():return json.loads((target/'result.json').read_text())
    cfg=copy.deepcopy(PARAMS)
    cfg['FollowPath']['critics']=[v for v in cfg['FollowPath']['critics'] if v!='LateralDampingCritic']
    if score:cfg['FollowPath']['critics'].append('LateralDampingCritic')
    cfg['FollowPath']['regenerate_noises']=False
    flat={}
    def flatten(a,prefix=''):
        for k,v in a.items():
            if isinstance(v,dict):flatten(v,prefix+k+'.')
            else:flat[prefix+k]=v
    flatten(cfg)
    cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'map','robot_base_frame':'nav_base','resolution':float(scene['res']),
        'footprint':'[[.36,.22],[.36,-.22],[-.36,-.22],[-.36,.22]]','footprint_padding':.05}
    (target/'params.yaml').write_text(yaml.safe_dump({'nov13_mppi':{'ros__parameters':flat},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}))
    gridfile=target/'costmap.bin';scene['grid'].astype('uint8').tofile(gridfile);ny,nx=scene['grid'].shape
    original=scene['path'];reference=original.copy()
    if not coord:reference[:,:2]+=scene['shift']
    np.save(target/'reference.npy',reference);np.save(target/'original_path.npy',original)
    pose=scene['pose'].copy();vel=np.zeros(3);filt=PlanarProjection(window);identity=R.identity()
    arcs=np.r_[0,np.cumsum(np.linalg.norm(np.diff(original[:,:2],axis=0),axis=1))]
    refarcs=np.r_[0,np.cumsum(np.linalg.norm(np.diff(reference[:,:2],axis=0),axis=1))]
    i,u,_,_,_=closest(pose[:2],original);start_arc=arcs[i]+u*(arcs[i+1]-arcs[i])
    errlog=(target/'native.log').open('w');env=dict(os.environ,ABLATION_SEED=str(condition['seed']))
    proc=subprocess.Popen([str(OUT/'build/control'),'--ros-args','--params-file',str(target/'params.yaml')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=errlog,text=True,bufsize=1,env=env)
    rows=[];errors=[];beg=time.monotonic();push_normal=None
    try:
        for k in range(STEPS):
            t=k*DT;i,u,err,normal,_=closest(pose[:2],original);progress=arcs[i]+u*(arcs[i+1]-arcs[i])
            j,_,err_ref,_,_=closest(pose[:2],reference)
            end=max(j+2,np.searchsorted(refarcs,refarcs[j]+cfg['FollowPath']['prune_distance'],side='right'))
            plan=reference[j:end]
            if len(plan)<2:break
            if 8<=t<9 and push_normal is None:push_normal=normal.copy()
            push=push_normal*.5*np.sin(np.pi*(t-8)) if 8<=t<9 else np.zeros(2)
            c,s=np.cos(pose[2]),np.sin(pose[2]);rotation=np.array([[c,-s],[s,c]])
            measured=vel.copy();measured[:2]+=rotation.T@push
            measured[2]+=condition['noise']*np.sin(2*np.pi*2.5*t)
            if filter_on:
                raw=measured.copy()
                measured=filt.project(t,np.zeros(3),identity,identity,np.zeros(3),np.r_[measured[:2],0.],np.array([0.,0.,measured[2]]))['twist']
                if channels=='angular':measured[:2]=raw[:2]
                if channels=='linear':measured[2]=raw[2]
            packet=[[t,*pose,*measured,nx,ny,scene['res'],*scene['origin'],str(gridfile),len(plan)],*plan.tolist(),reference[-1,:2].tolist()]
            proc.stdin.write(''.join(' '.join(map(str,line))+'\n' for line in packet));proc.stdin.flush()
            while True:
                line=proc.stdout.readline()
                if not line:raise RuntimeError('native process exited')
                if line.startswith(('OUTPUT','ERROR')):break
            if line.startswith('ERROR'):errors.append(line.strip());break
            command=np.array(list(map(float,line.split()[2:5])))
            rows.append([t,*pose,*vel,*command,err,progress,err_ref])
            vel+=np.clip((command-vel)*(1-np.exp(-DT/np.array(condition['tau']))),-DT,DT)
            pose[:2]+=DT*(rotation@vel[:2]+push);pose[2]+=DT*vel[2]
    finally:
        proc.stdin.close();proc.wait(timeout=10);errlog.close()
    np.save(target/'trajectory.npy',rows)
    result=dict(name=name,scene=scene['name'],condition=condition,coordinate_fix=coord,score=score,filter=filter_on,
                filter_channels=channels,filter_window_s=window,
                coordinate_shift_m=scene.get('shift',np.zeros(2)).tolist(),wall_s=time.monotonic()-beg,
                **metrics(rows,condition,errors,start_arc))
    (target/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
    return result

if __name__=='__main__':
    results=[]
    for scene in scenes:
        for condition in CONDITIONS:
            variants=[(False,False,False),(False,False,True)] if 'shift' in scene else [(s,f,True) for s in (False,True) for f in (False,True)]
            for score,filter_on,coord in variants:
                results.append(run(scene,condition,score,filter_on,coord))
                (OUT/'results.json').write_text(json.dumps(results,indent=2))
