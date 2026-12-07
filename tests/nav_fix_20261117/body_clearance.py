import json,argparse
from pathlib import Path
import numpy as np
parser=argparse.ArgumentParser();parser.add_argument('--directory',default='/home/zhaolab/outdoor_navigation/runs/nav_fix_20261117/terrain_maps_planner');parser.add_argument('--bt',action='store_true');args=parser.parse_args()
p=Path(args.directory);curb=np.load(p/'curb_map.npy')[:,:2]
lo=np.array([-.4,-.195]);hi=np.array([.25,.195]);corners=np.array([[.25,.195],[.25,-.195],[-.4,-.195],[-.4,.195]])
def distance(polyline):
    a,b=polyline[:-1],polyline[1:];v=b-a
    lower=np.zeros(len(a));upper=np.ones(len(a))
    for dim in range(2):
        parallel=abs(v[:,dim])<1e-12;outside=parallel&((a[:,dim]<lo[dim])|(a[:,dim]>hi[dim]));upper[outside]=-1
        d=np.where(parallel,1.,v[:,dim]);t0=(lo[dim]-a[:,dim])/d;t1=(hi[dim]-a[:,dim])/d
        lower=np.maximum(lower,np.where(parallel,-np.inf,np.minimum(t0,t1)));upper=np.minimum(upper,np.where(parallel,np.inf,np.maximum(t0,t1)))
    if np.any(lower<=upper):return 0.
    endpoint=np.linalg.norm(np.maximum(np.maximum(lo-polyline,polyline-hi),0.),axis=1).min()
    dv=corners[:,None,:]-a;u=np.clip(np.sum(dv*v,axis=-1)/np.sum(v*v,axis=-1),0,1)
    corner=np.linalg.norm(dv-u[:,:,None]*v,axis=-1).min()
    return float(min(endpoint,corner))
report={}
if args.bt:
    plans=json.load(open(p/'plans.json'))
    paths={'old':np.asarray(plans[0]['points']),'new':np.asarray(plans[-1]['points']),
           'simulated_trajectory':np.asarray(json.load(open(p/'trajectory.json')))[:,1:4]}
else:paths={name:np.load(p/(name+'_path.npy'))for name in ('old','new')}
for name,path in paths.items():
    ds=[]
    for x,y,yaw in path:
        c,s=np.cos(yaw),np.sin(yaw);body=(curb-[x,y])@np.array([[c,-s],[s,c]]);ds.append(distance(body))
    report[name]={'minimum_body_to_rgbd_curb_m':min(ds),'overlapping_samples':sum(d==0 for d in ds)}
assert report['old']['overlapping_samples']>0 and report['new']['overlapping_samples']==0
if args.bt:assert report['simulated_trajectory']['overlapping_samples']==0
(p/'body_clearance.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
