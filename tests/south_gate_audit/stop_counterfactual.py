
import json,subprocess,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
root=Path.cwd();r=root/'runs/south_gate_audit';out=r/'stop_counterfactual';out.mkdir(exist_ok=True)
results={}
for w,key in [('first','69.74'),('first','73'),('second','48.6'),('second','52')]:
 d=json.load(open(r/f'{w}.json'));z=np.load(r/f'{w}.npz');t=float(key)
 cm=next(q for q in d['cloud_meta'] if str(q[0])==key)
 mm=next(q for q in d['map_meta'] if str(q[0])==key and q[1]=='global_costmap')
 res,nx,ny,frame=mm[3];origin=np.array(mm[2][:2]);old=z[key+'_global_costmap'];old.tofile(out/f'{w}_{key}_observed.bin')
 body=z['cloud_'+key];rot=Rotation.from_quat(cm[6:10]);pts=rot.apply(body)+np.array(cm[3:6])
 cloudfile=out/f'{w}_{key}_cloud.txt';np.savetxt(cloudfile,pts,fmt='%.9f')
 live=min(d['/plan'],key=lambda q:abs(q[0]-t));q=np.array(live[2])[:,:2]
 start=q[0];goal=q[-1];sg=np.rint((start-origin)/res).astype(int);gg=np.rint((goal-origin)/res).astype(int)
 rec={'cloud_receipt':cm[1],'map_receipt':mm[-1],'plan_receipt':live[0],'sensor_pose':cm[3:10],
 'start':start.tolist(),'start_grid':sg.tolist(),'goal':goal.tolist(),'minmax_map_z':[float(pts[:,2].min()),float(pts[:,2].max())],
 'local_nonzero':int(np.count_nonzero(z[key+'_local_costmap'])),'cases':{}}
 for name,minz in [('original_height',0),('accept_negative_height',-10)]:
  binary=out/f'{w}_{key}_{name}.bin'
  cmd=[str(r/'stop_native_build/stop_native'),str(nx),str(ny),str(res),str(origin[0]),str(origin[1]),
   *map(str,cm[3:6]),str(rot.as_euler('xyz')[2]),str(minz),str(out/f'{w}_{key}_observed.bin'),str(cloudfile),str(binary),*map(str,np.array(cm[3:6])+rot.apply(np.array([.10011,0.,.09874])))]
  env=dict(os.environ,ROS_DOMAIN_ID='117',ROS_LOCALHOST_ONLY='1')
  run=subprocess.run(cmd,env=env,text=True,capture_output=True)
  if run.returncode:raise RuntimeError(run.stdout+run.stderr)
  audit=[l for l in run.stdout.splitlines() if l.startswith('AUDIT')][0]
  g=np.fromfile(binary,dtype=np.uint8).reshape(ny,nx)
  inp=f"case recorded {sg[0]} {sg[1]} {gg[0]} {gg[1]}\n"
  plan=subprocess.run([str(r/'navfn_offline'),str(nx),str(ny),str(binary)],input=inp,text=True,capture_output=True,check=True)
  lines=plan.stdout.splitlines();head=lines[0].split();n=int(head[2]);cells=np.array([list(map(float,l.split())) for l in lines[1:]])
  path=cells*res+origin if len(cells) else np.empty((0,2))
  if len(path):
   if np.sum((path[-2]-goal)**2)>np.sum((path[-1]-goal)**2) or np.sum((path[-1]-goal)**2)<1e-6:path[-1]=goal
   else:path=np.vstack([path,goal])
  cuts={}
  for dy in [.5,1,2,3]:
   y=start[1]-dy;ids=np.where((path[:-1,1]>=y)&(path[1:,1]<y))[0] if len(path) else []
   if len(ids):
    j=ids[0];aa,bb=path[j:j+2];cuts[str(dy)]=float(aa[0]+(bb[0]-aa[0])*(y-aa[1])/(bb[1]-aa[1]))
  diff=float(np.max(np.abs(path-q))) if path.shape==q.shape else None
  rec['cases'][name]={'audit':audit,'found':head[1],'n':n,'changed_cells':int(np.count_nonzero(g!=old)),
   'path':path.tolist(),'x_at_forward_dy':cuts,'max_diff_from_recorded':diff}
  print(w,key,name,audit,'found',head[:3],'changed',np.count_nonzero(g!=old),'dx',cuts,'match',diff,flush=True)
 results[w+'_'+key]=rec
(out/'results.json').write_text(json.dumps(results))
