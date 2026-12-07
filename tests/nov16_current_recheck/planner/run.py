import json,os,math,subprocess,hashlib
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from outdoor_navigation.field_profile import write_field_profile
assert os.environ['ROS_DOMAIN_ID']=='196' and os.environ['ROS_LOCALHOST_ONLY']=='1'
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov16_current_recheck_20261117/planner';P=O/'current_profile';P.mkdir(exist_ok=True)
files,_,_=write_field_profile(P);cfg=yaml.safe_load(Path(files['robot_params_file']).read_text());pcfg=cfg['planner_server']['ros__parameters']['GridBased'];foot=cfg['global_costmap']['global_costmap']['ros__parameters']['footprint'];pad=cfg['global_costmap']['global_costmap']['ros__parameters']['footprint_padding']
cases=[]
for folder in ['afternoon13','afternoon17']:
 for p in sorted((O/folder).glob('plan[0-9].npy')):
  meta=json.loads(p.with_name(p.stem+'_map.json').read_text());old=np.load(p);grid=np.load(p.with_name(p.stem+'_grid.npy'));cases.append((folder+'_'+p.stem,old[0].tolist(),old[-1].tolist(),grid,meta,old))
d=json.loads((O/'morning_occupied/extracted.json').read_text());t=1794799314.931
tf=lambda a,b:min([x for x in d['tf'] if x[1:3]==[a,b]],key=lambda x:abs(x[0]-t))
a,b=tf('map','nav_odom'),tf('nav_odom','nav_base');ar,br=Rotation.from_quat(a[6:10]),Rotation.from_quat(b[6:10]);xy=ar.apply(b[3:6])+a[3:6];start=[*xy[:2],(ar*br).as_euler('xyz')[2]]
goal=[103.48853728695369,-2.972463176544437,-.21264468514532825]
cases.append(('morning_occupied',start,goal,np.load(O/'morning_occupied/occupied_grid.npy'),json.loads((O/'morning_occupied/occupied_map.json').read_text()),None))
def metrics(path):
 p=np.asarray(path);ds=np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1);arc=np.r_[0,np.cumsum(ds)];da=np.angle(np.exp(1j*np.diff(p[:,2])));moving=ds>1e-5;j=min(np.searchsorted(arc,10),len(p)-1)
 return dict(points=len(p),length_m=float(arc[-1]),first10m_max_abs_dx=float(abs(p[:j+1,0]-p[0,0]).max()),moving_turn_rad=float(abs(da[moving]).sum()),pivot_turn_rad=float(abs(da[~moving]).sum()),goal_xy=p[-1,:2].tolist(),goal_yaw=float(p[-1,2]))
results=[]
for name,start,goal,grid,meta,old in cases:
 raw=np.where(grid<254,0,grid).astype(np.uint8);rawfile=O/(name+'.raw');raw.tofile(rawfile);res=meta['resolution'];ox,oy=meta['origin'][:2]
 variants=['current_without_direct','current'] if old is not None else ['old_body','current_body']
 if old is not None:results.append(dict(case=name,variant='recorded',metrics=metrics(old),map_receive_time=meta['receive_time']))
 for variant in variants:
  pp={'GridBased.'+k:v for k,v in pcfg.items()};pp['GridBased.analytic_expansion_max_length']=0. if variant=='current_without_direct' else 120.
  selectedfoot='[[0.36,0.22],[0.36,-0.22],[-0.36,-0.22],[-0.36,0.22]]' if variant=='old_body' else foot
  cm=dict(global_frame='map',robot_base_frame='nav_base',rolling_window=False,plugins=['inflation_layer'],footprint=selectedfoot,footprint_padding=pad,resolution=float(res),width=int(math.ceil(raw.shape[1]*res)),height=int(math.ceil(raw.shape[0]*res)))
  cm.update({'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':.1,'inflation_layer.cost_scaling_factor':3.})
  prefix=O/(name+'_'+variant);param=prefix.with_suffix('.yaml');param.write_text(yaml.safe_dump({'nav17_planner':{'ros__parameters':pp},'/planner_audit_costmap/planner_audit_costmap':{'ros__parameters':cm}}))
  inp=f'{raw.shape[1]} {raw.shape[0]} {res} {ox} {oy} {rawfile} {prefix}\n'+' '.join(map(str,start+goal))+'\n'
  proc=subprocess.run([str(O/'build/planner_native'),'--ros-args','--params-file',str(param)],input=inp,text=True,capture_output=True,timeout=45);prefix.with_suffix('.log').write_text(proc.stdout+proc.stderr)
  lines=[x for x in proc.stdout.splitlines() if x.startswith(('RESULT','FAILED','CHECK'))];item=dict(case=name,variant=variant,start=start,goal=goal,outcome=lines,returncode=proc.returncode,map_receive_time=meta['receive_time'],footprint=selectedfoot)
  if prefix.with_suffix('.path').exists():item['metrics']=metrics(np.loadtxt(prefix.with_suffix('.path')))
  results.append(item);print(json.dumps(item,ensure_ascii=False),flush=True)
  (O/'native_results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
os.sync()
