"""Independent 60 m open-map planner review, isolated ROS domain 187 only.

Runs the native planner executable without sensors, controllers or bridge.
All generated inputs/output stay in planner_review.
"""
import os,sys,json,math,copy,hashlib,subprocess,time
from pathlib import Path
import numpy as np
import yaml
R=Path('/home/zhaolab/outdoor_navigation');BASE=R/'runs/nav17_validated_fix_20261117';O=BASE/'planner_review'
assert os.environ.get('ROS_DOMAIN_ID')=='187' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
binary=Path(sys.argv[1]);tag=sys.argv[2] if len(sys.argv)>2 else 'forward'
O.mkdir(parents=True,exist_ok=True)
template=yaml.safe_load((BASE/'candidate_planner/near_behind_direct_startonly.yaml').read_text())
N=200;res=.3;g=np.zeros((N,N),np.uint8);g[[0,-1],:]=254;g[:,[0,-1]]=254;grid=O/'open_60m.raw';g.tofile(grid)
cases=[('same_xy_turn',[30.,30.,0.],[30.,30.,math.pi]),
 ('behind_2m',[30.,30.,0.],[28.,30.,0.]),
 ('behind_grid_aligned',[30.,30.,0.],[27.9,30.,0.]),
 ('side_grid_aligned',[30.,30.,0.],[30.,32.1,0.]),
 ('near_front_reverse_yaw',[30.,30.,0.],[30.3,30.,math.pi]),
 ('near_diagonal',[30.,30.,0.],[32.1,32.1,math.pi/2]),
 ('far_forward',[25.,25.,0.],[37.,25.,0.]),
 ('far_curve',[25.,25.,0.],[37.,37.,math.pi/2])]
def body_hits_cell(x,y,h,cx,cy):
 c,s=math.cos(h),math.sin(h)
 body=np.array([[x+c*a-s*b,y+s*a+c*b] for a,b in [(-.4,-.195),(.25,-.195),(.25,.195),(-.4,.195)]])
 cell=np.array([[cx*res,cy*res],[(cx+1)*res,cy*res],[(cx+1)*res,(cy+1)*res],[cx*res,(cy+1)*res]])
 for axis in [np.array([1.,0.]),np.array([0.,1.]),np.array([c,s]),np.array([-s,c])]:
  a=body@axis;b=cell@axis
  if a.max()<b.min()-1e-9 or b.max()<a.min()-1e-9:return False
 return True
found=None
for offset in np.linspace(-.14,.14,15):
 pivot=30.+offset
 for cx in range(98,102):
  for cy in range(98,102):
   if not body_hits_cell(pivot,pivot,0,cx,cy) and not body_hits_cell(pivot,pivot,math.pi/2,cx,cy):
    hs=[float(h) for h in np.linspace(0,math.pi/2,159) if body_hits_cell(pivot,pivot,h,cx,cy)]
    if hs:found=(pivot,cx,cy,hs[0],hs[-1]);break
  if found:break
 if found:break
assert found
p,cx,cy,h0,h1=found
cases += [('swept_start',[p,p,0.],[p,p+3.,math.pi/2]),('swept_goal',[p,p-3.,math.pi/2],[p,p,0.]),('thin_direct',[25.,30.,0.],[37.,30.,0.]),('unknown_wall',[25.,30.,0.],[37.,30.,0.])]
(O/f'{tag}_swept_fixture.json').write_text(json.dumps(dict(pivot=p,cell=[cx,cy],occupied_yaw_range=[h0,h1],endpoints_free=True,footprint=[-.4,.25,-.195,.195]),indent=2))
results=[]
for name,start,goal in cases:
 casegrid=g.copy()
 if name.startswith('swept_'):casegrid[cy,cx]=254
 if name=='thin_direct':casegrid[100,103]=254
 if name=='unknown_wall':casegrid[:,103]=255
 grid=O/f'{tag}_{name}.raw';casegrid.tofile(grid)
 for version,length,startonly in [('baseline',0.,False),('startonly',120.,True)]:
  cfg=copy.deepcopy(template);c=cfg['/planner_audit_costmap/planner_audit_costmap']['ros__parameters'];c['width']=60;c['height']=60
  p=cfg['nav17_planner']['ros__parameters'];p['GridBased.analytic_expansion_max_length']=length;p['GridBased.analytic_expansion_start_only']=startonly
  prefix=O/f'{tag}_{name}_{version}';param=prefix.with_suffix('.yaml');param.write_text(yaml.safe_dump(cfg))
  inp=f'{N} {N} {res} 0 0 {grid} {prefix}\n'+ ' '.join(map(str,start+goal))+'\n'
  begin=time.monotonic();run=subprocess.run([str(binary),'--ros-args','--params-file',str(param)],input=inp,text=True,capture_output=True,timeout=40)
  prefix.with_suffix('.log').write_text(run.stdout+run.stderr)
  summary=[s for s in run.stdout.splitlines() if s.startswith(('RESULT ','FAILED ','CHECK '))]
  item=dict(case=name,version=version,start=start,goal=goal,returncode=run.returncode,outcome=summary,wall_s=time.monotonic()-begin,field_side_m=60,room_to_boundary_m=25)
  if prefix.with_suffix('.path').exists():
   a=np.loadtxt(prefix.with_suffix('.path'),ndmin=2);d=np.diff(a[:,:2],axis=0);ds=np.linalg.norm(d,axis=1);dyaw=np.arctan2(np.sin(np.diff(a[:,2])),np.cos(np.diff(a[:,2])));th=a[:-1,2]+dyaw/2
   fw=d[:,0]*np.cos(th)+d[:,1]*np.sin(th);side=-d[:,0]*np.sin(th)+d[:,1]*np.cos(th);moving=ds>.005
   item.update(length_m=float(ds.sum()),reverse_m=float(ds[(fw < -1e-4)&moving].sum()),lateral_projection_sum_m=float(abs(side[moving]).sum()),
    max_extent_from_start_m=float(np.linalg.norm(a[:,:2]-start[:2],axis=1).max()),pivot_rad=float(abs(dyaw[ds<1e-5]).sum()),
    goal_xy_error_m=float(np.linalg.norm(a[-1,:2]-goal[:2])),goal_yaw_error_rad=float(abs(np.arctan2(np.sin(a[-1,2]-goal[2]),np.cos(a[-1,2]-goal[2])))),max_step_m=float(ds.max()),points=len(a),native_collision_samples=int((a[:,3]>=254).sum()))
  results.append(item);prefix.with_suffix('.json').write_text(json.dumps(item,indent=2));(O/f'{tag}_wide_results.json').write_text(json.dumps(results,indent=2));print(json.dumps(item),flush=True)
(O/f'{tag}_binary_sha256.txt').write_text(hashlib.sha256(binary.read_bytes()).hexdigest())
