"""Native isolated Smac/InflationLayer comparisons; no bridge, sensor or controller."""
import os, json, math, time, subprocess, argparse
from pathlib import Path
import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt
assert os.environ.get('ROS_DOMAIN_ID') == '187'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'runs/nav17_validated_fix_20261117/candidate_planner';OUT.mkdir(parents=True,exist_ok=True)
REVIEW=ROOT/'runs/nav_review_20261117_11'
frames=json.loads((REVIEW/'scenes/frames.json').read_text())
data=json.loads((REVIEW/'start_bias/paths_tf.json').read_text())
runtime=yaml.safe_load((ROOT/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec/nav2_runtime_parameters.yaml').read_text())
planner=runtime['/planner_server']['ros__parameters'].copy()
planner['GridBased.lattice_filepath']=str(OUT.parent/'baseline/application/config/lite3_forward_only_lattice_30cm.json')
parser=argparse.ArgumentParser();parser.add_argument('--profiles',default='baseline,soft15,soft25,soft40');parser.add_argument('--cases',default='first00');args=parser.parse_args()
profiles={'baseline':(.1,3.,{}),'soft15':(1.5,1.0,{}),'soft25':(2.5,1.0,{}),'soft40':(4.,.8,{}),
 'soft25_low':(2.5,1.,{'GridBased.cost_penalty':.5}),
 'soft25_verylow':(2.5,1.,{'GridBased.cost_penalty':.1}),
 'soft25_cp02':(2.5,1.,{'GridBased.cost_penalty':.2}),
 'soft25_switch':(2.5,1.,{'GridBased.cost_penalty':.5,'GridBased.change_penalty':.5}),
 'soft25_curve':(2.5,1.,{'GridBased.cost_penalty':.5,'GridBased.non_straight_penalty':1.3}),
 'soft25_lowcurve':(2.5,1.,{'GridBased.cost_penalty':.1,'GridBased.non_straight_penalty':1.3}),
 'soft15_lowcurve':(1.5,1.,{'GridBased.cost_penalty':.2,'GridBased.non_straight_penalty':1.3}),
 'dubins_long':(.1,3.,{'GridBased.analytic_expansion_max_length':120.}),
 'startonly':(.1,3.,{'GridBased.analytic_expansion_max_length':120.,'GridBased.analytic_expansion_start_only':True}),
 'dubins95':(.1,3.,{'GridBased.analytic_expansion_max_length':95.}),
 'dubins95_ratio1':(.1,3.,{'GridBased.analytic_expansion_max_length':95.,'GridBased.analytic_expansion_ratio':1.}),
 'dubins95_ratio7':(.1,3.,{'GridBased.analytic_expansion_max_length':95.,'GridBased.analytic_expansion_ratio':7.}),
 'dubins_soft':(2.5,1.,{'GridBased.cost_penalty':.2,'GridBased.non_straight_penalty':1.3,'GridBased.analytic_expansion_max_length':120.}),
 'dubins_soft15':(1.5,1.,{'GridBased.cost_penalty':.2,'GridBased.non_straight_penalty':1.3,'GridBased.analytic_expansion_max_length':120.}),
 'soft15_low':(1.5,1.,{'GridBased.cost_penalty':.5}),
 'soft25_turn':(2.5,1.,{'GridBased.non_straight_penalty':1.3,'GridBased.change_penalty':.2,'GridBased.rotation_penalty':15.}),
 'soft40_turn':(4.,.8,{'GridBased.non_straight_penalty':1.3,'GridBased.change_penalty':.2,'GridBased.rotation_penalty':15.})}
def yaw(q):x,y,z,w=q;return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def at(rows,t):return min(rows,key=lambda v:abs(v[0]-t))
tfmap=[v for v in data['/tf'] if v[2:4]==['map','nav_odom']];tfbase=[v for v in data['/tf'] if v[2:4]==['nav_odom','nav_base']]
def robot(t):
 a=at(tfmap,t);b=at(tfbase,t);th=yaw(a[7:]);c,s=math.cos(th),math.sin(th)
 return [a[4]+c*b[4]-s*b[5],a[5]+s*b[4]+c*b[5],th+yaw(b[7:])]
goal1=np.array(data['/plan_smoothed'][0][3][-1])[[0,1,3]].tolist()
p2=next(p for p in data['/plan_smoothed'] if p[0]>1794885490);goal2=np.array(p2[3][-1])[[0,1,3]].tolist()
cases={}
for name,i,t,goal in [('first00',0,1794885245.08,goal1),('first01',1,1794885252,goal1),('first02',2,1794885257,goal1),('second08',8,1794885491.37,goal2),('second11',11,1794885523,goal2),('second12',12,1794885565,goal2)]:
 meta=frames[i]['topics']['/global_costmap/costmap_raw'];grid=np.load(REVIEW/'scenes'/meta['file']).copy();raw=np.where(grid<254,0,grid).astype('uint8')
 cases[name]=(raw,meta,robot(t),goal,grid)
def synthetic(name,width,blocked=False):
 r=.3;g=np.zeros((80,80),np.uint8);g[[0,-1],:]=254;g[:,[0,-1]]=254
 center=40;half=int(round(width/r/2));g[:,center-half]=254;g[:,center+half]=254
 if blocked:g[35:43,center-half:center+1]=254
 m={'resolution':r,'origin':[0.,0.],'width':80,'height':80}
 return g,m,[12.,3.,math.pi/2],[12.,20.,math.pi/2],g.copy()
cases['narrow09']=synthetic('narrow09',1.2)
cases['narrow15']=synthetic('narrow15',1.8,True)
cases['curb_bypass']=synthetic('curb_bypass',6.,True)
curve=np.zeros((100,100),np.uint8);curve[[0,-1],:]=254;curve[:,[0,-1]]=254
cases['analytic_curve']=(curve,{'resolution':.3,'origin':[0.,0.]},[6.,6.,0.],[24.,21.,math.pi/2],curve.copy())
for name,value in [('unknown_barrier',255),('closed_barrier',254)]:
 g,m,start,goal,_=synthetic(name,1.2);g[40,:]=value;cases[name]=(g,m,start,goal,g.copy())
g,m,start,goal,_=synthetic('occupied_goal',1.2);g[int(goal[1]/.3),int(goal[0]/.3)]=254;cases['occupied_goal']=(g,m,start,goal,g.copy())
g,m,_,_,_=synthetic('same_xy_turn',6.);cases['same_xy_turn']=(g,m,[12.,3.,0.],[12.,3.,math.pi/2],g.copy())
for name,goal in [('near_behind',[10.,12.,0.]),('near_side',[12.,14.,0.]),('near_diagonal',[12.1,14.,0.]),('near_front_turn',[12.3,12.,math.pi]),('open_same_turn',[12.,12.,math.pi])]:
 g=curve.copy();cases[name]=(g,{'resolution':.3,'origin':[0.,0.]},[12.,12.,0.],goal,g.copy())
for file in OUT.glob('analytic_thin*.npz'):
 item=np.load(file);g=item['grid'];cases[file.stem]=(g,{'resolution':.3,'origin':[0.,0.]},item['start'].tolist(),item['goal'].tolist(),g.copy())
footprint='[[0.20,0.145],[0.20,-0.145],[-0.35,-0.145],[-0.35,0.145]]'
def metrics(path,grid,meta,start):
 p=np.loadtxt(path);ds=np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1);arc=np.r_[0,np.cumsum(ds)];dyaw=np.angle(np.exp(1j*np.diff(p[:,2])));moving=ds>1e-6
 j=np.searchsorted(arc,10);j=min(j,len(p)-1)
 r=meta['resolution'];ox,oy=meta['origin'][:2];xy=np.floor((p[:,:2]-[ox,oy])/r).astype(int);edt=distance_transform_edt(grid<254)*r;clear=edt[xy[:,1],xy[:,0]]
 # Minimum Euclidean distance of occupied cell centres to the swept padded rectangle.
 from scipy.spatial import cKDTree
 yy,xx=np.where(grid==254);obstacles=np.column_stack([ox+(xx+.5)*r,oy+(yy+.5)*r]);tree=cKDTree(obstacles)
 closest=[];colliding=0
 for x,y,th,_ in p:
  c,s=math.cos(th),math.sin(th);cx,cy=x-.075*c,y-.075*s;idx=tree.query_ball_point([cx,cy],1.2)
  if not idx:closest.append(1.2);continue
  q=obstacles[idx]-[cx,cy];bx=q[:,0]*c+q[:,1]*s;by=-q[:,0]*s+q[:,1]*c
  dist=np.hypot(np.maximum(np.abs(bx)-.325-r*.5*(abs(c)+abs(s)),0),np.maximum(np.abs(by)-.195-r*.5*(abs(c)+abs(s)),0))
  closest.append(float(np.min(dist)));colliding+=int(np.min(dist)<1e-8)
 signs=np.sign(dyaw[(abs(dyaw)>1e-4)&moving]);reversals=int(np.count_nonzero(np.diff(signs)))
 heading=p[:-1,2]+dyaw/2;forward=np.sum(np.diff(p[:,:2],axis=0)*np.column_stack([np.cos(heading),np.sin(heading)]),axis=1);reverse=float(np.sum(ds[(forward < -1e-4)&(ds>.005)]))
 return {'points':len(p),'length_m':float(arc[-1]),'first10m_delta_x':float(p[j,0]-p[0,0]),'first10m_max_abs_delta_x':float(np.max(abs(p[:j+1,0]-p[0,0]))),'turn_total_rad':float(np.sum(abs(dyaw))),'moving_turn_total_rad':float(np.sum(abs(dyaw[moving]))),'moving_turn_reversals':reversals,'reverse_segment_length_m':reverse,'moving_curvature_p95':float(np.quantile(abs(dyaw[moving]/ds[moving]),.95)) if np.any(moving) else 0.,'pivot_angle_rad':float(np.sum(abs(dyaw[~moving]))),'center_clearance_min_m':float(np.min(clear)),'first10m_center_clearance_min_m':float(np.min(clear[:j+1])),'body_clearance_conservative_min_m':min(closest),'first10m_body_clearance_conservative_min_m':min(closest[:j+1]),'conservative_sat_collision_poses':colliding,'native_collision_poses':int(np.sum(p[:,3]>=254))}
results=[]
for name in args.cases.split(','):
 raw,meta,start,goal,recorded=cases[name];r=meta['resolution'];ox,oy=meta['origin'][:2];rawfile=OUT/(name+'.raw');raw.tofile(rawfile)
 for profile in args.profiles.split(','):
  radius,scaling,extra=profiles[profile];label=os.environ.get('PLANNER_VARIANT','');prefix=OUT/(name+'_'+label+profile);params=planner.copy();params.update(extra)
  cm={'global_frame':'map','robot_base_frame':'nav_base','rolling_window':False,'plugins':['inflation_layer'],'footprint':footprint,'footprint_padding':.05,'resolution':float(r),'width':int(math.ceil(raw.shape[1]*r)),'height':int(math.ceil(raw.shape[0]*r)),'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':radius,'inflation_layer.cost_scaling_factor':scaling}
  config={'nav17_planner':{'ros__parameters':params},'/planner_audit_costmap/planner_audit_costmap':{'ros__parameters':cm}}
  cfg=prefix.with_suffix('.yaml');cfg.write_text(yaml.safe_dump(config));inp=f'{raw.shape[1]} {raw.shape[0]} {r} {ox} {oy} {rawfile} {prefix}\n'+ ' '.join(map(str,start+goal))+'\n'
  wall=time.monotonic();run=subprocess.run([os.environ.get('PLANNER_NATIVE',str(OUT/'native_build/planner_native')),'--ros-args','--params-file',str(cfg)],input=inp,text=True,capture_output=True,timeout=35);wall=time.monotonic()-wall
  prefix.with_suffix('.log').write_text(run.stdout+run.stderr);lines=[l for l in run.stdout.splitlines() if l.startswith(('RESULT','FAILED'))];rec=dict(case=name,profile=label+profile,exit=run.returncode,outcome=lines[-1] if lines else 'NO_RESULT',wall_s=wall,start=start,goal=goal)
  if prefix.with_suffix('.costmap').exists():
   effective=np.fromfile(prefix.with_suffix('.costmap'),np.uint8).reshape(raw.shape);rec['lethal_changed_cells']=int(np.sum((effective==254)!=(raw==254)));rec['inscribed_253_cells']=int(np.sum(effective==253));rec['unknown_changed_cells']=int(np.sum((effective==255)!=(raw==255)));rec['recorded_grid_different_cells']=int(np.sum(effective!=recorded));rec['cost_unique']=np.unique(effective).tolist()
  if lines and lines[-1].startswith('RESULT'):
   rec['planning_ms']=float(lines[-1].split()[-1]);rec.update(metrics(prefix.with_suffix('.path'),raw,meta,start))
  checks=[l for l in run.stdout.splitlines() if l.startswith('CHECK ')]
  if checks:
   fields=checks[-1].split();rec.update(dense_interpolated_collisions=int(fields[1]),dense_tangent_collisions=int(fields[2]),max_path_step_m=float(fields[3]))
  results.append(rec);prefix.with_suffix('.result.json').write_text(json.dumps(rec,indent=2));print(json.dumps(rec),flush=True)
  (OUT/'results_latest.json').write_text(json.dumps(results,indent=2))
(OUT/('results_'+args.cases.replace(',','_')+'.json')).write_text(json.dumps(results,indent=2))
os.sync()
