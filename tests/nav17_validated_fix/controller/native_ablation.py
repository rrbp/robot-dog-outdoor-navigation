"""Native C++ controller + recorded perturbations + delayed synthetic body.
No actuator, sensor, launch, or production overlay is created.
"""
import os,json,math,copy,subprocess
from pathlib import Path
import numpy as np,yaml
from map_transition import connector
assert os.environ.get('ROS_DOMAIN_ID')=='186' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
ROOT=Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'runs/nav17_validated_fix_20261117/candidate_controller';OUT.mkdir(exist_ok=True)
S=json.loads((ROOT/'runs/nav_review_20261117_11/stalls/small_topics.json').read_text())
TFDATA=json.loads((ROOT/'runs/nav_review_20261117_11/start_bias/paths_tf.json').read_text())
FIELD=ROOT/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec'
PARAM=yaml.safe_load((FIELD/'nav2_runtime_parameters.yaml').read_text())['/controller_server']['ros__parameters']
OD=np.array([[t,*[v[k] for k in ['x','y','yaw','vx','vy','wz']]] for t,v in S['/navigation/odom']])
noise=OD[(OD[:,0]>=1794885491.395)&(OD[:,0]<=1794885494.095)].copy();noise[:,0]-=noise[0,0]
def angle(x):return math.atan2(math.sin(x),math.cos(x))
def to_map(p,shift):
 c,s=math.cos(shift[2]),math.sin(shift[2]);dx,dy=np.asarray(p[:2])-shift[:2];return np.array([c*dx+s*dy,-s*dx+c*dy,angle(p[2]-shift[2])])
def to_odom(p,shift):
 c,s=math.cos(shift[2]),math.sin(shift[2]);return np.array([c*p[0]-s*p[1]+shift[0],s*p[0]+c*p[1]+shift[1],angle(p[2]+shift[2])])
def recorded_tf_sequence(start):
 tr=np.array([[v[0],v[4],v[5],math.atan2(2*(v[10]*v[9]+v[7]*v[8]),1-2*(v[8]**2+v[9]**2))] for v in TFDATA['/tf'] if v[2:4]==['map','nav_odom']]);initial=tr[max(0,np.searchsorted(tr[:,0],start,side='right')-1)];p0=np.array([np.interp(start,OD[:,0],OD[:,j]) for j in [1,2,3]]);pmap=to_odom(p0,initial[1:]);rows=[]
 for t,x,y,th in tr:
  if not start-1<=t<=start+40:continue
  local=to_map(to_map(pmap,np.array([x,y,th])),p0);rows.append([t-start,*local])
 return np.array(rows)
def nearest(p,path):
 P=np.array(path);A=P[:-1,:2];V=P[1:,:2]-A;ds=np.sum(V*V,axis=1);valid=ds>1e-10;A=A[valid];V=V[valid];ds=ds[valid]
 u=np.clip(np.sum((p[:2]-A)*V,axis=1)/ds,0,1);feet=A+V*u[:,None];err=np.linalg.norm(feet-p[:2],axis=1);i=int(err.argmin());return float(err[i]),angle(p[2]-math.atan2(V[i,1],V[i,0]))
def route(start,goal,initial_yaw=None):
 x,y,yaw=start;gx,gy,gh=goal;heading=math.atan2(gy-y,gx-x);p=[];delta=angle(heading-yaw)
 for u in np.linspace(0,1,max(2,int(abs(delta)/.025)+1)):p.append([x,y,yaw+u*delta])
 for u in np.linspace(0,1,max(2,int(math.hypot(gx-x,gy-y)/.025)+1))[1:]:p.append([x+(gx-x)*u,y+(gy-y)*u,heading])
 delta=angle(gh-heading)
 if abs(delta)>1e-4:
  for u in np.linspace(0,1,max(2,int(abs(delta)/.025)+1))[1:]:p.append([gx,gy,heading+u*delta])
 return np.array(p)
def config(tag,lookahead=None):
 p=copy.deepcopy(PARAM)
 p.update({'goal_checker.xy_goal_tolerance':.25,'goal_checker.yaw_goal_tolerance':.25,'goal_checker.stateful':False})
 if isinstance(lookahead,str) and lookahead.startswith('T'):p['FollowPath.lookahead_time']=float(lookahead[1:])
 elif lookahead:p['FollowPath.min_lookahead_dist']=lookahead
 cfg={'native_nav17':{'ros__parameters':p},'/audit_costmap/audit_costmap':{'ros__parameters':{'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'nav_odom','robot_base_frame':'nav_base','resolution':.05,'footprint':'[[.20,.145],[.20,-.145],[-.35,-.145],[-.35,.145]]','footprint_padding':.05}}}
 f=OUT/(tag+'.yaml');f.write_text(yaml.safe_dump(cfg));return f
class Native:
 def __init__(self,variant,tag,lookahead=None):
  self.log=(OUT/(tag+'.log')).open('w');self.p=subprocess.Popen([str(OUT/'build'/variant),'--ros-args','--params-file',str(config(tag,lookahead))],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1,env=dict(os.environ,REFERENCE_AUDIT=str(OUT/(tag+'_reference.jsonl'))))
 def call(self,t,pose,vel,grid,path,shift=(0,0,0)):
  n=len(path);self.p.stdin.write(' '.join(map(str,[t,*pose,*vel,400,400,.05,-8.,-8.,str(grid),n,*shift]))+'\n')
  for r in path:self.p.stdin.write(' '.join(map(str,r))+'\n')
  self.p.stdin.flush()
  while True:
   line=self.p.stdout.readline()
   if not line:raise RuntimeError('native executable exited: '+str(self.p.poll()))
   if line.startswith(('OUTPUT','ERROR','DONE')):break
  if line.startswith('OUTPUT'):return np.array(list(map(float,line.split()[2:5]))),None,False
  return np.zeros(3),line.strip() if line.startswith('ERROR') else None,line.startswith('DONE')
 def close(self):self.p.stdin.close();self.p.wait(timeout=15);self.log.close()
def make_grid(tag,obstacles):
 g=np.zeros((400,400),np.uint8)
 for x,y,r in obstacles:
  xx,yy=np.meshgrid(-8+(np.arange(400)+.5)*.05,-8+(np.arange(400)+.5)*.05);g[(xx-x)**2+(yy-y)**2<r*r]=254
 if obstacles:assert np.any(g==254),('empty obstacle fixture',tag,obstacles)
 f=OUT/(tag+'_grid.bin');g.tofile(f);return f,g
def body_clearance(pose,cells):
 if len(cells)==0:return False,float('inf')
 x,y,th=pose;c,s=math.cos(th),math.sin(th);hx,hy,r=.325,.195,.025;center=np.array([x-.075*c,y-.075*s]);d=cells-center
 ux=d[:,0]*c+d[:,1]*s;uy=-d[:,0]*s+d[:,1]*c;ac,ass=abs(c),abs(s)
 hit=np.any((abs(d[:,0])<=hx*ac+hy*ass+r)&(abs(d[:,1])<=hx*ass+hy*ac+r)&(abs(ux)<=hx+r*(ac+ass))&(abs(uy)<=hy+r*(ac+ass)))
 if hit:return True,0.
 distances=[]
 for dx,dy in [(-r,-r),(-r,r),(r,r),(r,-r)]:
  u=ux+dx*c+dy*s;v=uy-dx*s+dy*c;distances.append(np.hypot(np.maximum(abs(u)-hx,0),np.maximum(abs(v)-hy,0)))
 for u,v in [(-hx,-hy),(-hx,hy),(hx,hy),(hx,-hy)]:
  corner=center+np.array([u*c-v*s,u*s+v*c]);delta=abs(cells-corner);distances.append(np.hypot(np.maximum(delta[:,0]-r,0),np.maximum(delta[:,1]-r,0)))
 return False,float(np.min(distances))
def run(variant,scenario,lookahead=None):
 sign=-1 if scenario.endswith('_right') else 1;noise_on=scenario in ['recorded_left','recorded_right'] or scenario.startswith(('stale','drift','final'))
 theta=sign*.7219;pose=np.zeros(3);vel=np.zeros(3);goal=np.array([4*math.cos(theta),4*math.sin(theta),theta]);obstacles=[];shift=np.zeros(3)
 if scenario.startswith('ideal'):theta=sign*math.pi/2;goal=np.array([0,sign*3,theta])
 if scenario.startswith('pivot_shift'):theta=sign*math.pi/2;goal=np.array([0,sign*3,theta])
 if scenario.startswith('stale'):pose[0]=.7076;vel[0]=.56
 if scenario=='sweep_blocked':theta=math.pi/2;goal=np.array([0,3,theta]);obstacles=[[-.04,-.38,.045]]
 if scenario=='route_blocked':theta=0;goal=np.array([4,0,0]);obstacles=[[1.6,y,.08] for y in np.arange(-.5,.51,.1)]
 if scenario.startswith('shift'):theta=0;goal=np.array([11.,0.,0.])
 if scenario.startswith('shift_goal'):goal=np.array([3.,0.,0.])
 if scenario.startswith('shift_blocked'):obstacles=[[3.4,sign*.35,.06]]
 if scenario.startswith('continuous_tf'):theta=0;goal=np.array([11.,0.,0.]);tf_sequence=recorded_tf_sequence(1794885265.)
 if scenario.startswith('shift_corridor'):obstacles=[[float(x),side,.035] for x in np.arange(.7,10.1,.08) for side in [-.60,.60]]
 if scenario=='zero_turn_near_obstacle':theta=.02;goal=np.array([3*math.cos(theta),3*math.sin(theta),theta]);obstacles=[[-.375,-.225,.01]]
 curve_path=None
 if scenario.startswith('curve'):
  radius=.6 if 'sharp' in scenario else 1.2;theta=math.pi/2;goal=np.array([3+radius,3+radius,theta]);curve_path=[]
  for x in np.linspace(0,3,121):curve_path.append([x,0.,0.])
  for h in np.linspace(0,math.pi/2,81)[1:]:curve_path.append([3+radius*math.sin(h),radius-radius*math.cos(h),h])
  for y in np.linspace(radius,3+radius,121)[1:]:curve_path.append([3+radius,y,theta])
  if 'obstacle' in scenario:obstacles=[[3.,radius,max(.15,radius-.35)]]
 if scenario.startswith('final'):theta=0;goal=np.array([3.,0.,sign*math.pi/2])
 if scenario.startswith('drift_corridor'):
  obstacles=[[float(x*math.cos(theta)-side*math.sin(theta)),float(x*math.sin(theta)+side*math.cos(theta)),.045] for x in np.arange(.7,3.6,.08) for side in [-.52,.52]]
 transition=os.getenv('TRANSITION');tag=variant+'_'+scenario+(('_L'+str(lookahead)) if lookahead else '')+(('_H'+transition) if transition else '');grid,g=make_grid(tag,obstacles);native=Native(variant,tag,lookahead);ys,xs=np.where(g==254);cells=np.column_stack([-8+(xs+.5)*.05,-8+(ys+.5)*.05]);transitions=[]
 path=np.array(curve_path) if curve_path else route(np.zeros(3),goal);active_path=path.copy();original_path=path.copy();sent=np.array([1.,0.,0.]) if scenario.startswith('stale') else np.zeros(3);queued=[];rows=[];errors=[];done=False;turn_start=None;replan_due=None;replans=0;collision=False;min_clearance=float('inf');dt=.05
 try:
  for k in range(900):
   t=k*dt
   if scenario.startswith('continuous_tf'):
    shift=tf_sequence[max(0,np.searchsorted(tf_sequence[:,0],t,side='right')-1),1:].copy()
   if scenario.startswith('pivot_shift') and t>=1:shift[0]=sign*.318
   if scenario.startswith('shift') and t>=5 and shift[1]==0:
    shift[1]=sign*.318
    if transition:
     path,info=connector(to_map(pose,shift),active_path,float(os.getenv('JOIN_DISTANCE','2.0')),lambda p:body_clearance(to_odom(p,shift),cells),transition);transitions.append(info)
     if path is None:errors.append({'t':t,'text':'No collision-free correction connector','speed':float(np.hypot(*vel[:2]))});break
   physical=vel.copy()
   if noise_on and turn_start is not None and 0<=t-turn_start<=noise[-1,0]:
    physical[0]+=float(np.interp(t-turn_start,noise[:,0],noise[:,4]));physical[1]+=sign*float(np.interp(t-turn_start,noise[:,0],noise[:,5]))
   if scenario.startswith('drift') and turn_start is not None and .2<t-turn_start<2.2:physical[0]-=.06
   if scenario.startswith('final') and turn_start is not None and .2<t-turn_start<2.2:physical[0]-=.13
   feedback=physical.copy()
   if replan_due is not None and t>=replan_due:
    path=route(to_map(pose,shift),goal);replan_due=None;replans+=1
   if replan_due is None:
    if len(path):active_path=np.array(path).copy()
    cmd,err,done=native.call(t,pose,feedback,grid,path,shift);path=[]
   else:cmd=np.zeros(3);err=None
   if err:
    errors.append(dict(t=t,text=err,speed=float(np.hypot(*feedback[:2])),pose=pose.tolist()))
    if 'pivot' in err.lower() and 'overlap' not in err.lower() and replans<6:replan_due=t+2.
   if turn_start is None and abs(cmd[2])>.1 and cmd[0]<.01:turn_start=t
   sent+=np.clip(cmd-sent,[-.8*dt,-.8*dt,-1.*dt],[.5*dt,.5*dt,1.*dt]);queued.append(sent.copy());applied=queued[max(0,len(queued)-3)]
   # Field-compatible command latency and forward scale; motion here is synthetic.
   target=applied*np.array([.56,1.,1.]);vel+=(target-vel)*(1-np.exp(-dt/np.array([.15,.15,.10])))
   c,s=math.cos(pose[2]),math.sin(pose[2]);pose[:2]+=dt*np.array([c*physical[0]-s*physical[1],s*physical[0]+c*physical[1]]);pose[2]+=dt*physical[2]
   hit,clearance=body_clearance(pose,cells);collision=collision or hit;min_clearance=min(min_clearance,clearance)
   error,headingerr=nearest(to_map(pose,shift),active_path);original_error,_=nearest(to_map(pose,shift),original_path);rows.append([t,*pose,*physical,*cmd,*sent,error,headingerr,original_error])
   if done or (len(errors)>60):break
 finally:native.close()
 a=np.array(rows);np.save(OUT/(tag+'.npy'),a);motion=a[a[:,7]>.03];reverse=np.sign(a[np.abs(a[:,9])>.08,9]);firstforward=next((float(r[0]) for r in a if r[7]>.05),None)
 # Signed distance to final straight segment, measured only during translation.
 cross=motion[:,13] if len(motion) else np.zeros(1)
 out=dict(variant=variant,scenario=scenario,lookahead=lookahead,done=done,duration_s=float(a[-1,0]),errors=errors,replans=replans,collision=collision,first_forward_s=firstforward,position_error_m=float(np.linalg.norm(pose[:2]-to_odom(goal,shift)[:2])),yaw_error_rad=abs(angle(pose[2]-goal[2]-shift[2])),wz_peak=float(abs(a[:,9]).max()),wz_reversals_gt08=int(np.sum(reverse[1:]!=reverse[:-1])),cross_track_rms_m=float(np.sqrt(np.mean(cross**2))),heading_error_while_forward_max_deg=float(np.degrees(abs(motion[:,14]).max())) if len(motion) else None,vy_command_max=float(abs(a[:,8]).max()),max_vx_command=float(abs(a[:,7]).max()),max_delta_wz_command=float(abs(np.diff(a[:,9])).max()))
 out.update(original_path_rms_m=float(np.sqrt(np.mean(motion[:,15]**2))) if len(motion) else 0.,minimum_body_clearance_m=min_clearance if math.isfinite(min_clearance) else None)
 out['transitions']=transitions
 if scenario.startswith('shift'):
  post=a[a[:,0]>=5];outside=np.where(post[:,15]>.03)[0];j=min(int(outside[-1])+1,len(post)-1) if len(outside) else 0
  out['map_shift']=dict(peak_cross_track_m=float(post[:,15].max()),recovered_within_3cm_s=float(post[j,0]-5),distance_to_recover_m=float(np.linalg.norm(np.diff(post[:j+1,1:3],axis=0),axis=1).sum()),peak_heading_deg=float(np.degrees(abs(post[:,3]).max())),overshoot_m=max(0.,float(np.max(sign*post[:,2]-abs(shift[1])))),post_rms_m=float(np.sqrt(np.mean(post[:,15]**2))))
  if post[-1,15]>.03:out['map_shift'].update(recovered_within_3cm_s=None,distance_to_recover_m=None)
 if scenario.startswith('continuous_tf'):
  (OUT/(tag+'_tf.json')).write_text(json.dumps(tf_sequence.tolist()));out['recorded_tf_samples']=len(tf_sequence)
 (OUT/(tag+'.json')).write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items() if k!='errors'}),flush=True);return out
def recorded_replay(variant):
 tag=variant+'_recorded_replay';grid,_=make_grid(tag,[]);native=Native(variant,tag);rows=[];errors=[]
 base=np.array([np.interp(1794885491.395,OD[:,0],OD[:,j]) for j in [1,2,3]]);c,s=math.cos(base[2]),math.sin(base[2])
 plan=[r for r in TFDATA['/plan_smoothed'] if r[0]<=1794885491.395][-1];tr=[r for r in TFDATA['/tf'] if r[0]<=1794885491.395 and r[2:4]==['map','nav_odom']][-1]
 qx,qy,qz,qw=tr[7:11];th=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz));ct,st=math.cos(th),math.sin(th);path=[]
 for x,y,z,h in plan[3]:
  dx,dy=x-tr[4],y-tr[5];nx,ny=ct*dx+st*dy-base[0],-st*dx+ct*dy-base[1];path.append([c*nx+s*ny,-s*nx+c*ny,angle(h-th-base[2])])
 try:
  for t in np.arange(0,3.01,.05):
   raw=np.array([np.interp(1794885491.395+t,OD[:,0],OD[:,j]) for j in range(1,7)]);dx,dy=raw[:2]-base[:2];p=[c*dx+s*dy,-s*dx+c*dy,angle(raw[2]-base[2])]
   cmd,err,done=native.call(t,p,raw[3:],grid,path);path=[];rows.append([t,*p,*raw[3:],*cmd]);
   if err:errors.append([t,err])
 finally:native.close()
 a=np.array(rows);out=dict(variant=variant,rows=len(rows),zero_yaw_frames=int(sum(abs(a[:,9])<1e-9)),nonzero_yaw_frames=int(sum(abs(a[:,9])>.05)),errors=errors);np.save(OUT/(tag+'.npy'),a);(OUT/(tag+'.json')).write_text(json.dumps(out,indent=2));print('REPLAY',json.dumps(out),flush=True);return out
if __name__=='__main__':
 variants=os.getenv('VARIANTS','baseline,brake,reanchor,combined').split(',');scenarios=os.getenv('SCENARIOS','ideal_left,ideal_right,recorded_left,recorded_right,drift_left,stale_left,sweep_blocked,route_blocked').split(',');results=[]
 for v in variants:
  if os.getenv('REPLAY','1')=='1':results.append(recorded_replay(v))
  for s in scenarios:results.append(run(v,s,os.getenv('LOOKAHEAD')))
 if os.getenv('SHIFT','0')=='1':
  for s in ['shift_left','shift_right','shift_corridor_left','shift_corridor_right']:
   for l in [None,1.2,1.4,'T2.0','T2.5']:results.append(run('combined',s,l))
 (OUT/'ablation_results.json').write_text(json.dumps(results,indent=2));os.sync()
