"""Native controller, recorded path/map, Python OPEN_LOOP smoothing model and
delayed synthetic body. Smoothing limits match field parameters; it is not the
ROS velocity_smoother process. No actuator publisher.
"""
import os,json,copy,subprocess,math,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from PIL import Image
from scipy.signal import savgol_filter
assert os.environ['ROS_DOMAIN_ID']=='195' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');run=root/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4';out=root/'runs/nov16_current_recheck_20261117/tracking'/os.getenv('TRACK_OUT','closed_loop');out.mkdir(exist_ok=True,parents=True)
d=json.loads((root/'runs/nov16_current_recheck_20261117/inputs/recheck_motion.json').read_text());od=np.array([[t,*v]for t,v in d['/navigation/odom']]);path=np.array(d['/plan_smoothed'][-1][1]['points']);path[:,:2]-=[-3.79811668943451,2.095867143307267];arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
if os.getenv('TRACK_END_Y'):
 end_y=float(os.environ['TRACK_END_Y']); start_j=np.argmin(np.linalg.norm(path[:,:2]-od[np.searchsorted(od[:,0],float(os.getenv('TRACK_T0','1794835595')))][:2+1][1:3],axis=1));end_j=start_j+np.argmin(abs(path[start_j:,1]-end_y));path=path[:end_j+1];arc=arc[:end_j+1]
tt=np.arange(1794835488,1794835665,.05);pp=np.array([np.interp(tt,od[:,0],od[:,j])for j in [1,2,4]]).T;pp[:,2]=np.unwrap(pp[:,2]);dv=np.stack([savgol_filter(pp[:,j],9,2,deriv=1,delta=.05)for j in range(3)],axis=1);cc,ss=np.cos(pp[:,2]),np.sin(pp[:,2]);physical=np.c_[cc*dv[:,0]+ss*dv[:,1],-ss*dv[:,0]+cc*dv[:,1],dv[:,2]];sensor=np.array([np.interp(tt,od[:,0],od[:,j])for j in [5,6,7]]).T;residual=sensor-physical
def merge(a,b):
 c=copy.deepcopy(a)
 for k,v in b.items():c[k]=merge(c.get(k,{}),v) if isinstance(v,dict) else copy.deepcopy(v)
 return c
params={'FollowPath':{}} # Parameters loaded per variant from archived or currently installed profile.
from outdoor_navigation.field_profile import write_field_profile
current_dir=out/'current_profile';current_dir.mkdir(exist_ok=True)
current_files,_,_=write_field_profile(current_dir)
current_cfg=yaml.safe_load(Path(current_files['robot_params_file']).read_text())['controller_server']['ros__parameters']
historical=yaml.safe_load((root/'runs/nav_fix_20261117/tracking_final_10/baseline.yaml').read_text())['nov13_mppi']['ros__parameters']

mapyaml=next((root/'maps').glob('1511*_454df17a1f50/nav_grid.yaml'));md=yaml.safe_load(mapyaml.read_text());pix=np.flipud(np.array(Image.open(mapyaml.parent/md['image'])));g=np.where(pix<80,254,np.where(pix>240,0,255)).astype('uint8');gfile=out/'recorded_static.bin';g.tofile(gfile);ny,nx=g.shape;res=md['resolution'];origin=np.array(md['origin'][:2])-[-3.79811668943451,2.095867143307267]
maps=json.loads((root/'runs/nav_fix_20261117/tracking_maps/maps.json').read_text()) if os.getenv('TRACK_LOCAL','0')=='1' else []
map_poses=np.array([[np.interp(m[0],od[:,0],od[:,j])for j in [1,2]]for m in maps]) if maps else None
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
def closest(p):
 a=path[:-1,:2];v=np.diff(path[:,:2],axis=0);l=np.sum(v*v,axis=1);u=np.clip(np.sum((p-a)*v,axis=1)/np.maximum(l,1e-15),0,1);q=a+v*u[:,None];dist=np.sum((q-p)**2,axis=1);dist[l<1e-12]=np.inf;i=int(dist.argmin());normal=np.array([-v[i,1],v[i,0]])/np.sqrt(l[i]);return i,float((p-q[i])@normal),float(np.arctan2(v[i,1],v[i,0]))
variants=json.loads(os.getenv('TRACK_VARIANTS','["baseline","cm_fix","forward","filter","angle"]'));results={}
for variant in variants:
 cfg=copy.deepcopy(params);f=cfg['FollowPath'];f['regenerate_noises']=False
 if variant in ['forward','filter','angle','rpp']:f.update(motion_model='DiffDrive',vy_max=0.,vy_std=0.)
 if variant in ['forward','rpp']:f.update(vx_min=0.,vy_std=0.,vy_max=0.,motion_model='DiffDrive')
 if variant=='rpp':f.update(tracking_plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',desired_linear_vel=.55,lookahead_dist=.9,min_lookahead_dist=.9,max_lookahead_dist=1.6,lookahead_time=1.5,rotate_to_heading_angular_vel=.4,transform_tolerance=.1,use_velocity_scaled_lookahead_dist=True,min_approach_linear_velocity=.08,approach_velocity_scaling_dist=1.5,use_collision_detection=True,max_allowed_time_to_collision_up_to_carrot=1.,use_regulated_linear_velocity_scaling=True,use_cost_regulated_linear_velocity_scaling=False,regulated_linear_scaling_min_radius=1.5,regulated_linear_scaling_min_speed=.15,use_rotate_to_heading=True,rotate_to_heading_min_angle=.45,max_angular_accel=1.,allow_reversing=False,use_interpolation=True)
 if variant=='angle':f['PathAngleCritic'].update(enabled=True,mode=0,cost_weight=4.,max_angle_to_furthest=.2)
 f['vx_max']=float(os.getenv('TRACK_VMAX','1'));f['desired_linear_vel']=f['vx_max']
 flat={}
 def flatten(a,pre=''):
  for k,v in a.items():
   if isinstance(v,dict):flatten(v,pre+k+'.')
   else:flat[pre+k]=v
 flatten(cfg)
 flat=copy.deepcopy(historical)
 if variant=='rpp':
  flat={};flatten(current_cfg)
  flat['FollowPath.regenerate_noises']=False
 cap=float(os.getenv('TRACK_VMAX','1'))
 flat['FollowPath.vx_max']=cap;flat['FollowPath.desired_linear_vel']=cap
 f['vx_max']=cap
 cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'nav_odom','robot_base_frame':'nav_base','resolution':float(res),'footprint':'[[.20,.145],[.20,-.145],[-.35,-.145],[-.35,.145]]','footprint_padding':.05}
 file=out/f'{variant}.yaml';file.write_text(yaml.safe_dump({'nov13_mppi':{'ros__parameters':flat},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}));log=(out/f'{variant}.log').open('w');env=dict(os.environ,ABLATION_SEED='11',TRACK_PLUGIN='nav2_mppi_controller::MPPIController' if variant in ['baseline','cm_fix'] else 'outdoor_navigation::ForwardSegmentController');p=subprocess.Popen([str(root/'runs/nav_fix_20261117/tracking_harness_build/tracking_controller'),'--ros-args','--params-file',str(file)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1,env=env)
 t0=float(os.getenv('TRACK_T0','1794835585'));oo=od[np.searchsorted(od[:,0],t0)];pose=oo[[1,2,4]].copy();velocity=oo[5:8].copy();state=[];cmds=[];applied=np.zeros(3);rows=[];errs=[];dt=.01;held=oo[5:8].copy();last_control=-999;last_feedback=-999;feedback=pose.copy();measured=velocity.copy();cm_period=.1 if variant=='baseline' else .05;cm_delay=.125 if variant=='baseline' else .0015;last_release=-999;sent=np.zeros(3);released=[];filt=[];smoothed=np.zeros(3);reached=False;arrival=None
 import time as _time
 _time.sleep(.3)
 (out/f'{variant}_loaded_libraries.txt').write_text(''.join(l for l in Path(f'/proc/{p.pid}/maps').read_text().splitlines(True) if 'libforward_segment_controller' in l or 'libmppi_controller' in l))
 try:
  for k in range(int(float(os.getenv('TRACK_DURATION','70'))/dt)):
   t=k*dt;state.append([t,*pose,*velocity])
   # Navigation pose is sampled at 10Hz and available 36ms after source time.
   if t-last_feedback>=.099999:
    last_feedback=t;s=state[max(0,len(state)-5)];feedback=np.array(s[1:4]);measured=np.array(s[4:7]);
    if os.getenv('TRACK_NOISE','0')=='1':measured+=np.array([np.interp(t0+t,tt,residual[:,j])for j in range(3)])
    filt.append(measured.copy())
    if variant=='filter':measured[2]=np.mean(np.array(filt[-3:])[:,2])
   if t-last_control>=.049999:
    last_control=t;i,_,_=closest(feedback[:2]);plan=path[i:] if k==0 else np.zeros((0,3))
    gm=maps[int(np.argmin(np.linalg.norm(map_poses-feedback[:2],axis=1)))][1:] if maps else [nx,ny,res,*origin,str(gfile)]
    pkt=[[t,*feedback,*measured,*gm,len(plan)],*plan.tolist(),path[-1,:2].tolist()];p.stdin.write(''.join(' '.join(map(str,x))+'\n'for x in pkt));p.stdin.flush()
    while True:
     line=p.stdout.readline()
     if not line:raise RuntimeError('optimizer exited')
     if line.startswith(('OUTPUT','ERROR')):break
    if line.startswith('ERROR'):errs.append([t,line]);break
    cmd=np.array(list(map(float,line.split()[2:5])));cmd=np.clip(cmd,[-.1,-.5,-.4],[f['vx_max'],.5,.4]);
    if np.linalg.norm(pose[:2]-path[-1,:2])<.25 and abs(wrap(pose[2]-path[-1,2]))<.25:reached=True;arrival=t if arrival is None else arrival
    if reached:cmd[:]=0
    if os.getenv('TRACK_SMOOTHER','1')=='1':
     smoothed+=np.clip(cmd-smoothed,[-.8*.05,-.8*.05,-1.*.05],[.5*.05,.5*.05,1.*.05]);cmd=smoothed.copy()
    cmds.append((t,cmd.copy()))
   if t-last_release>=cm_period-1e-6:
    last_release=t;ready=[v for ts,v in cmds if ts<=t-cm_delay+1e-9]
    if ready:sent=ready[-1];released.append((t,sent.copy()))
   ready=[v for ts,v in released if ts<=t-.09+1e-9]
   if ready:applied=ready[-1]
   # Velocity follows the sent command, with finite acceleration and 90ms delay.
   if os.getenv('TRACK_NOISE','0')=='1':velocity+=(applied*np.array([1.,1.3,.98])+[0.,.005,0.]-velocity)*(1-np.exp(-dt/np.array([.2,.22,.1])))
   else:velocity+=np.clip(applied-velocity,[-.8*dt,-.8*dt,-1.*dt],[.5*dt,.5*dt,1.*dt])
   c,s=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=dt*np.array([c*velocity[0]-s*velocity[1],s*velocity[0]+c*velocity[1]]);pose[2]+=dt*velocity[2]
   i,e,h=closest(pose[:2]);rows.append([t,*pose,*velocity,*sent,e,wrap(pose[2]-h)])
   if reached and t-arrival>2:break
 finally:p.stdin.close();p.wait(timeout=15);log.close()
 a=np.array(rows);np.save(out/f'{variant}.npy',a);mask=(a[:,2]>-35+(-2.095867143307267))&(a[:,2]<-10+(-2.095867143307267));mask=mask if mask.any() else a[:,0]>20
 signs=np.sign(a[mask,9]);signs=signs[np.abs(a[mask,9])>.08];reversals=int(np.sum(signs[1:]!=signs[:-1]))
 result={'goal_reached':reached,'arrival_s':arrival,'vmax':f['vx_max'],'speed_mean':float(a[mask,4].mean()),'yaw_reversals_gt_08':reversals,'angular_peak':float(abs(a[mask,9]).max()),'samples':len(a),'errors':errs,'rms':float(np.sqrt(np.mean(a[mask,10]**2))),'max':float(abs(a[mask,10]).max()),'p2p':float(np.ptp(a[mask,10])),'heading_max_deg':float(np.degrees(abs(a[mask,11]).max())),'final':a[-1].tolist()};results[variant]=result;print(variant,json.dumps(result),flush=True)
(out/'results.json').write_text(json.dumps(results,indent=2))
