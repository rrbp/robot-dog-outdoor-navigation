"""Native optimizer, recorded path/map, delayed synthetic body. No actuator publisher."""
import os,json,copy,subprocess,math,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from PIL import Image
from scipy.signal import savgol_filter
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');run=root/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4';out=root/'runs/nav_fix_20261117'/os.getenv('TRACK_OUT','tracking');out.mkdir(exist_ok=True,parents=True)
d=json.loads(Path('/tmp/recheck_motion.json').read_text());od=np.array([[t,*v]for t,v in d['/navigation/odom']]);path=np.array(d['/plan_smoothed'][-1][1]['points']);path[:,:2]-=[-3.79811668943451,2.095867143307267];arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
tt=np.arange(1794835488,1794835665,.05);pp=np.array([np.interp(tt,od[:,0],od[:,j])for j in [1,2,4]]).T;pp[:,2]=np.unwrap(pp[:,2]);dv=np.stack([savgol_filter(pp[:,j],9,2,deriv=1,delta=.05)for j in range(3)],axis=1);cc,ss=np.cos(pp[:,2]),np.sin(pp[:,2]);physical=np.c_[cc*dv[:,0]+ss*dv[:,1],-ss*dv[:,0]+cc*dv[:,1],dv[:,2]];sensor=np.array([np.interp(tt,od[:,0],od[:,j])for j in [5,6,7]]).T;residual=sensor-physical
def merge(a,b):
 c=copy.deepcopy(a)
 for k,v in b.items():c[k]=merge(c.get(k,{}),v) if isinstance(v,dict) else copy.deepcopy(v)
 return c
params={}
for p in [root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',run/'nav2_lite3_field.yaml',root/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
 y=yaml.safe_load(p.read_text());params=merge(params,y.get('controller_server',{}).get('ros__parameters',{}))
mapyaml=root/'maps/1511新图_454df17a1f50/nav_grid.yaml';md=yaml.safe_load(mapyaml.read_text());pix=np.flipud(np.array(Image.open(mapyaml.parent/md['image'])));g=np.where(pix<80,254,np.where(pix>240,0,255)).astype('uint8');gfile=out/'recorded_static.bin';g.tofile(gfile);ny,nx=g.shape;res=md['resolution'];origin=np.array(md['origin'][:2])-[-3.79811668943451,2.095867143307267]
maps=json.loads((root/'runs/nav_fix_20261117/tracking_maps/maps.json').read_text()) if os.getenv('TRACK_LOCAL','0')=='1' else []
map_poses=np.array([[np.interp(m[0],od[:,0],od[:,j])for j in [1,2]]for m in maps]) if maps else None
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
def closest(p):
 a=path[:-1,:2];v=np.diff(path[:,:2],axis=0);l=np.sum(v*v,axis=1);u=np.clip(np.sum((p-a)*v,axis=1)/np.maximum(l,1e-15),0,1);q=a+v*u[:,None];dist=np.sum((q-p)**2,axis=1);dist[l<1e-12]=np.inf;i=int(dist.argmin());normal=np.array([-v[i,1],v[i,0]])/np.sqrt(l[i]);return i,float((p-q[i])@normal),float(np.arctan2(v[i,1],v[i,0]))
variants=json.loads(os.getenv('TRACK_VARIANTS','["baseline","cm_fix","forward","filter","angle"]'));results={}
for variant in variants:
 cfg=copy.deepcopy(params);f=cfg['FollowPath'];f['regenerate_noises']=False
 if variant in ['forward','filter','angle']:f.update(motion_model='DiffDrive',vy_max=0.,vy_std=0.)
 if variant=='angle':f['PathAngleCritic'].update(enabled=True,mode=0,cost_weight=4.,max_angle_to_furthest=.2)
 flat={}
 def flatten(a,pre=''):
  for k,v in a.items():
   if isinstance(v,dict):flatten(v,pre+k+'.')
   else:flat[pre+k]=v
 flatten(cfg)
 cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'nav_odom','robot_base_frame':'nav_base','resolution':float(res),'footprint':'[[.20,.145],[.20,-.145],[-.35,-.145],[-.35,.145]]','footprint_padding':.05}
 file=out/f'{variant}.yaml';file.write_text(yaml.safe_dump({'nov13_mppi':{'ros__parameters':flat},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}));log=(out/f'{variant}.log').open('w');env=dict(os.environ,ABLATION_SEED='11');p=subprocess.Popen([str(root/'runs/nav_ablation_20261114/build/control'),'--ros-args','--params-file',str(file)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1,env=env)
 t0=float(os.getenv('TRACK_T0','1794835585'));oo=od[np.searchsorted(od[:,0],t0)];pose=oo[[1,2,4]].copy();velocity=oo[5:8].copy();state=[];cmds=[];applied=np.zeros(3);rows=[];errs=[];dt=.01;held=oo[5:8].copy();last_control=-999;last_feedback=-999;feedback=pose.copy();measured=velocity.copy();cm_period=.1 if variant=='baseline' else .05;cm_delay=.125 if variant=='baseline' else 0.;last_release=-999;sent=np.zeros(3);released=[];filt=[]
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
    last_control=t;i,_,_=closest(feedback[:2]);end=max(i+2,np.searchsorted(arc,arc[i]+f['prune_distance'],side='right'));plan=path[i:end]
    gm=maps[int(np.argmin(np.linalg.norm(map_poses-feedback[:2],axis=1)))][1:] if maps else [nx,ny,res,*origin,str(gfile)]
    pkt=[[t,*feedback,*measured,*gm,len(plan)],*plan.tolist(),path[-1,:2].tolist()];p.stdin.write(''.join(' '.join(map(str,x))+'\n'for x in pkt));p.stdin.flush()
    while True:
     line=p.stdout.readline()
     if not line:raise RuntimeError('optimizer exited')
     if line.startswith(('OUTPUT','ERROR')):break
    if line.startswith('ERROR'):errs.append([t,line]);break
    cmd=np.array(list(map(float,line.split()[2:5])));cmd=np.clip(cmd,[-.35,-.5,-.4],[1.,.5,.4]);cmds.append((t,cmd.copy()))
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
 finally:p.stdin.close();p.wait(timeout=15);log.close()
 a=np.array(rows);np.save(out/f'{variant}.npy',a);mask=(a[:,2]>-35+(-2.095867143307267))&(a[:,2]<-10+(-2.095867143307267));mask=mask if mask.any() else a[:,0]>20
 result={'samples':len(a),'errors':errs,'rms':float(np.sqrt(np.mean(a[mask,10]**2))),'max':float(abs(a[mask,10]).max()),'p2p':float(np.ptp(a[mask,10])),'heading_max_deg':float(np.degrees(abs(a[mask,11]).max())),'final':a[-1].tolist()};results[variant]=result;print(variant,json.dumps(result),flush=True)
(out/'results.json').write_text(json.dumps(results,indent=2))
