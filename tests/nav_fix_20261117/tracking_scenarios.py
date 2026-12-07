"""Native production controller and TF, parameter-matched Python OPEN_LOOP
smoothing model and delayed identified body. This smoothing model is distinct
from the native ROS velocity_smoother tested in integration.
All output remains in process pipes. No bridge or actuator publisher is started.
"""
import os,json,subprocess,math,copy
from pathlib import Path
import numpy as np,yaml
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_fix_20261117/tracking_scenarios';out.mkdir(exist_ok=True,parents=True)
base=yaml.safe_load((root/'runs/nav_fix_20261117/tracking_full_controller/rpp.yaml').read_text())
def wrap(a):return np.arctan2(np.sin(a),np.cos(a))
def line(a,b,yaw):
 p=np.linspace(a,b,max(2,int(np.linalg.norm(np.array(b)-a)/.03)+1));return np.c_[p,np.full(len(p),yaw)]
def pivot(x,y,a,b):return np.c_[np.full(80,x),np.full(80,y),np.linspace(a,b,80)]
def start_case(name,route,initial,cap=.5,obstacle=False,shift=False):
 cfg=copy.deepcopy(base);params=cfg['nov13_mppi']['ros__parameters'];params['FollowPath.vx_max']=cap;params['FollowPath.desired_linear_vel']=cap;params['FollowPath.approach_velocity_scaling_dist']=1.5
 cfg['/audit_costmap/audit_costmap']['ros__parameters']['resolution']=.05
 fn=out/f'{name}.yaml';fn.write_text(yaml.safe_dump(cfg));g=np.zeros((500,500),dtype=np.uint8);res=.05;ox=oy=-10.
 if obstacle:g[int((-.225-oy)/res),int((-.225-ox)/res)]=254
 grid=out/f'{name}.bin';g.tofile(grid)
 env=dict(os.environ,TRACK_PLUGIN='outdoor_navigation::ForwardSegmentController')
 if shift:env['TRACK_MAP_SHIFT']='1'
 log=(out/f'{name}.log').open('w');proc=subprocess.Popen([str(root/'runs/nav_fix_20261117/tracking_harness_build/tracking_controller'),'--ros-args','--params-file',str(fn)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1,env=env)
 pose=np.array(initial,dtype=float);vel=np.zeros(3);smooth=np.zeros(3);sent=np.zeros(3);feedback=pose.copy();measured=vel.copy();states=[];cmds=[];rows=[];dt=.01;arrival=None;error=None;history=[]
 try:
  for k in range(20000):
   t=k*dt;states.append([t,*pose,*vel])
   if k%10==0:
    old=states[max(0,len(states)-5)];feedback=np.array(old[1:4]);measured=np.array(old[4:7])
   if k%5==0:
    path=route if k==0 else []
    packet=[[t,*feedback,*measured,500,500,res,ox,oy,str(grid),len(path)],*path,route[-1,:2]]
    proc.stdin.write(''.join(' '.join(map(str,p))+'\n' for p in packet));proc.stdin.flush()
    while True:
     response=proc.stdout.readline()
     if not response:raise RuntimeError('native controller exited')
     if response.startswith(('OUTPUT','ERROR')):break
    if response.startswith('ERROR'):error=response.strip();break
    command=np.array(list(map(float,response.split()[2:5])));history.append([t,*command])
    target=route[-1].copy()
    if shift:
     a=.17453292519943295 if t>5 else 0.;c,s=np.cos(a),np.sin(a);target[:2]=[c*target[0]-s*target[1],s*target[0]+c*target[1]];target[2]+=a
    if np.linalg.norm(pose[:2]-target[:2])<.25 and abs(pose[2]-target[2])<(.04 if '270' in name else .25):arrival=t if arrival is None else arrival
    if arrival is not None:command[:]=0
    smooth+=np.clip(command-smooth,[-.8*.05,-.8*.05,-1*.05],[.5*.05,.5*.05,1*.05]);cmds.append((t,smooth.copy()))
   ready=[v for ts,v in cmds if ts<=t-.0015-.09+1e-8]
   if ready:sent=ready[-1]
   vel+=(sent*np.array([1.,1.3,.98])-vel)*(1-np.exp(-dt/np.array([.2,.22,.1])))
   c,s=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=dt*np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]]);pose[2]+=dt*vel[2]
   rows.append([t,*pose,*vel,*sent])
   if arrival is not None and t-arrival>2:break
 finally:proc.stdin.close();proc.wait(timeout=10);log.close()
 a=np.array(rows) if rows else np.array([[0,*pose,*vel,*sent]]);h=np.array(history) if history else np.zeros((1,4));np.save(out/f'{name}.npy',a);np.save(out/f'{name}_commands.npy',h)
 result={'arrival_s':arrival,'error':error,'final':pose.tolist(),'max_lateral_command':float(abs(h[:,2]).max()),'min_forward_command':float(h[:,1].min()),'yaw_max':float(a[:,3].max()),'yaw_min':float(a[:,3].min())}
 if name.startswith('pivot'):
  turning=(abs(h[:,3])>.03)&(h[:,1]<.01);result['pivot_commands']=int(sum(turning))
 print(name,json.dumps(result),flush=True);return result
cases={}
for cap in [.5,1.]:
 for sign in [-1,1]:
  cases[f'disturbance_{cap}_{sign}']=start_case(f'disturbance_{cap}_{sign}',line([0,0],[8,0],0),[0,sign*.45,sign*.45],cap)
 for sign in [-1,1]:
  th=np.linspace(0,np.pi/2,180);route=np.c_[3*np.sin(th),sign*3*(1-np.cos(th)),sign*th]
  route=np.vstack((route,line([3,sign*3],[3,sign*5],sign*np.pi/2)[1:]))
  cases[f'curve_{cap}_{sign}']=start_case(f'curve_{cap}_{sign}',route,[0,0,0],cap)
for sign in [-1,1]:
 route=np.vstack((line([0,0],[2,0],0),pivot(2,0,0,sign*np.pi/2)[1:],line([2,0],[2,sign*2],sign*np.pi/2)[1:]))
 cases[f'pivot_90_{sign}']=start_case(f'pivot_90_{sign}',route,[0,0,0])
route=np.vstack((pivot(0,0,0,3*np.pi/2),line([0,0],[0,-2],3*np.pi/2)[1:]))
cases['pivot_270']=start_case('pivot_270',route,[0,0,0])
cases['pivot_270_tf']=start_case('pivot_270_tf',pivot(0,0,0,3*np.pi/2),[0,0,0],shift=True)
cases['pivot_collision']=start_case('pivot_collision',pivot(0,0,0,np.pi/2),[0,0,0],obstacle=True)
(out/'results.json').write_text(json.dumps(cases,indent=2))
