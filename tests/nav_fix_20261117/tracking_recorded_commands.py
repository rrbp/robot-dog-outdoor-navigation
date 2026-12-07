import os,json,copy,subprocess,math
from pathlib import Path
import numpy as np,yaml,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');run=root/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4';out=root/'runs/nav_fix_20261117/tracking_recorded';out.mkdir(exist_ok=True)
d=json.loads(Path('/tmp/recheck_motion.json').read_text());od=np.array([[t,*v] for t,v in d['/navigation/odom']]);path=np.array(d['/plan_smoothed'][-1][1]['points']);path[:,:2]-=[-3.79811668943451,2.095867143307267];arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
def merge(a,b):
 c=copy.deepcopy(a)
 for k,v in b.items():c[k]=merge(c.get(k,{}),v) if isinstance(v,dict) else copy.deepcopy(v)
 return c
params={}
for p in [root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',run/'nav2_lite3_field.yaml',root/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
 y=yaml.safe_load(p.read_text());params=merge(params,y.get('controller_server',{}).get('ros__parameters',{}))
maps=json.loads((root/'runs/nav_fix_20261117/tracking_maps/maps.json').read_text());variants=['mppi','rpp']
result={}
for variant in variants:
 cfg=copy.deepcopy(params);f=cfg['FollowPath'];f['regenerate_noises']=False
 if variant=='rpp':f.update(tracking_plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',vx_min=0.,vy_max=0.,desired_linear_vel=1.,lookahead_dist=.9,min_lookahead_dist=.9,max_lookahead_dist=1.6,lookahead_time=1.5,rotate_to_heading_angular_vel=.4,transform_tolerance=.1,use_velocity_scaled_lookahead_dist=True,min_approach_linear_velocity=.08,approach_velocity_scaling_dist=.8,use_collision_detection=True,max_allowed_time_to_collision_up_to_carrot=1.,use_regulated_linear_velocity_scaling=True,use_cost_regulated_linear_velocity_scaling=False,regulated_linear_scaling_min_radius=1.5,regulated_linear_scaling_min_speed=.15,use_rotate_to_heading=True,rotate_to_heading_min_angle=.45,max_angular_accel=1.,allow_reversing=False,use_interpolation=True)
 if variant=='no_lateral':f['critics'].remove('LateralDampingCritic')
 if variant=='diffdrive':f['motion_model']='DiffDrive';f['vy_max']=0.;f['vy_std']=0.
 flat={}
 def flatten(a,pre=''):
  for k,v in a.items():
   if isinstance(v,dict):flatten(v,pre+k+'.')
   else:flat[pre+k]=v
 flatten(cfg)
 cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'nav_odom','robot_base_frame':'nav_base','resolution':.05,'footprint':'[[.20,.145],[.20,-.145],[-.35,-.145],[-.35,.145]]','footprint_padding':.05}
 file=out/f'{variant}.yaml';file.write_text(yaml.safe_dump({'nov13_mppi':{'ros__parameters':flat},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}))
 log=(out/f'{variant}.log').open('w');env=dict(os.environ,ABLATION_SEED='11',TRACK_PLUGIN='nav2_mppi_controller::MPPIController' if variant=='mppi' else 'outdoor_navigation::ForwardSegmentController');p=subprocess.Popen([str(root/'runs/nav_fix_20261117/tracking_harness_build/tracking_controller'),'--ros-args','--params-file',str(file)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1,env=env);rows=[]
 try:
  for t in np.arange(1794835590,1794835654,.05):
   oo=od[max(0,np.searchsorted(od[:,0],t,side='right')-1)];pose=oo[[1,2,4]];vel=oo[5:8].copy()
   if variant=='angular_filter':
    mask=(od[:,0]>=t-.2)&(od[:,0]<=t);vel[2]=np.mean(od[mask,7]) if mask.any() else vel[2]
   j=np.argmin(np.linalg.norm(path[:,:2]-pose[:2],axis=1));plan=path[j:] if len(rows)==0 else np.zeros((0,3))
   m=maps[max(0,np.searchsorted([m[0] for m in maps],t,side='right')-1)]
   pkt=[[t-1794835590,*pose,*vel,*m[1:],len(plan)],*plan.tolist(),path[-1,:2].tolist()];p.stdin.write(''.join(' '.join(map(str,x))+'\n' for x in pkt));p.stdin.flush()
   while True:
    line=p.stdout.readline()
    if not line:raise RuntimeError('process exited '+str(p.poll()))
    if line.startswith(('OUTPUT','ERROR')):break
   if line.startswith('ERROR'):rows.append([t,line]);continue
   cmd=list(map(float,line.split()[2:5]));rows.append([t,*pose,*vel,*cmd])
 finally:p.stdin.close();p.wait(timeout=15);log.close()
 result[variant]=rows;print(variant,len(rows),flush=True)
(out/'commands.json').write_text(json.dumps(result))

