"""Native Nav2 stack on Nov17 map with synthetic base, isolated DDS domain 188.

No sensor driver, robot bridge, hardware socket or model backend is started.
Recorded RGB-D terrain is transformed to map once and injected as observation.
The optional turning disturbance uses recorded body-frame odometry, not commands.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

assert os.environ.get('ROS_DOMAIN_ID') == '188'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as RosPath
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster

ROOT = Path('/home/zhaolab/outdoor_navigation')
AUDIT = ROOT/'runs/nav17_validated_fix_20261117'
REVIEW = ROOT/'runs/nav_review_20261117_11'
RUN = ROOT/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec'
parser = argparse.ArgumentParser()
parser.add_argument('--name', required=True)
parser.add_argument('--scenario', choices=['first','second'], default='first')
parser.add_argument('--override', type=Path)
parser.add_argument('--duration', type=float, default=220.)
parser.add_argument('--terrain', action='store_true')
parser.add_argument('--turn-disturbance', action='store_true')
parser.add_argument('--gain', type=float, default=1.)
parser.add_argument('--stop-y', type=float)
parser.add_argument('--runtime-probe', action='store_true')
args = parser.parse_args()
out = AUDIT/'integration'/args.name
out.mkdir(parents=True, exist_ok=False)

def merge(a,b):
    for k,v in b.items():
        if isinstance(v,dict) and isinstance(a.get(k),dict): merge(a[k],v)
        else: a[k]=copy.deepcopy(v)

record = json.loads((REVIEW/'start_bias/paths_tf.json').read_text())
routes = record['/plan_smoothed']
route = next(r for r in routes if r[0] >= (1794885247. if args.scenario=='first' else 1794885491.))
points = np.array(route[3],float)
initial = points[0,[0,1,3]]
if args.scenario=='first': initial[2]=math.radians(-81.2)
else:
    tf=min((r for r in record['/tf'] if r[2:4]==['nav_odom','nav_base']),key=lambda r:abs(r[0]-1794885491.3))
    mt=min((r for r in record['/tf'] if r[2:4]==['map','nav_odom']),key=lambda r:abs(r[0]-tf[0]))
    rr=Rotation.from_quat(mt[7:11]); p=rr.apply(tf[4:7])+mt[4:7]
    initial=np.r_[p[:2],(rr*Rotation.from_quat(tf[7:11])).as_euler('xyz')[2]]
goal_pose=points[-1,[0,1,3]]
frames=json.loads((REVIEW/'scenes/frames.json').read_text())
meta=frames[0]['topics']['/global_costmap/costmap_raw']
grid=np.load(REVIEW/'scenes'/meta['file'])
pgm=np.full(grid.shape,254,np.uint8);pgm[grid==255]=205;pgm[grid>=253]=0;pgm[grid==255]=205
(out/'grid.pgm').write_bytes(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()+np.flipud(pgm).tobytes())
(out/'grid.yaml').write_text(yaml.safe_dump(dict(image='grid.pgm',resolution=meta['resolution'],origin=[*meta['origin'][:2],0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
tm=frames[2]['topics']['/navigation/terrain_obstacles/rgbd']
terrain=np.load(REVIEW/'scenes'/tm['file'])
mt=min((r for r in record['/tf'] if r[2:4]==['map','odom']),key=lambda r:abs(r[1]-tm['stamp']))
terrain=Rotation.from_quat(mt[7:11]).apply(terrain)+mt[4:7];terrain[:,2]=0.
np.save(out/'recorded_terrain_map.npy',terrain)

# Reconstruct launch parameters, then overlay each captured runtime value.
# Some nodes have an empty runtime snapshot in this recording.
raw=yaml.safe_load((RUN/'nav2_runtime_parameters.yaml').read_text())
names=['bt_navigator','controller_server','planner_server','smoother_server','velocity_smoother','collision_monitor','global_costmap/global_costmap','local_costmap/local_costmap']
launch={}
for file in [AUDIT/'baseline/navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',RUN/'nav2_lite3_field.yaml',AUDIT/'baseline/navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
    merge(launch,yaml.safe_load(file.read_text()))
def flat(values,prefix=''):
    result={}
    for key,value in values.items():
        if isinstance(value,dict):result.update(flat(value,prefix+key+'.'))
        else:result[prefix+key]=value
    return result
config={}
for name in names:
    source=launch
    for component in name.split('/'):source=source[component]
    params=flat(source['ros__parameters']);params.update(raw['/'+name]['ros__parameters'])
    config['/'+name]={'ros__parameters':params}
config['/map_server']={'ros__parameters':dict(yaml_filename=str(out/'grid.yaml'),frame_id='map')}
base=yaml.safe_load((AUDIT/'baseline/navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml').read_text())
config['/behavior_server']=base['behavior_server']
config['/behavior_server']['ros__parameters'].update(robot_base_frame='nav_base',local_frame='nav_odom')
bt=config['/bt_navigator']['ros__parameters']
bt.update(default_nav_to_pose_bt_xml=str(AUDIT/'baseline/navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid.xml'),plugin_lib_names=['outdoor_path_policy_bt_node'])
for name,data in config.items():
    params=data['ros__parameters'];params.pop('/bond_disable_heartbeat_timeout',None)
    # ros2 param dump contains untyped empty arrays; omit them so the native
    # node declares the same empty defaults with its actual parameter type.
    for key in [k for k,v in params.items() if v==[]]: params.pop(key)
    params['use_sim_time']=False
if args.override: merge(config,yaml.safe_load(args.override.read_text()))
config['/collision_monitor']['ros__parameters'].update(cmd_vel_in_topic='/audit/smoothed',cmd_vel_out_topic='/audit/final')
servers=[('nav2_map_server','map_server'),('nav2_planner','planner_server'),('nav2_smoother','smoother_server'),('nav2_controller','controller_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator'),('nav2_velocity_smoother','velocity_smoother'),('nav2_collision_monitor','collision_monitor')]
config['/lifecycle_manager']={'ros__parameters':dict(autostart=True,node_names=[n for _,n in servers],bond_timeout=10.)}
(out/'params.yaml').write_text(yaml.safe_dump(config,sort_keys=False))

disturbance=[]
if args.turn_disturbance:
    small=json.loads((REVIEW/'stalls/small_topics.json').read_text())
    disturbance=np.array([[t-1794885491.395,d['vx'],d['vy']] for t,d in small['/navigation/odom'] if 1794885491.395<=t<=1794885494.05])

rclpy.init();node=rclpy.create_node('nav17_synthetic_base')
executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
tfpub=TransformBroadcaster(node)
opub=node.create_publisher(Odometry,'/navigation/odom',10)
terrain_pub=node.create_publisher(PointCloud2,'/navigation/planar_terrain',10)
obstacle_pub=node.create_publisher(PointCloud2,'/navigation/planar_obstacles',10)
clear_pub=node.create_publisher(PointCloud2,'/navigation/planar_clearing',10)
state=initial.copy();velocity=np.zeros(3);last_command=np.zeros(3);command_time=-1e10
last_tick=time.monotonic();start=last_tick;task_start=None;turn_start=None;in_turn=False
plans=[];commands=[];trajectory=[];diagnostics=[];decisions=[];maps={};map_hits={};enabled=False
def cmd(m):
    global last_command,command_time
    last_command=np.array([m.linear.x,m.linear.y,m.angular.z]);command_time=time.monotonic()
    commands.append([command_time-start,*last_command])
node.create_subscription(Twist,'/audit/final',cmd,10)
def planned(m):
    plans.append(dict(t=time.monotonic()-start,stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,points=[[p.pose.position.x,p.pose.position.y,Rotation.from_quat([p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w]).as_euler('xyz')[2]] for p in m.poses]))
node.create_subscription(RosPath,'/plan_smoothed',planned,20)
node.create_subscription(String,'/navigation/controller_diagnostics',lambda m:diagnostics.append([time.monotonic()-start,json.loads(m.data)]),20)
node.create_subscription(String,'/navigation/path_decision',lambda m:decisions.append([time.monotonic()-start,json.loads(m.data)]),20)
def costmap(m,name):
    maps[name]=m
    if enabled:
        xy=terrain[:,:2];q=m.metadata
        idx=np.floor((xy-[q.origin.position.x,q.origin.position.y])/q.resolution).astype(int)
        valid=(idx[:,0]>=0)&(idx[:,1]>=0)&(idx[:,0]<q.size_x)&(idx[:,1]<q.size_y)
        data=np.array(m.data,dtype=np.uint8).reshape(q.size_y,q.size_x)
        cells=idx[valid];hits=int(np.sum(data[cells[:,1],cells[:,0]]==254)) if len(cells) else 0
        map_hits[name]=max(map_hits.get(name,0),hits)
for name in ['global','local']:node.create_subscription(Costmap,f'/{name}_costmap/costmap_raw',lambda m,n=name:costmap(m,n),10)
def tick():
    global last_tick,velocity,enabled,turn_start,in_turn
    now=time.monotonic();dt=min(now-last_tick,.1);last_tick=now
    target=(last_command*args.gain) if now-command_time<.5 else np.zeros(3)
    velocity+=(target-velocity)*min(1.,dt/.15)
    if args.turn_disturbance and task_start is not None:
        turning=abs(target[0])<.01 and abs(target[2])>.02
        if turning and not in_turn and turn_start is None:turn_start=now
        if turn_start is not None and 0<=now-turn_start<=disturbance[-1,0]:
            j=np.argmin(abs(disturbance[:,0]-(now-turn_start)));velocity[:2]=disturbance[j,1:]
        in_turn=turning
    mid=state[2]+.5*velocity[2]*dt;c,s=math.cos(mid),math.sin(mid)
    state[:2]+=np.array([c*velocity[0]-s*velocity[1],s*velocity[0]+c*velocity[1]])*dt;state[2]+=velocity[2]*dt
    stamp=node.get_clock().now().to_msg();trs=[]
    for parent,child,x,y,yaw in [('map','nav_odom',0.,0.,0.),('nav_odom','nav_base',*state),('nav_odom','nav_lidar',state[0]+.10011*math.cos(state[2]),state[1]+.10011*math.sin(state[2]),state[2])]:
        t=TransformStamped(header=Header(stamp=stamp,frame_id=parent),child_frame_id=child);t.transform.translation.x=float(x);t.transform.translation.y=float(y);t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);trs.append(t)
    tfpub.sendTransform(trs)
    m=Odometry(header=Header(stamp=stamp,frame_id='nav_odom'),child_frame_id='nav_base');m.pose.pose.position.x=float(state[0]);m.pose.pose.position.y=float(state[1]);m.pose.pose.orientation=trs[1].transform.rotation
    m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z=map(float,velocity);opub.publish(m)
    if task_start is not None and args.terrain and now-task_start>8.:enabled=True
    trajectory.append([now-start,*state,*velocity])
node.create_timer(.02,tick)
def observations():
    h=Header(stamp=node.get_clock().now().to_msg(),frame_id='map')
    terrain_pub.publish(create_cloud_xyz32(h,terrain if enabled else np.empty((0,3),np.float32)))
    obstacle_pub.publish(create_cloud_xyz32(h,np.empty((0,3),np.float32)))
    clear_pub.publish(create_cloud_xyz32(h,np.empty((0,3),np.float32)))
node.create_timer(.1,observations)
thread=threading.Thread(target=executor.spin);thread.start()
procs=[];logs=[];report={}
def wait(future,seconds=30):
    deadline=time.monotonic()+seconds
    while not future.done() and time.monotonic()<deadline:
        assert all(p.poll() is None for p in procs),'native node exited'
        time.sleep(.03)
    assert future.done(),'future timeout'
    return future.result()
try:
    for package,name in servers+[('nav2_lifecycle_manager','lifecycle_manager')]:
        remaps=[]
        if name in ('controller_server','behavior_server'):remaps=['-r','cmd_vel:=/audit/raw']
        elif name=='velocity_smoother':remaps=['-r','cmd_vel:=/audit/raw','-r','cmd_vel_smoothed:=/audit/smoothed']
        log=(out/f'{name}.log').open('w');logs.append(log)
        procs.append(subprocess.Popen(['ros2','run',package,name,'--ros-args','-r',f'__node:={name}',*remaps,'--params-file',str(out/'params.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    client=ActionClient(node,NavigateToPose,'/navigate_to_pose');assert client.wait_for_server(timeout_sec=50)
    deadline=time.monotonic()+30
    while len(maps)<2 and time.monotonic()<deadline:time.sleep(.1)
    assert len(maps)==2
    assert not any('bridge' in n or n in ['live_lidar','lite3_base_bridge'] for n in node.get_node_names())
    if args.runtime_probe:
        subprocess.run(['/usr/bin/python3',str(ROOT/'tests/nav17_validated_fix/installed_probe.py')],check=True)
    time.sleep(1.)
    goal=NavigateToPose.Goal();goal.pose.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map');goal.pose.pose.position.x=float(goal_pose[0]);goal.pose.pose.position.y=float(goal_pose[1]);goal.pose.pose.orientation.z=math.sin(goal_pose[2]/2);goal.pose.pose.orientation.w=math.cos(goal_pose[2]/2)
    task_start=time.monotonic();handle=wait(client.send_goal_async(goal));assert handle.accepted
    completion=handle.get_result_async();deadline=time.monotonic()+args.duration
    prefix_complete=False
    while not completion.done() and time.monotonic()<deadline:
        assert all(p.poll() is None for p in procs),'native node exited'
        if args.stop_y is not None and state[1]<args.stop_y:prefix_complete=True;break
        time.sleep(.2)
    timed_out=not completion.done()
    if timed_out:wait(handle.cancel_goal_async())
    answer=wait(completion)
    # Nav2's configured smoother decelerates at 0.8 m/s²; allow the full ramp.
    stopped_at=time.monotonic();stop_deadline=stopped_at+3.
    while np.max(np.abs(last_command))>1e-6 and time.monotonic()<stop_deadline:time.sleep(.02)
    stop_delay=time.monotonic()-stopped_at
    report=dict(action_status=answer.status,result=str(answer.result),timed_out=timed_out and not prefix_complete,prefix_complete=prefix_complete,plant_gain=args.gain,elapsed_s=time.monotonic()-task_start,initial_pose=initial.tolist(),goal_pose=goal_pose.tolist(),final_pose=state.tolist(),goal_distance=float(np.linalg.norm(state[:2]-goal_pose[:2])),path_count=len(plans),map_terrain_hits=map_hits,
        stop_delay_s=stop_delay,lateral_command_max=max(abs(c[2]) for c in commands),min_forward_command=min(c[1] for c in commands),max_yaw_command=max(abs(c[3]) for c in commands),final_command=last_command.tolist(),controller_modes={m:sum(d['mode']==m for _,d in diagnostics) for m in set(d['mode'] for _,d in diagnostics)})
    print(json.dumps(report,indent=2),flush=True)
finally:
    for name,data in [('report',report),('plans',plans),('trajectory',trajectory),('commands',commands),('diagnostics',diagnostics),('decisions',decisions)]:
        temporary=out/f'{name}.json.pending'
        with temporary.open('w') as saved:
            json.dump(data,saved);saved.flush();os.fsync(saved.fileno())
        temporary.replace(out/f'{name}.json')
    directory_fd=os.open(str(out),os.O_RDONLY)
    os.fsync(directory_fd);os.close(directory_fd)
    for p in procs:
        if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
    for p in procs:
        try:p.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
    for log in logs:log.close()
    executor.shutdown();thread.join(timeout=5);node.destroy_node();rclpy.shutdown()
