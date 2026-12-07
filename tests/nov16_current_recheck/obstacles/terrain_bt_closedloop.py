"""Native BT/controller/collision monitor, recorded RGBD terrain, synthetic base.

All ROS endpoints are localhost/domain 145. No hardware node or UDP bridge is
started. Only the final isolated velocity topic advances the mathematical base.
"""
import os,json,time,signal,subprocess,threading,copy,argparse
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
assert os.environ['ROS_DOMAIN_ID']=='194' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from geometry_msgs.msg import TransformStamped,PoseStamped,Twist
from nav_msgs.msg import Path as RosPath,Odometry
from nav2_msgs.msg import Costmap
from nav2_msgs.action import NavigateToPose
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header,String
from tf2_ros import StaticTransformBroadcaster,TransformBroadcaster

root=Path('/home/zhaolab/outdoor_navigation')
arguments=argparse.ArgumentParser();arguments.add_argument('--profile',required=True);arguments.add_argument('--output',default='terrain_bt_closedloop');arguments.add_argument('--duration',type=float,default=70.);arguments.add_argument('--lidar-only',action='store_true');args=arguments.parse_args()
out=root/'runs/nov16_current_recheck_20261117/obstacles'/args.output;out.mkdir(parents=True,exist_ok=False)
def merge(a,b):
    for k,v in b.items():
        if isinstance(v,dict) and isinstance(a.get(k),dict):merge(a[k],v)
        else:a[k]=copy.deepcopy(v)
    return a
config={}
for path in [root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',Path(args.profile),root/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
    merge(config,yaml.safe_load(path.read_text()))
config['map_server']={'ros__parameters':{'yaml_filename':str(root/'maps/1511新图_454df17a1f50/nav_grid.yaml'),'frame_id':'map'}}
servers=[('nav2_map_server','map_server'),('nav2_planner','planner_server'),('nav2_smoother','smoother_server'),('nav2_controller','controller_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator'),('nav2_velocity_smoother','velocity_smoother'),('nav2_collision_monitor','collision_monitor')]
config['lifecycle_manager']={'ros__parameters':{'autostart':True,'node_names':[n for _,n in servers],'bond_timeout':10.}}
config['bt_navigator']['ros__parameters'].update(default_nav_to_pose_bt_xml=str(root/'navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid.xml'),plugin_lib_names=['outdoor_path_policy_bt_node'],default_server_timeout=1000,default_cancel_timeout=1000)
config['collision_monitor']['ros__parameters'].update(cmd_vel_in_topic='/terrain_validation/smoothed',cmd_vel_out_topic='/terrain_validation/base_command')
(out/'params.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
recorded=np.load(root/'runs/nav_fix_20261117/terrain_maps_planner_final/old_path.npy')
prior=json.loads((root/'runs/nav_fix_20261117/terrain_bt_final_15/trajectory.json').read_text())[0]
state=np.array([prior[1]+3.7981166894345098,prior[2]-2.095867143307267,prior[3]],float)
mapoffset=np.array([-3.7981166894345098,2.095867143307267]);maprotation=Rotation.from_quat([0.,0.,-.6977654294308098,.7163263261190653])
cloud=np.load(root/'runs/nov16_current_recheck_20261117/obstacles/rgbd_replay'/('baseline_final_terrain.npy' if args.lidar_only else 'final_terrain.npy'));cloud=maprotation.apply(cloud)+np.r_[mapoffset,0.];cloud[:,2]=0.
curb=np.load('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/obstacles/inputs/curb_rgb_odom.npy');curb=maprotation.apply(curb)+np.r_[mapoffset,0.]
rclpy.init();node=Node('terrain_bt_synthetic_base');static=StaticTransformBroadcaster(node);dynamic=TransformBroadcaster(node)
tr=TransformStamped();tr.header.stamp=node.get_clock().now().to_msg();tr.header.frame_id='map';tr.child_frame_id='nav_odom';tr.transform.translation.x=float(mapoffset[0]);tr.transform.translation.y=float(mapoffset[1]);tr.transform.rotation.w=1.;static.sendTransform(tr)
tr=TransformStamped();tr.header.stamp=node.get_clock().now().to_msg();tr.header.frame_id='nav_base';tr.child_frame_id='nav_lidar';tr.transform.translation.x=.10011;tr.transform.rotation.w=1.;static.sendTransform(tr)
terrain_pub=node.create_publisher(PointCloud2,'/navigation/planar_terrain',10);obstacle_pub=node.create_publisher(PointCloud2,'/navigation/planar_obstacles',10);clear_pub=node.create_publisher(PointCloud2,'/navigation/planar_clearing',10);opub=node.create_publisher(Odometry,'/navigation/odom',10)
maps={};enabled=False;last_tick=time.monotonic();last_command=Twist();last_command_time=0.;trajectory=[];commands=[];plans=[];decisions=[];phases=[];collision_states=[]
for name in ('global','local'):
    node.create_subscription(Costmap,f'/{name}_costmap/costmap_raw',lambda m,n=name:maps.__setitem__(n,m),10)
def command(m):
    global last_command,last_command_time
    last_command=m;last_command_time=time.monotonic();commands.append([last_command_time,m.linear.x,m.linear.y,m.angular.z])
node.create_subscription(Twist,'/terrain_validation/base_command',command,10)
def plan(m):
    arr=[[p.pose.position.x,p.pose.position.y,Rotation.from_quat([p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w]).as_euler('xyz')[2]]for p in m.poses]
    plans.append(dict(t=time.monotonic(),points=arr))
node.create_subscription(RosPath,'/plan_smoothed',plan,20)
node.create_subscription(String,'/navigation/path_decision',lambda m:decisions.append(dict(t=time.monotonic(),**json.loads(m.data))),20)
node.create_subscription(String,'/navigation/execution',lambda m:phases.append(dict(t=time.monotonic(),**json.loads(m.data))),20)
def tick():
    global last_tick
    now=time.monotonic();dt=min(now-last_tick,.1);last_tick=now
    vx,vy,w=(last_command.linear.x,last_command.linear.y,last_command.angular.z)if now-last_command_time<.5 else(0.,0.,0.)
    theta=state[2]+.5*w*dt;state[:2]+=np.array([np.cos(theta)*vx-np.sin(theta)*vy,np.sin(theta)*vx+np.cos(theta)*vy])*dt;state[2]+=w*dt
    stamp=node.get_clock().now().to_msg();t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='nav_odom';t.child_frame_id='nav_base';t.transform.translation.x=float(state[0]);t.transform.translation.y=float(state[1]);t.transform.rotation.z=float(np.sin(state[2]/2));t.transform.rotation.w=float(np.cos(state[2]/2));dynamic.sendTransform(t)
    m=Odometry();m.header=t.header;m.child_frame_id='nav_base';m.pose.pose.position.x=t.transform.translation.x;m.pose.pose.position.y=t.transform.translation.y;m.pose.pose.orientation=t.transform.rotation;m.twist.twist=last_command;opub.publish(m)
    header=Header(stamp=stamp,frame_id='map');terrain_pub.publish(create_cloud_xyz32(header,cloud if enabled else np.empty((0,3),np.float32)))
    obstacle_pub.publish(create_cloud_xyz32(header,np.empty((0,3),np.float32)));clear_pub.publish(create_cloud_xyz32(header,np.empty((0,3),np.float32)))
    trajectory.append([now,float(state[0]+mapoffset[0]),float(state[1]+mapoffset[1]),float(state[2]),vx,vy,w])
node.create_timer(.02,tick);executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start()
procs=[];logs=[]
for package,name in servers+[('nav2_lifecycle_manager','lifecycle_manager')]:
    remaps=[]
    if name in ('controller_server','behavior_server'):remaps=['-r','cmd_vel:=/terrain_validation/raw']
    elif name=='velocity_smoother':remaps=['-r','cmd_vel:=/terrain_validation/raw','-r','cmd_vel_smoothed:=/terrain_validation/smoothed']
    log=(out/f'{name}.log').open('w');logs.append(log)
    procs.append(subprocess.Popen(['ros2','run',package,name,'--ros-args','-r',f'__node:={name}',*remaps,'--params-file',str(out/'params.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
def wait(future,timeout=20):
    end=time.monotonic()+timeout
    while not future.done()and time.monotonic()<end:
        assert all(p.poll()is None for p in procs),'node exited';time.sleep(.03)
    assert future.done(),'action timeout'
    return future.result()
planner=ActionClient(node,NavigateToPose,'/navigate_to_pose');report={};handle=None
try:
    assert planner.wait_for_server(timeout_sec=45)
    deadline=time.monotonic()+30
    while len(maps)<2 and time.monotonic()<deadline:time.sleep(.1)
    assert len(maps)==2;time.sleep(2)
    assert not any('bridge' in name for name in node.get_node_names())
    report['initial_pose']=trajectory[0][1:4]
    report['goal_pose']=recorded[-1].tolist()
    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg();goal.pose.pose.position.x=float(recorded[-1,0]);goal.pose.pose.position.y=float(recorded[-1,1]);goal.pose.pose.orientation.z=float(np.sin(recorded[-1,2]/2));goal.pose.pose.orientation.w=float(np.cos(recorded[-1,2]/2))
    handle=wait(planner.send_goal_async(goal));assert handle.accepted
    completion=handle.get_result_async();deadline=time.monotonic()+30
    while not plans and time.monotonic()<deadline and not completion.done():time.sleep(.1)
    assert plans,'BT did not commit its first path'
    report['first_path_time']=plans[0]['t'];time.sleep(1.2)
    report['terrain_enabled_time']=time.monotonic();enabled=True
    deadline=time.monotonic()+args.duration
    while time.monotonic()<deadline and not completion.done():
        if state[1]+mapoffset[1]>2.:break
        time.sleep(.2)
    report['final_map_pose']=[float(state[0]+mapoffset[0]),float(state[1]+mapoffset[1]),float(state[2])]
    report['passed_curb']=report['final_map_pose'][1]>2.
    report['automatic_path_blocked_events']=[e for e in decisions if e['reason']=='path_blocked'and e['t']>=report['terrain_enabled_time']]
    report['plans_before_terrain']=sum(p['t']<report['terrain_enabled_time']for p in plans);report['plans_after_terrain']=sum(p['t']>report['terrain_enabled_time']for p in plans)
    report['task_finished_before_cancel']=completion.done()
    report['map_terrain_hits']={}
    for name,m in maps.items():
        xy=cloud[:,:2].copy()
        if name=='local':xy-=mapoffset
        q=m.metadata;cells=np.floor((xy-[q.origin.position.x,q.origin.position.y])/q.resolution).astype(int)
        valid=(cells[:,0]>=0)&(cells[:,1]>=0)&(cells[:,0]<q.size_x)&(cells[:,1]<q.size_y)
        cells=cells[valid];grid=np.array(m.data).reshape(q.size_y,q.size_x)
        report['map_terrain_hits'][name]=int(np.sum(grid[cells[:,1],cells[:,0]]==254))
    if completion.done():report['action_status']=completion.result().status
    else:wait(handle.cancel_goal_async());report['action_status']=wait(completion).status
    report['max_abs_lateral_command']=max(abs(c[2])for c in commands)if commands else None
    report['min_forward_command']=min(c[1]for c in commands)if commands else None
    report['terrain_source']='lidar_only' if args.lidar_only else 'lidar_and_rgbd'
    if not args.lidar_only:
        assert report['automatic_path_blocked_events'],report
        assert report['plans_after_terrain']>=1 and report['passed_curb'],report
finally:
    for name,data in [('report',report),('plans',plans),('path_decisions',decisions),('phases',phases),('commands',commands),('trajectory',trajectory)]:
        with (out/f'{name}.json').open('w') as saved:
            json.dump(data,saved,indent=2);saved.flush();os.fsync(saved.fileno())
    np.save(out/'curb_map.npy',curb);np.save(out/'terrain_map.npy',cloud)
    for name,m in maps.items():np.savez(out/f'{name}_costmap.npz',data=np.array(m.data).reshape(m.metadata.size_y,m.metadata.size_x),origin=[m.metadata.origin.position.x,m.metadata.origin.position.y],resolution=m.metadata.resolution)
    print(json.dumps(report,indent=2),flush=True)
    for p in procs:
        if p.poll()is None:os.killpg(p.pid,signal.SIGINT)
    for p in procs:
        try:p.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
    for log in logs:log.close()
    executor.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
