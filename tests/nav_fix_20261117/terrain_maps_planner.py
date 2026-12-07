"""Real-map costmap/planner check on localhost; no base bridge or motion action."""
import os,json,time,signal,subprocess,threading,copy,argparse
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
assert os.environ['ROS_DOMAIN_ID']=='145' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TransformStamped,PoseStamped
from nav_msgs.msg import Path as RosPath,Odometry
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import IsPathValid
from nav2_msgs.action import ComputePathToPose
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster,TransformBroadcaster

root=Path('/home/zhaolab/outdoor_navigation');run=root/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4'
arguments=argparse.ArgumentParser();arguments.add_argument('--profile',default=str(run/'nav2_lite3_field.yaml'));arguments.add_argument('--output',default='terrain_maps_planner');args=arguments.parse_args()
out=root/'runs/nav_fix_20261117'/args.output;out.mkdir(parents=True,exist_ok=True)
def merge(a,b):
    for k,v in b.items():
        if isinstance(v,dict) and isinstance(a.get(k),dict):merge(a[k],v)
        else:a[k]=copy.deepcopy(v)
    return a
config={}
for path in [root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',Path(args.profile),root/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
    merge(config,yaml.safe_load(path.read_text()))
config['map_server']={'ros__parameters':{'yaml_filename':str(root/'maps/1511新图_454df17a1f50/nav_grid.yaml'),'frame_id':'map'}}
config['lifecycle_manager']={'ros__parameters':{'autostart':True,'node_names':['map_server','planner_server','controller_server'],'bond_timeout':10.}}
(out/'params.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
motion=json.load(open('/tmp/recheck_motion.json'));original=np.array(motion['/plan_smoothed'][-1][1]['points'])
odom=min(motion['/navigation/odom'],key=lambda row:abs(row[0]-1794835655))[1]
mapoffset=np.array([-3.7981166894345098,2.095867143307267]);maprotation=Rotation.from_quat([0.,0.,-.6977654294308098,.7163263261190653])
cloud=np.load(root/'runs/nav_fix_20261117/rgbd_replay/final_terrain.npy');cloud=maprotation.apply(cloud)+np.r_[mapoffset,0.];cloud[:,2]=0.
curb=np.load('/tmp/recheck_curb/curb_rgb_odom.npy');curb=maprotation.apply(curb)+np.r_[mapoffset,0.]
rclpy.init();node=Node('terrain_map_planner_validation');static=StaticTransformBroadcaster(node);dynamic=TransformBroadcaster(node)
tr=TransformStamped();tr.header.stamp=node.get_clock().now().to_msg();tr.header.frame_id='map';tr.child_frame_id='nav_odom';tr.transform.translation.x=float(mapoffset[0]);tr.transform.translation.y=float(mapoffset[1]);tr.transform.rotation.w=1.;static.sendTransform(tr)
pub=node.create_publisher(PointCloud2,'/navigation/planar_terrain',10);opub=node.create_publisher(Odometry,'/navigation/odom',10)
maps={};enabled=False;terrain_frame='map'
for name in ('global','local'):
    node.create_subscription(Costmap,f'/{name}_costmap/costmap_raw',lambda m,n=name:maps.__setitem__(n,m),10)
def tick():
    stamp=node.get_clock().now().to_msg();t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='nav_odom';t.child_frame_id='nav_base';t.transform.translation.x=float(odom[0]);t.transform.translation.y=float(odom[1]);t.transform.rotation.z=float(np.sin(odom[3]/2));t.transform.rotation.w=float(np.cos(odom[3]/2));dynamic.sendTransform(t)
    m=Odometry();m.header=t.header;m.child_frame_id='nav_base';m.pose.pose.position.x=t.transform.translation.x;m.pose.pose.position.y=t.transform.translation.y;m.pose.pose.orientation=t.transform.rotation;opub.publish(m)
    pub.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id=terrain_frame),cloud if enabled else np.empty((0,3),np.float32)))
node.create_timer(.05,tick);executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start()
procs=[];logs=[]
for package,exe,name in [('nav2_map_server','map_server','map_server'),('nav2_planner','planner_server','planner_server'),('nav2_controller','controller_server','controller_server'),('nav2_lifecycle_manager','lifecycle_manager','lifecycle_manager')]:
    log=(out/f'{name}.log').open('w');logs.append(log)
    procs.append(subprocess.Popen(['ros2','run',package,exe,'--ros-args','-r',f'__node:={name}','-r','cmd_vel:=/terrain_validation/not_connected_cmd_vel','--params-file',str(out/'params.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
def wait(future,timeout=20):
    end=time.monotonic()+timeout
    while not future.done() and time.monotonic()<end:
        assert all(p.poll() is None for p in procs),'node exited';time.sleep(.03)
    assert future.done(),'service/action timeout'
    return future.result()
def pose(p):
    m=PoseStamped();m.header.frame_id='map';m.pose.position.x=float(p[0]);m.pose.position.y=float(p[1]);m.pose.orientation.z=float(np.sin(p[2]/2));m.pose.orientation.w=float(np.cos(p[2]/2));return m
old=RosPath();old.header.frame_id='map';old.poses=[pose(p)for p in original]
client=node.create_client(IsPathValid,'/is_path_valid');planner=ActionClient(node,ComputePathToPose,'/compute_path_to_pose');report={}
def check(path):
    request=IsPathValid.Request();request.path=path;return wait(client.call_async(request)).is_valid
def sample_points(name,points):
    m=maps[name];o=m.metadata.origin.position;r=m.metadata.resolution;p=np.asarray(points)[:,:2].copy()
    if name=='local':p-=mapoffset
    grid=np.asarray(m.data).reshape(m.metadata.size_y,m.metadata.size_x);idx=np.floor((p-[o.x,o.y])/r).astype(int)
    return [int(grid[y,x])if 0<=x<m.metadata.size_x and 0<=y<m.metadata.size_y else None for x,y in idx]
try:
    assert client.wait_for_service(timeout_sec=30) and planner.wait_for_server(timeout_sec=30)
    deadline=time.monotonic()+30
    while len(maps)<2 and time.monotonic()<deadline:time.sleep(.1)
    assert len(maps)==2;time.sleep(2)
    report['old_path_before']=check(old)
    report['curb_before']={name:sample_points(name,curb)for name in maps}
    enabled=True;time.sleep(3)
    report['old_path_after']=check(old)
    report['curb_after']={name:sample_points(name,curb)for name in maps}
    report['terrain_points_marked']={name:sum(v==254 for v in sample_points(name,cloud))for name in maps}
    goal=ComputePathToPose.Goal();goal.goal=pose(original[-1]);goal.planner_id='GridBased';goal.use_start=False
    handle=wait(planner.send_goal_async(goal));assert handle.accepted
    result=wait(handle.get_result_async(),30);report['planner_status']=result.status;report['planner_error']=result.result.error_code
    path=result.result.path;report['new_path_points']=len(path.poses)
    if len(path.poses):
        report['new_path_valid']=check(path)
        arr=np.array([[p.pose.position.x,p.pose.position.y,Rotation.from_quat([p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w]).as_euler('xyz')[2]]for p in path.poses]);np.save(out/'new_path.npy',arr)
    np.save(out/'old_path.npy',original);np.save(out/'terrain_map.npy',cloud);np.save(out/'curb_map.npy',curb)
    for name,m in maps.items():np.savez(out/f'{name}_costmap.npz',data=np.array(m.data).reshape(m.metadata.size_y,m.metadata.size_x),origin=[m.metadata.origin.position.x,m.metadata.origin.position.y],resolution=m.metadata.resolution)
    assert report['old_path_before'] and not report['old_path_after'],report
    assert all(v>0 for v in report['terrain_points_marked'].values()),report
    assert report['planner_error']==0 and report.get('new_path_valid'),report
    # Real TerrainLayer regression: shift rolling local map during a missing TF.
    cloud=curb[-1:].copy();cloud[:,2]=0.;time.sleep(2)
    report['rolling_memory_before']=sample_points('local',cloud)
    report['rolling_origin_before']=[maps['local'].metadata.origin.position.x,maps['local'].metadata.origin.position.y]
    assert report['rolling_memory_before']==[254]
    terrain_frame='deliberately_missing_offline_tf';odom[0]+=1.;time.sleep(2)
    report['rolling_memory_after_missing_tf']=sample_points('local',cloud)
    report['rolling_origin_after']=[maps['local'].metadata.origin.position.x,maps['local'].metadata.origin.position.y]
    assert report['rolling_memory_after_missing_tf']==[254],report
    assert abs(report['rolling_origin_after'][0]-report['rolling_origin_before'][0]-1.)<.11,report
    terrain_frame='map';enabled=False;time.sleep(2)
    report['rolling_memory_after_observed_empty']=sample_points('local',cloud)
    assert report['rolling_memory_after_observed_empty']==[0],report
finally:
    (out/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
    for p in procs:
        if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
    for p in procs:
        try:p.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
    for log in logs:log.close()
    executor.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
