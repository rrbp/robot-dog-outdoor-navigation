"""Full installed Nav2, synthetic body and live obstacle injection on loopback.
No base-bridge process or hardware sender is launched.
"""
import os,json,time,subprocess,signal,threading
from pathlib import Path
import numpy as np
import yaml
assert os.environ['ROS_DOMAIN_ID']=='114' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped,Twist
from nav_msgs.msg import Odometry,Path as RosPath
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import IsPathValid
from lifecycle_msgs.srv import GetState
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header,String
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from outdoor_navigation.field_profile import write_field_profile

root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_revision_20261114';scene=out/'terrain_integration';scene.mkdir(exist_ok=True)
grid=np.full((40,70),254,dtype=np.uint8);grid[:2]=grid[-2:]=0;grid[:,:2]=grid[:,-2:]=0
(scene/'grid.pgm').write_bytes(b'P5\n70 40\n255\n'+grid.tobytes())
(scene/'grid.yaml').write_text(yaml.safe_dump(dict(image='grid.pgm',resolution=.3,origin=[0.,0.,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
(scene/'map_meta.yaml').write_text(yaml.safe_dump(dict(nav_grid='grid.yaml',frame='map')))
profiles,_,_=write_field_profile(scene)
rclpy.init();node=Node('synthetic_body_only');tf=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
trans=[]
for parent,child,z in [('map','odom',0.),('base_link','lidar',.2)]:
    tr=TransformStamped();tr.header.stamp=node.get_clock().now().to_msg();tr.header.frame_id=parent;tr.child_frame_id=child;tr.transform.translation.z=z;tr.transform.rotation.w=1.;trans.append(tr)
static.sendTransform(trans)
odom_pub=node.create_publisher(Odometry,'/lio/odom',10);raw=node.create_publisher(PointCloud2,'/sensors/lidar/points',10);obs=node.create_publisher(PointCloud2,'/navigation/obstacles',10)
pose=np.array([2.,6.,0.]);vel=np.zeros(3);cmd=np.zeros(3);stamp_cmd=0.;start_time=time.monotonic();obstacle=False;terrain_mode='flat';rows=[];plans=[];events=[];counter=0
diagnostics=[];maps=[];plan_msgs=[]
node.create_subscription(String,'/navigation/projection',lambda m:diagnostics.append([time.time(),json.loads(m.data)]),20)
node.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:maps.append(m),10)
node.create_subscription(RosPath,'/plan',lambda m:plan_msgs.append(m),10)
def command(m):
    global cmd,stamp_cmd
    cmd=np.array([m.linear.x,m.linear.y,m.angular.z]);stamp_cmd=time.monotonic()
node.create_subscription(Twist,'/grid_nav/cmd_vel',command,10)
node.create_subscription(RosPath,'/plan',lambda m:plans.append([[p.pose.position.x,p.pose.position.y] for p in m.poses]),10)
node.create_subscription(String,'/navigation/path_decision',lambda m:events.append(json.loads(m.data)),20)
def tick():
    global counter,vel
    now=time.monotonic();c=cmd if now-stamp_cmd<.3 else np.zeros(3)
    vel+=np.clip((c-vel)*(1-np.exp(-.05/np.array([.2,.35,.2]))),-.05,.05)
    cs,sn=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=.05*np.array([cs*vel[0]-sn*vel[1],sn*vel[0]+cs*vel[1]]);pose[2]+=.05*vel[2]
    stamp=node.get_clock().now().to_msg();tr=TransformStamped();tr.header.stamp=stamp;tr.header.frame_id='odom';tr.child_frame_id='base_link';tr.transform.translation.x=float(pose[0]);tr.transform.translation.y=float(pose[1]);tr.transform.rotation.z=float(np.sin(pose[2]/2));tr.transform.rotation.w=float(np.cos(pose[2]/2));tf.sendTransform(tr)
    od=Odometry();od.header.stamp=stamp;od.header.frame_id='odom';od.child_frame_id='base_link';od.pose.pose.position.x=float(pose[0]);od.pose.pose.position.y=float(pose[1]);od.pose.pose.orientation=tr.transform.rotation;od.twist.twist.linear.x=float(vel[0]);od.twist.twist.linear.y=float(vel[1]);od.twist.twist.angular.z=float(vel[2]);odom_pub.publish(od)
    if counter%2==0:
        xs=np.arange(3.,4.5,.0125) if terrain_mode!='rays' else np.arange(5.,6.,.0125)
        x,y=np.meshgrid(xs,np.arange(5.,7.,.0125));z=np.full_like(x,-.3)
        if terrain_mode=='step':z+=np.where(x>3.52,.13,0.)
        raw.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),np.c_[x.ravel()-pose[0],y.ravel()-pose[1],z.ravel()-.2]))
        points=np.array([[4.6,y,.2] for y in np.arange(5.4,6.6,.03)]) if obstacle else np.empty((0,3))
        obs.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='map'),points))
    counter+=1;rows.append([now-start_time,*pose,*vel,*cmd])
node.create_timer(.05,tick)
executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node);spin_thread=threading.Thread(target=executor.spin);spin_thread.start()
log=(scene/'nav2.log').open('w')
proc=subprocess.Popen(['ros2','launch','dog_nav_bringup','grid_nav.launch.py',f'map_meta:={scene}/map_meta.yaml',f'robot_params_file:={profiles["robot_params_file"]}',
                       'classify_obstacles:=false','autostart:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
client=ActionClient(node,NavigateToPose,'navigate_to_pose')
def wait(future,timeout):
    end=time.monotonic()+timeout
    while not future.done() and time.monotonic()<end:
        assert proc.poll() is None,'Nav2 launch exited'
        time.sleep(.05)
    assert future.done(),'action timed out'
    return future.result()
report={}
def sample():
    m=maps[-1];r=m.metadata.resolution;o=m.metadata.origin.position
    a=np.array(m.data).reshape(m.metadata.size_y,m.metadata.size_x)
    x0,x1=int((3.45-o.x)/r),int((3.8-o.x)/r)+1
    y0,y1=int((5.4-o.y)/r),int((6.6-o.y)/r)+1
    return int(np.count_nonzero(a[y0:y1,x0:x1]==254))
try:
    deadline=time.monotonic()+30
    while not maps and time.monotonic()<deadline:time.sleep(.1)
    assert maps
    time.sleep(3);report['flat_lethal_cells']=sample();assert sample()==0
    terrain_mode='step';time.sleep(4);report['step_lethal_cells']=sample();assert sample()>0
    terrain_mode='rays';time.sleep(4);report['after_ray_clearing_lethal_cells']=sample();assert sample()>0
    terrain_mode='flat';time.sleep(4);report['observed_flat_clears_step_cells']=sample();assert sample()==0
    print(report,flush=True)
finally:
    (scene/'result.json').write_text(json.dumps(report,indent=2))
    if proc.poll() is None:
        os.kill(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
    log.close();executor.shutdown();spin_thread.join();node.destroy_node();rclpy.shutdown()
