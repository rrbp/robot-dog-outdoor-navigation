"""Full installed Nav2, synthetic body and live obstacle injection on loopback.
No base-bridge process or hardware sender is launched.
"""
import os,json,time,subprocess,signal,threading
from pathlib import Path
import numpy as np
import yaml
assert os.environ['ROS_DOMAIN_ID']=='115' and os.environ['ROS_LOCALHOST_ONLY']=='1'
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

root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114';scene=out/'full_shim_diff_normal';scene.mkdir(exist_ok=True)
grid=np.full((40,70),254,dtype=np.uint8);grid[:2]=grid[-2:]=0;grid[:,:2]=grid[:,-2:]=0
(scene/'grid.pgm').write_bytes(b'P5\n70 40\n255\n'+grid.tobytes())
(scene/'grid.yaml').write_text(yaml.safe_dump(dict(image='grid.pgm',resolution=.3,origin=[0.,0.,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
(scene/'map_meta.yaml').write_text(yaml.safe_dump(dict(nav_grid='grid.yaml',frame='map')))
profiles,_,_=write_field_profile(scene)

cfgpath=Path(profiles['robot_params_file']);cfg=yaml.safe_load(cfgpath.read_text());cfg['controller_server']['ros__parameters']['FollowPath']['regenerate_noises']=False
cfg['planner_server']['ros__parameters']['GridBased']['lattice_filepath']='/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114/no_strafe_lattice.json'
cfg['controller_server']['ros__parameters']['FollowPath'].update(motion_model='DiffDrive',vy_max=0.,vy_std=0.)
cfg['velocity_smoother']['ros__parameters']['max_velocity'][1]=0.
cfg['velocity_smoother']['ros__parameters']['min_velocity'][1]=0.
cfg['controller_server']['ros__parameters']['FollowPath'].update(plugin='nav2_rotation_shim_controller::RotationShimController',primary_controller='nav2_mppi_controller::MPPIController',rotate_to_goal_heading=True,angular_dist_threshold=3.141592653589793,angular_disengage_threshold=3.141592653589793,rotate_to_heading_angular_vel=.4,max_angular_accel=1.,closed_loop=True,use_path_orientations=True);cfg['controller_server']['ros__parameters']['.position_checker.stateful']=False;cfgpath.write_text(yaml.safe_dump(cfg))
rclpy.init();node=Node('synthetic_body_only');tf=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
trans=[]
for parent,child,z in [('map','odom',0.),('base_link','lidar',.2)]:
    tr=TransformStamped();tr.header.stamp=node.get_clock().now().to_msg();tr.header.frame_id=parent;tr.child_frame_id=child;tr.transform.translation.z=z;tr.transform.rotation.w=1.;trans.append(tr)
static.sendTransform(trans)
odom_pub=node.create_publisher(Odometry,'/lio/odom',10);raw=node.create_publisher(PointCloud2,'/sensors/lidar/points',10);obs=node.create_publisher(PointCloud2,'/navigation/obstacles',10)
pose=np.array([2.,6.,0.]);vel=np.zeros(3);cmd=np.zeros(3);stamp_cmd=0.;start_time=time.monotonic();obstacle=False;rows=[];plans=[];events=[];counter=0
diagnostics=[];maps=[];plan_msgs=[];raw_commands=[];smoothed_commands=[]
node.create_subscription(Twist,"/cmd_vel_nav",lambda m:raw_commands.append([time.monotonic()-start_time,m.linear.x,m.linear.y,m.angular.z]),20)
node.create_subscription(Twist,"/cmd_vel_smoothed",lambda m:smoothed_commands.append([time.monotonic()-start_time,m.linear.x,m.linear.y,m.angular.z]),20)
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
        raw.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),np.empty((0,3))))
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
try:
    assert client.wait_for_server(timeout_sec=30),'Nav2 unavailable'
    lifecycle=node.create_client(GetState,'/bt_navigator/get_state')
    assert lifecycle.wait_for_service(timeout_sec=15)
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        if wait(lifecycle.call_async(GetState.Request()),3).current_state.id==3:break
        time.sleep(.2)
    else:raise AssertionError('Nav2 did not activate')
    time.sleep(1.)
    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg();goal.pose.pose.position.x=8.;goal.pose.pose.position.y=6.;goal.pose.pose.orientation.w=1.
    handle=wait(client.send_goal_async(goal),5);assert handle.accepted
    result=handle.get_result_async();deadline=time.monotonic()+60
    while not result.done() and time.monotonic()<deadline:
        if pose[0]>2.8:obstacle=True
        time.sleep(.05)
    if not result.done():wait(handle.cancel_goal_async(),5)
    wrapped=wait(result,5)
    valid_client=node.create_client(IsPathValid,'/is_path_valid')
    validity=[]
    for path in plan_msgs:
        validity.append(wait(valid_client.call_async(IsPathValid.Request(path=path)),3).is_valid)
    print('path_validity',validity,flush=True)
    time.sleep(1.5)
    report={'status':wrapped.status,'error_code':wrapped.result.error_code,'error_msg':wrapped.result.error_msg,
            'final_pose':pose.tolist(),'goal_distance':float(np.linalg.norm(pose[:2]-[8,6])),
            'plans':len(plans),'replanned_for_blocked_path':any(e.get('reason')=='path_blocked' for e in events),
            'obstacle_inserted':obstacle,'last_command':cmd.tolist(),'last_velocity':vel.tolist()}
    travelled=np.array(rows);travelled=travelled[travelled[:,1]>2.8]
    barrier=np.array([[4.6,y] for y in np.arange(5.4,6.6,.03)])
    delta=barrier[None,:,:]-travelled[:,None,1:3]
    cs=np.cos(travelled[:,3])[:,None];sn=np.sin(travelled[:,3])[:,None]
    bx=cs*delta[:,:,0]+sn*delta[:,:,1];by=-sn*delta[:,:,0]+cs*delta[:,:,1]
    report['body_contact_samples']=int(np.count_nonzero(np.any((np.abs(bx)<=.41)&(np.abs(by)<=.27),axis=1)))
    report['raw_vy_max']=float(np.max(np.abs(np.array(raw_commands)[:,2]))) if raw_commands else None
    report['smoothed_vy_max']=float(np.max(np.abs(np.array(smoothed_commands)[:,2]))) if smoothed_commands else None
    report['final_vy_max']=float(np.max(np.abs(np.array(rows)[:,8])))
    print(report,flush=True)
    assert report['raw_vy_max']==0. and report['smoothed_vy_max']==0. and report['final_vy_max']==0.
    assert wrapped.status==4 and report['goal_distance']<.3 and obstacle and len(plans)>1
    assert np.linalg.norm(cmd)<1e-9 and np.linalg.norm(vel)<.02
    assert report['body_contact_samples']==0
finally:
    np.save(scene/'raw_commands.npy',raw_commands);np.save(scene/'smoothed_commands.npy',smoothed_commands)
    (scene/'diagnostics.json').write_text(json.dumps(diagnostics))
    (scene/'plan_poses.json').write_text(json.dumps([[[p.pose.position.x,p.pose.position.y,p.pose.orientation.z,p.pose.orientation.w] for p in m.poses] for m in plan_msgs]))
    if maps:
        m=maps[-1];np.save(scene/'costmap.npy',np.array(m.data,dtype=np.uint8).reshape(m.metadata.size_y,m.metadata.size_x));(scene/'costmap_meta.json').write_text(json.dumps(dict(resolution=m.metadata.resolution,origin=[m.metadata.origin.position.x,m.metadata.origin.position.y])))
    (scene/'result.json').write_text(json.dumps(report,indent=2));(scene/'plans.json').write_text(json.dumps(plans));(scene/'events.json').write_text(json.dumps(events));np.save(scene/'trajectory.npy',rows)
    if proc.poll() is None:
        os.kill(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
    log.close();executor.shutdown();spin_thread.join();node.destroy_node();rclpy.shutdown()
