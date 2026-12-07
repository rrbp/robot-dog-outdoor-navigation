"""Real ROS controller -> velocity_smoother -> collision_monitor pivot integration.
Output drives only this synthetic pose/TF publisher; no bridge exists in domain197.
"""
import json,math,os,signal,subprocess
from pathlib import Path
from threading import Thread
from time import monotonic,sleep
import numpy as np,yaml,rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped,TransformStamped,Twist
from nav_msgs.msg import Odometry,Path as RosPath
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header,String
from tf2_ros import TransformBroadcaster
from outdoor_navigation.field_profile import write_field_profile

def wait(condition,seconds=40):
 end=monotonic()+seconds
 while not condition():
  assert monotonic()<end,'fixture timed out';sleep(.02)
def result(future,seconds=40):wait(future.done,seconds);return future.result()

def main():
 assert os.environ['ROS_DOMAIN_ID']=='197' and os.environ['ROS_LOCALHOST_ONLY']=='1'
 root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_fix_20261117/tracking_native_pivot';out.mkdir(exist_ok=True)
 (out/'grid.pgm').write_bytes(b'P5\n100 100\n255\n'+bytes([254])*10000)
 (out/'grid.yaml').write_text(yaml.safe_dump(dict(image='grid.pgm',resolution=.3,origin=[-10.,-10.,0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
 meta=out/'map_meta.yaml';meta.write_text(yaml.safe_dump(dict(frame='map',frame_id='map',nav_grid='grid.yaml')))
 params,_,_=write_field_profile(out)
 # Same installed profile, cap .5 for this short integration route only.
 cfg=yaml.safe_load(Path(params['robot_params_file']).read_text());cfg['controller_server']['ros__parameters']['FollowPath']['vx_max']=.5
 cfg['velocity_smoother']['ros__parameters']['max_velocity'][0]=.5
 Path(params['robot_params_file']).write_text(yaml.safe_dump(cfg))
 rclpy.init();node=rclpy.create_node('native_pivot_fixture');executor=SingleThreadedExecutor();executor.add_node(node);thread=Thread(target=executor.spin);thread.start()
 odom=node.create_publisher(Odometry,'/navigation/odom',10);cloud=node.create_publisher(PointCloud2,'/navigation/planar_obstacles',10);terrain=node.create_publisher(PointCloud2,'/navigation/planar_terrain',10);tf=TransformBroadcaster(node)
 pose=[0.,0.,0.];velocity=Twist();last=monotonic();start=monotonic();process=None;commands={t:[] for t in ['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']};diagnostics=[];states=[]
 def receive(msg,topic):
  nonlocal velocity
  if topic=='/grid_nav/cmd_vel':velocity=msg
  commands[topic].append([monotonic()-start,msg.linear.x,msg.linear.y,msg.angular.z])
 def diagnostic(msg):
  diagnostics.append([monotonic()-start,json.loads(msg.data)])
 def publish():
  nonlocal last
  now=monotonic();dt=min(now-last,.1);last=now;vx,vy,w=velocity.linear.x,velocity.linear.y,velocity.angular.z;c,s=math.cos(pose[2]),math.sin(pose[2])
  pose[0]+=(vx*c-vy*s)*dt;pose[1]+=(vx*s+vy*c)*dt;pose[2]+=w*dt
  stamp=node.get_clock().now().to_msg();body=TransformStamped(header=Header(stamp=stamp,frame_id='nav_odom'),child_frame_id='nav_base');body.transform.translation.x,body.transform.translation.y=pose[:2];body.transform.rotation.z,body.transform.rotation.w=math.sin(pose[2]/2),math.cos(pose[2]/2)
  origin=TransformStamped(header=Header(stamp=stamp,frame_id='map'),child_frame_id='nav_odom');origin.transform.rotation.w=1.
  sensor=TransformStamped(header=body.header,child_frame_id='nav_lidar');sensor.transform=body.transform;tf.sendTransform([origin,body,sensor])
  m=Odometry(header=body.header,child_frame_id='nav_base');m.pose.pose.position.x,m.pose.pose.position.y=pose[:2];m.pose.pose.orientation=body.transform.rotation;m.twist.twist=velocity;odom.publish(m);states.append([now-start,*pose,vx,vy,w])
 for t in commands:node.create_subscription(Twist,t,lambda m,t=t:receive(m,t),10)
 node.create_subscription(String,'/navigation/controller_diagnostics',diagnostic,20)
 node.create_timer(.025,publish)
 node.create_timer(.1,lambda:cloud.publish(create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='nav_odom'),[])))
 node.create_timer(.1,lambda:terrain.publish(create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='nav_odom'),[])))
 try:
  with (out/'stack.log').open('w') as log:
   process=subprocess.Popen(['ros2','launch','dog_nav_bringup','grid_nav.launch.py',f'map_meta:={meta}','classify_obstacles:=false',f'robot_params_file:={params["robot_params_file"]}'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  client=ActionClient(node,FollowPath,'/follow_path');assert client.wait_for_server(timeout_sec=45)
  wait(lambda:len(node.get_publishers_info_by_topic('/grid_nav/cmd_vel'))>0);sleep(2)
  assert 'lite3_base_bridge' not in node.get_node_names()
  route=RosPath(header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map'))
  points=[[float(x),0.,0.] for x in np.linspace(0,2,81)]
  points += [[2.,0.,float(yaw)] for yaw in np.linspace(0,math.pi/2,80)[1:]]
  points += [[2.,float(y),math.pi/2] for y in np.linspace(0,2,81)[1:]]
  for x,y,yaw in points:
   p=PoseStamped(header=route.header);p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.z=math.sin(yaw/2);p.pose.orientation.w=math.cos(yaw/2);route.poses.append(p)
  handle=result(client.send_goal_async(FollowPath.Goal(path=route,controller_id='FollowPath',goal_checker_id='general_goal_checker',progress_checker_id='progress_checker')));assert handle.accepted
  answer=result(handle.get_result_async(),80);assert answer.status==4,(answer.status,str(answer.result))
  done=monotonic();wait(lambda:max(abs(velocity.linear.x),abs(velocity.linear.y),abs(velocity.angular.z))<1e-6,3)
  sleep(.3);a=np.array(states);final=np.array(commands['/grid_nav/cmd_vel']);turn_times=[t for t,d in diagnostics if d['mode']=='pivot' and abs(d['wz'])>.05]
  assert len(turn_times)>20
  pivot_cmd=np.array([final[np.argmin(abs(final[:,0]-t))] for t in turn_times]);max_turn_vx=float(abs(pivot_cmd[:,1]).max())
  assert max_turn_vx<.04,max_turn_vx
  assert abs(final[:,2]).max()<1e-9
  complete=[t for t,d in diagnostics if d['mode']=='pivot_complete'];assert complete
  resumed=a[(a[:,0]>complete[0])&(a[:,4]>.05)];assert len(resumed)>10
  heading_on_resume=float(resumed[0,3]);assert abs(heading_on_resume-math.pi/2)<.08
  assert math.hypot(pose[0]-2,pose[1]-2)<.25
  report=dict(success=True,action_status=answer.status,final_pose=pose,pivot_samples=len(turn_times),max_final_forward_during_pivot=max_turn_vx,heading_on_resume_rad=heading_on_resume,final_zero_after_result_s=monotonic()-done-.3,final_lateral_max=float(abs(final[:,2]).max()),native_nodes=['controller_server','velocity_smoother','collision_monitor'],synthetic_body=True)
  (out/'result.json').write_text(json.dumps(report,indent=2));(out/'samples.json').write_text(json.dumps(dict(commands=commands,diagnostics=diagnostics,states=states)));print(json.dumps(report,indent=2))
 finally:
  if process and process.poll() is None:
   process.send_signal(signal.SIGINT)
   try:process.wait(timeout=15)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)
  executor.shutdown();thread.join(timeout=5);node.destroy_node();rclpy.shutdown()
 assert process.returncode==0
if __name__=='__main__':main()
