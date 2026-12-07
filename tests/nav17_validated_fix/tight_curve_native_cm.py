"""Native controller -> smoother -> collision monitor -> delayed synthetic body.
Derived from tests/nav_fix_20261117/tracking_native_pivot.py. Domain189 only.
"""
import argparse,importlib.util,json,math,os,signal,subprocess
from pathlib import Path
from threading import Thread
from time import monotonic,sleep
import numpy as np,yaml,rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped,TransformStamped,Twist
from nav_msgs.msg import Odometry,Path as RosPath
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import CollisionMonitorState
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header,String
from tf2_ros import TransformBroadcaster
from rosidl_runtime_py.convert import message_to_ordereddict

def wait(predicate,seconds=40):
 end=monotonic()+seconds
 while not predicate():
  if monotonic()>end:raise TimeoutError('fixture timed out')
  sleep(.02)
def result(future,seconds=40):wait(future.done,seconds);return future.result()
def main():
 assert os.environ['ROS_DOMAIN_ID']=='189' and os.environ['ROS_LOCALHOST_ONLY']=='1'
 ap=argparse.ArgumentParser();ap.add_argument('--label',required=True);ap.add_argument('--duration',type=float,default=45.);args=ap.parse_args()
 root=Path('/home/zhaolab/outdoor_navigation');base=root/'runs/nav17_validated_fix_20261117/baseline';out=root/'runs/nav17_validated_fix_20261117/tight_curve_cm'/args.label;out.mkdir(parents=True,exist_ok=True)
 spec=importlib.util.spec_from_file_location('frozen_field',base/'application/outdoor_navigation/field_profile.py');profile=importlib.util.module_from_spec(spec);spec.loader.exec_module(profile)
 orig=profile.get_package_share_directory
 profile.get_package_share_directory=lambda name:str(base/'application') if name=='outdoor_navigation' else str(base/'navigation_agent/src/dog_nav_bringup') if name=='dog_nav_bringup' else orig(name)
 # Frozen baseline generator omits lite3_field.yaml in its input snapshot; use the exact recorded generated profile.
 source_profile=root/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec/nav2_lite3_field.yaml'
 robot_file=out/'nav2_lite3_field.yaml';robot_file.write_bytes(source_profile.read_bytes());params={'robot_params_file':str(robot_file)}
 cfg=yaml.safe_load(Path(params['robot_params_file']).read_text());cfg['collision_monitor']['ros__parameters']['cmd_vel_out_topic']='/grid_nav/cmd_vel'
 cfg['velocity_smoother']['ros__parameters'].update(max_accel=[.5,.5,1.],max_decel=[-.8,-.8,-1.])
 Path(params['robot_params_file']).write_text(yaml.safe_dump(cfg))
 bringup=base/'navigation_agent/src/dog_nav_bringup/config';common=['--ros-args','--params-file',str(bringup/'nav2_params.yaml'),'--params-file',str(params['robot_params_file']),'--params-file',str(bringup/'lidar_obstacles.yaml')]
 manager={'lifecycle_manager_curve':{'ros__parameters':{'autostart':True,'node_names':['controller_server','velocity_smoother','collision_monitor'],'bond_timeout':10.}}};(out/'lifecycle.yaml').write_text(yaml.safe_dump(manager))
 rclpy.init();node=rclpy.create_node('tight_curve_cm_fixture');ex=SingleThreadedExecutor();ex.add_node(node);thread=Thread(target=ex.spin);thread.start()
 odom=node.create_publisher(Odometry,'/navigation/odom',10);cloud=node.create_publisher(PointCloud2,'/navigation/planar_obstacles',10);terrain=node.create_publisher(PointCloud2,'/navigation/planar_terrain',10);tf=TransformBroadcaster(node)
 pose=np.zeros(3);vel=np.zeros(3);command=np.zeros(3);queued=[];start=monotonic();states=[];diagnostics=[];cm_states=[];commands={t:[]for t in ['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']};processes=[];logs=[]
 yy,xx=np.mgrid[:400,:400];coords=np.stack([-8+(xx+.5)*.05,-8+(yy+.5)*.05],axis=-1);disk=np.sum((coords-[3.,1.2])**2,axis=-1)<=.85**2;cells=coords[disk];points=np.column_stack([cells,np.full(len(cells),.2)]).astype(np.float32);np.save(out/'obstacle_cells.npy',cells)
 def collision():
  c,s=math.cos(pose[2]),math.sin(pose[2]);u=np.array([c,s]);v=np.array([-s,c]);q=cells-(pose[:2]-.075*u);bx=q@u;by=q@v;h=.025
  hit=(abs(bx)<=.325+h*(abs(c)+abs(s)))&(abs(by)<=.195+h*(abs(c)+abs(s)))&(abs(q[:,0])<=.325*abs(c)+.195*abs(s)+h)&(abs(q[:,1])<=.325*abs(s)+.195*abs(c)+h)
  center=np.array([3.,1.2])-(pose[:2]-.075*u);d=math.hypot(max(abs(center@u)-.325,0),max(abs(center@v)-.195,0))-.85
  return int(np.sum(hit)),d
 def receive(m,topic):
  nonlocal command
  a=np.array([m.linear.x,m.linear.y,m.angular.z]);commands[topic].append([monotonic()-start,*a.tolist()])
  if topic=='/grid_nav/cmd_vel':command=a
 def publish():
  nonlocal vel
  dt=.05;physical=vel.copy();queued.append(command.copy());applied=queued[max(0,len(queued)-3)];vel+=(applied*np.array([.56,1.,1.])-vel)*(1-np.exp(-dt/np.array([.15,.15,.10])))
  c,s=math.cos(pose[2]),math.sin(pose[2]);pose[0]+=dt*(c*physical[0]-s*physical[1]);pose[1]+=dt*(s*physical[0]+c*physical[1]);pose[2]+=dt*physical[2]
  stamp=node.get_clock().now().to_msg();body=TransformStamped(header=Header(stamp=stamp,frame_id='nav_odom'),child_frame_id='nav_base');body.transform.translation.x,body.transform.translation.y=map(float,pose[:2]);body.transform.rotation.z,body.transform.rotation.w=math.sin(pose[2]/2),math.cos(pose[2]/2)
  origin=TransformStamped(header=Header(stamp=stamp,frame_id='map'),child_frame_id='nav_odom');origin.transform.rotation.w=1.
  sensor=TransformStamped(header=body.header,child_frame_id='nav_lidar');sensor.transform=body.transform;tf.sendTransform([origin,body,sensor])
  m=Odometry(header=body.header,child_frame_id='nav_base');m.pose.pose.position.x,m.pose.pose.position.y=map(float,pose[:2]);m.pose.pose.orientation=body.transform.rotation;m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z=map(float,physical);odom.publish(m)
  hits,clear=collision();states.append([monotonic()-start,*pose.tolist(),*physical.tolist(),*command.tolist(),hits,clear])
 for t in commands:node.create_subscription(Twist,t,lambda m,t=t:receive(m,t),50)
 node.create_subscription(String,'/navigation/controller_diagnostics',lambda m:diagnostics.append([monotonic()-start,json.loads(m.data)]),100)
 node.create_subscription(CollisionMonitorState,'/collision_monitor_state',lambda m:cm_states.append([monotonic()-start,message_to_ordereddict(m)]),100)
 node.create_timer(.05,publish)
 def clouds():
  m=create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='nav_odom'),points);cloud.publish(m);terrain.publish(m)
 node.create_timer(.1,clouds)
 def launch(pkg,exe,extra):
  log=(out/(exe+'.log')).open('w');logs.append(log);p=subprocess.Popen(['ros2','run',pkg,exe,*extra],stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p)
 handle=None;answer=None;error=None;action_start=None
 try:
  launch('nav2_controller','controller_server',common+['-r','cmd_vel:=cmd_vel_nav'])
  launch('nav2_velocity_smoother','velocity_smoother',common+['-r','cmd_vel:=cmd_vel_nav'])
  launch('nav2_collision_monitor','collision_monitor',common)
  launch('nav2_lifecycle_manager','lifecycle_manager',['--ros-args','-r','__node:=lifecycle_manager_curve','--params-file',str(out/'lifecycle.yaml')])
  client=ActionClient(node,FollowPath,'/follow_path');assert client.wait_for_server(timeout_sec=45)
  wait(lambda:len(node.get_publishers_info_by_topic('/grid_nav/cmd_vel'))>0,45);sleep(2)
  assert 'lite3_base_bridge' not in node.get_node_names()
  path=[[float(x),0.,0.]for x in np.linspace(0,3,121)]
  path += [[3+1.2*math.sin(h),1.2-1.2*math.cos(h),float(h)]for h in np.linspace(0,math.pi/2,81)[1:]]
  path += [[4.2,float(y),math.pi/2]for y in np.linspace(1.2,4.2,121)[1:]]
  np.save(out/'path.npy',path);route=RosPath(header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map'))
  for x,y,h in path:
   m=PoseStamped(header=route.header);m.pose.position.x=x;m.pose.position.y=y;m.pose.orientation.z,m.pose.orientation.w=math.sin(h/2),math.cos(h/2);route.poses.append(m)
  action_start=monotonic()-start;handle=result(client.send_goal_async(FollowPath.Goal(path=route,controller_id='FollowPath',goal_checker_id='general_goal_checker',progress_checker_id='progress_checker')));assert handle.accepted
  future=handle.get_result_async()
  try:answer=result(future,args.duration)
  except TimeoutError:result(handle.cancel_goal_async(),5);answer=result(future,8);error='duration_timeout_cancelled'
  sleep(2)
 except Exception as e:error=repr(e)
 finally:
  for p in reversed(processes):
   if p.poll() is None:
    os.killpg(p.pid,signal.SIGINT)
    try:p.wait(timeout=8)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
  for f in logs:f.close()
  ex.shutdown();thread.join(timeout=5);node.destroy_node();rclpy.shutdown()
  a=np.array(states);hits=np.flatnonzero(a[:,10]>0);report={'label':args.label,'fixture':'R1.2 innerdisk radius .85; 0.05m costmap + same dense cloud to native CM','native_nodes':['controller_server','velocity_smoother','collision_monitor'],'plant':{'dt':.05,'delay':.1,'gain':[.56,1,1],'tau':[.15,.15,.10],'integrate_old_velocity':True},'action_start_s':action_start,'action_status':getattr(answer,'status',None),'action_result':str(getattr(answer,'result',None)),'error':error,'final_pose':pose.tolist(),'body_collision_samples':int(len(hits)),'first_collision':a[hits[0]].tolist()if len(hits)else None,'min_circle_body_clearance_m':float(a[:,11].min()),'cm_state_messages':len(cm_states),'final_output':command.tolist(),'samples':len(states)}
  (out/'report.json').write_text(json.dumps(report,indent=2));(out/'samples.json').write_text(json.dumps(dict(states=states,commands=commands,diagnostics=diagnostics,cm_states=cm_states)));os.sync();print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':main()


