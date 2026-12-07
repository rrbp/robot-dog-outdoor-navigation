
"""Native MPPI counterfactual on recorded paths, isolated domain, synthetic body only."""
import os,json,math,time,threading,subprocess,signal
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from nav2_msgs.action import FollowPath
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import TransformStamped,PoseStamped,Twist
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import TransformBroadcaster
assert os.environ['ROS_DOMAIN_ID']=='117' and os.environ['ROS_LOCALHOST_ONLY']=='1'
ROOT=Path.cwd();OUT=ROOT/'runs/south_gate_audit/state_tracking_probe3';OUT.mkdir(exist_ok=True)
D=json.loads((ROOT/'runs/south_gate_audit/first.json').read_text())
P=D['/plan_smoothed'];TRACK=np.array(D['track'])
PROFILE=ROOT/'runs/web_console/a9a32e00122143dfa4555a426dd4d896/nav2_lite3_field.yaml'
START_ID=8;T0=P[START_ID][0];DURATION=28
def wait(f,t=15):
 end=time.monotonic()+t
 while not f.done() and time.monotonic()<end:time.sleep(.01)
 if not f.done():raise TimeoutError()
 return f.result()
def run(mode):
 case=OUT/(mode+('_speed055' if os.environ.get('DIAGNOSTIC_SPEED_CAP') else ''));case.mkdir(exist_ok=True)
 config=yaml.safe_load(PROFILE.read_text())
 config['controller_server']['ros__parameters']['FollowPath']['visualize']=True
 if mode=='state_strong_alignment':
  config['controller_server']['ros__parameters']['FollowPath']['PathAlignCritic']['cost_weight']=70.0
 if os.environ.get('DIAGNOSTIC_SPEED_CAP'):
  config['controller_server']['ros__parameters']['FollowPath']['vx_max']=float(os.environ['DIAGNOSTIC_SPEED_CAP'])
 (case/'params.yaml').write_text(yaml.safe_dump(config))
 ctx=Context();ctx.init();node=rclpy.create_node('recorded_path_counterfactual',context=ctx)
 ex=SingleThreadedExecutor(context=ctx);ex.add_node(node)
 br=TransformBroadcaster(node);pub=node.create_publisher(Odometry,'/odom',10)
 cloud=node.create_publisher(PointCloud2,'/navigation/obstacles',10)
 OD=np.array(D['/odom'])
 row=TRACK[np.argmin(abs(TRACK[:,0]-T0))]
 yaw=Rotation.from_quat(row[4:8]).as_euler('xyz')[2]
 pos=[float(row[1]),float(row[2]),float(yaw)];vel=[0.,0.,0.]
 trace=[];locals_=[];cmds=[];sent=[];moving=False;last=time.monotonic();begin=0
 def command(msg):
  vel[:]=[msg.linear.x,msg.linear.y,msg.angular.z]
  if moving:cmds.append([time.monotonic()-begin,*vel])
 def tick():
  nonlocal last
  now=time.monotonic();dt=min(now-last,.1);last=now
  live_t=T0+(now-begin if moving else 0.)
  pos[0]=float(np.interp(live_t,TRACK[:,0],TRACK[:,1]))
  pos[1]=float(np.interp(live_t,TRACK[:,0],TRACK[:,2]))
  tj=int(np.argmin(abs(TRACK[:,0]-live_t)))
  pos[2]=float(Rotation.from_quat(TRACK[tj,4:8]).as_euler('xyz')[2])
  oj=int(np.searchsorted(OD[:,0],live_t,side='right')-1);oj=max(oj,0)
  recorded_twist=OD[oj,9:12].tolist()
  if mode=='state_pose_velocity':
   a=int(np.argmin(abs(OD[:,0]-(live_t-.3))));b=int(np.argmin(abs(OD[:,0]-(live_t+.3))))
   duration=OD[b,1]-OD[a,1]
   dr=(OD[b,2:5]-OD[a,2:5])/duration
   current=Rotation.from_quat(OD[oj,5:9])
   speed=current.inv().apply(dr)
   rate=(Rotation.from_quat(OD[a,5:9]).inv()*Rotation.from_quat(OD[b,5:9])).as_rotvec()/duration
   recorded_twist=[float(speed[0]),float(speed[1]),float(rate[2])]
  if moving:
   trace.append([now-begin,*pos,*vel,*recorded_twist])
  stamp=node.get_clock().now().to_msg()
  tf=TransformStamped(header=Header(stamp=stamp,frame_id='odom'),child_frame_id='base_link')
  tf.transform.translation.x,tf.transform.translation.y=pos[:2]
  tf.transform.rotation.z=math.sin(pos[2]/2);tf.transform.rotation.w=math.cos(pos[2]/2)
  mt=TransformStamped(header=Header(stamp=stamp,frame_id='map'),child_frame_id='odom');mt.transform.rotation.w=1.
  br.sendTransform([mt,tf])
  o=Odometry(header=tf.header,child_frame_id='base_link');o.pose.pose.position.x,o.pose.pose.position.y=pos[:2];o.pose.pose.orientation=tf.transform.rotation
  o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z=recorded_twist;pub.publish(o)
 def local(msg):
  if moving:locals_.append([time.monotonic()-begin,[[p.pose.position.x,p.pose.position.y] for p in msg.poses]])
 node.create_subscription(Twist,'/diagnostic/cmd_vel',command,10)
 node.create_subscription(RosPath,'/transformed_global_plan',local,10)
 node.create_timer(.025,tick)
 node.create_timer(.10,lambda:cloud.publish(create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='odom'),[])))
 worker=threading.Thread(target=ex.spin);worker.start()
 logfile=(case/'stack.log').open('w')
 stack=subprocess.Popen(['ros2','launch','dog_nav_bringup','grid_nav.launch.py',
  'map_meta:='+str(ROOT/'maps/lite3_480s_stride4/map_meta.yaml'),
  'robot_params_file:='+str(case/'params.yaml'),'cmd_vel_topic:=/diagnostic/cmd_vel'],
  stdout=logfile,stderr=subprocess.STDOUT,start_new_session=True)
 record={'mode':mode,'start_path_id':START_ID,'start_live_t':T0,'start_xyyaw':pos.copy(),'duration_s':DURATION,'diagnostic_speed_cap':os.environ.get('DIAGNOSTIC_SPEED_CAP')}
 handle=None
 try:
  client=ActionClient(node,FollowPath,'/follow_path')
  assert client.wait_for_server(timeout_sec=40)
  deadline=time.monotonic()+35
  while time.monotonic()<deadline and not node.get_publishers_info_by_topic('/diagnostic/cmd_vel'):time.sleep(.1)
  status_client=node.create_client(GetState,'/collision_monitor/get_state')
  assert status_client.wait_for_service(timeout_sec=30)
  deadline=time.monotonic()+40
  while time.monotonic()<deadline:
   if wait(status_client.call_async(GetState.Request())).current_state.id==3:break
   time.sleep(.2)
  else:raise RuntimeError('isolated lifecycle did not activate')
  assert not any('base_bridge' in n for n in node.get_node_names())
  assert node.get_publishers_info_by_topic('/diagnostic/cmd_vel')
  def send(i):
   path=RosPath(header=Header(frame_id='map',stamp=node.get_clock().now().to_msg()))
   for v in P[i][2]:
    p=PoseStamped(header=path.header);p.pose.position.x,p.pose.position.y,p.pose.position.z=v[:3]
    p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=v[3:]
    path.poses.append(p)
   h=wait(client.send_goal_async(FollowPath.Goal(path=path,controller_id='FollowPath',goal_checker_id='general_goal_checker',progress_checker_id='progress_checker')))
   assert h.accepted
   sent.append([time.monotonic()-begin,i,P[i][0]])
   return h
  begin=time.monotonic();handle=send(START_ID);moving=True
  idx=START_ID+1;next_report=10
  while time.monotonic()-begin<DURATION:
   elapsed=time.monotonic()-begin
   if mode.startswith('state_') and idx<len(P) and elapsed>=P[idx][0]-T0:
    handle=send(idx);idx+=1
   if elapsed>=next_report:
    print(mode,'elapsed',round(elapsed,1),'xy',pos[:2],flush=True);next_report+=10
   time.sleep(.02)
  moving=False
  wait(handle.cancel_goal_async())
  record['outcome']='duration_complete';record['endpoint']=pos.copy()
 except Exception as e:record['exception']=repr(e);raise
 finally:
  moving=False
  if stack.poll() is None:
   stack.send_signal(signal.SIGINT)
   try:stack.wait(timeout=15)
   except subprocess.TimeoutExpired:os.killpg(stack.pid,signal.SIGTERM);stack.wait(timeout=10)
  logfile.close();ex.shutdown();worker.join(5);node.destroy_node();ctx.shutdown()
  record['trace']=trace;record['controller_local_paths']=locals_;record['commands']=cmds;record['sent_paths']=sent
  (case/'result.json').write_text(json.dumps(record))
 print('DONE',mode,'endpoint',record.get('endpoint'),'paths',len(sent),'localplans',len(locals_),flush=True)
 return record
for mode in ['state_pose_velocity','state_strong_alignment']:run(mode)
