
"""Closed-loop Nav2 on recorded map and obstacle snapshots; no base bridge."""
import argparse,json,math,os,signal,subprocess,threading,time,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap,CollisionMonitorState
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import TransformStamped,PoseStamped,Twist
from std_msgs.msg import Header,String
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from outdoor_navigation.field_profile import write_field_profile
assert os.environ.get('ROS_DOMAIN_ID') in ('117','118') and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
parser=argparse.ArgumentParser();parser.add_argument('scene',choices=['clear','first_obstacle','second_obstacle','dynamic_obstacle','blocked_then_clear','goal_change','controller_recovery','cancel_goal']);parser.add_argument('--duration',type=float,default=180)
parser.add_argument('--height-offset',type=float,default=0.)
parser.add_argument('--output-root',default='runs/field_navigation_fix')
parser.add_argument('--case-name')
args=parser.parse_args()
ROOT=Path.cwd();R=ROOT/'runs/south_gate_audit'
case=ROOT/args.output_root/(args.case_name or args.scene);case.mkdir(parents=True,exist_ok=True)
d=json.load(open(R/('second.json' if args.scene=='second_obstacle' else 'first.json')))
track=np.array(d['track']);start_t={'clear':.2,'first_obstacle':60.,'second_obstacle':40.,'dynamic_obstacle':60.,'blocked_then_clear':60.,'goal_change':.2,'controller_recovery':.2,'cancel_goal':.2}[args.scene]
row=track[np.argmin(abs(track[:,0]-start_t))]
pose=[float(row[1]),float(row[2]),float(Rotation.from_quat(row[4:8]).as_euler('xyz')[2])]
obstacles=np.empty((0,3))
if args.scene in ['first_obstacle','second_obstacle','dynamic_obstacle','blocked_then_clear']:
 key='48.6' if args.scene=='second_obstacle' else '69.74'
 meta=next(c for c in d['cloud_meta'] if str(c[0])==key)
 body=np.load(R/('second.npz' if args.scene=='second_obstacle' else 'first.npz'))['cloud_'+key]
 obstacles=Rotation.from_quat(meta[6:10]).apply(body)+np.array(meta[3:6])
if args.scene=='blocked_then_clear':
 # Artificial full-width wall in the recorded scene; this is a designed recovery
 # test, distinct from the two historical obstacle snapshots.
 obstacles=np.array([[x,pose[1]-4.,z] for x in np.arange(pose[0]-12,pose[0]+12,.04) for z in [-2.7,-2.5,-2.3]])
if len(obstacles):obstacles[:,2]+=args.height_offset
goal_pose=d['/plan_smoothed'][0][2][-1]
short_goal=min(d['/plan_smoothed'][0][2],key=lambda p:abs(p[1]-(pose[1]-15.)))
if args.scene=='controller_recovery':goal_pose=short_goal
profile,metadata,_=write_field_profile(case)
ctx=Context();ctx.init();node=rclpy.create_node('field_fix_snapshot_replay',context=ctx)
ex=SingleThreadedExecutor(context=ctx);ex.add_node(node)
br=TransformBroadcaster(node);sb=StaticTransformBroadcaster(node)
static=TransformStamped(header=Header(frame_id='base_link'),child_frame_id='lidar');static.transform.translation.x=.10011;static.transform.translation.z=.09874;static.transform.rotation.z=math.sqrt(.5);static.transform.rotation.w=math.sqrt(.5)
sb.sendTransform(static)
pub=node.create_publisher(Odometry,'/odom',10);cloud=node.create_publisher(PointCloud2,'/navigation/obstacles',10)
raw=node.create_publisher(PointCloud2,'/sensors/lidar/points',10)
# The native classifier is part of launch but no synthetic raw cloud is sent:
# replay supplies the already-classified historical observation, avoiding a second classifier.
vel=[0.,0.,0.];navvel=[0.,0.,0.];moving=False;begin=0.;last=time.monotonic()
trace=[];plans=[];decisions=[];cm=[];costs=[];commands=[];raw_commands=[]
def elapsed():return time.monotonic()-begin if moving else -1.
def cmd(m):
 vel[:]=[m.linear.x,m.linear.y,m.angular.z]
 if moving:commands.append([elapsed(),*vel])
def navcmd(m):
 navvel[:]=[m.linear.x,m.linear.y,m.angular.z]
 if moving:raw_commands.append([elapsed(),*navvel])
node.create_subscription(Twist,'/diagnostic/cmd_vel',cmd,10)
node.create_subscription(Twist,'/cmd_vel_nav',navcmd,10)
node.create_subscription(RosPath,'/plan_smoothed',lambda m:plans.append([elapsed(),[[p.pose.position.x,p.pose.position.y] for p in m.poses]]),10)
node.create_subscription(String,'/navigation/path_decision',lambda m:decisions.append([elapsed(),json.loads(m.data)]),20)
node.create_subscription(CollisionMonitorState,'/collision_monitor_state',lambda m:cm.append([elapsed(),int(m.action_type),m.polygon_name]),10)
for topic in ['/global_costmap/costmap_raw','/local_costmap/costmap_raw']:
 node.create_subscription(Costmap,topic,lambda m,t=topic:costs.append([elapsed(),t,int(np.count_nonzero(np.array(m.data)))]),10)
def z_at(y):return float(np.interp(-y,-track[:,2],track[:,3]))+args.height_offset
def tick():
 global last
 now=time.monotonic();dt=min(now-last,.1);last=now
 if moving:
  vx,vy,w=vel;c=math.cos(pose[2]);s=math.sin(pose[2])
  if not (args.scene=='controller_recovery' and 2.<elapsed()<27.):
   pose[0]+=(vx*c-vy*s)*dt;pose[1]+=(vx*s+vy*c)*dt;pose[2]+=w*dt
  trace.append([elapsed(),*pose,*vel,*navvel])
 stamp=node.get_clock().now().to_msg()
 tf=TransformStamped(header=Header(stamp=stamp,frame_id='odom'),child_frame_id='base_link')
 tf.transform.translation.x,tf.transform.translation.y=pose[:2];tf.transform.translation.z=z_at(pose[1])
 tf.transform.rotation.z=math.sin(pose[2]/2);tf.transform.rotation.w=math.cos(pose[2]/2)
 mt=TransformStamped(header=Header(stamp=stamp,frame_id='map'),child_frame_id='odom');mt.transform.rotation.w=1.
 br.sendTransform([mt,tf])
 o=Odometry(header=tf.header,child_frame_id='base_link');o.pose.pose.position.x,o.pose.pose.position.y=pose[:2];o.pose.pose.position.z=tf.transform.translation.z;o.pose.pose.orientation=tf.transform.rotation
 o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z=vel
 if args.scene=='controller_recovery' and 2.<elapsed()<27.:
  o.twist.twist.linear.x=o.twist.twist.linear.y=o.twist.twist.angular.z=0.
 pub.publish(o)
def sense():
 stamp=node.get_clock().now().to_msg()
 origin=np.array([*pose[:2],z_at(pose[1])]);rot=Rotation.from_euler('z',pose[2])
 visible=obstacles
 if args.scene in ['dynamic_obstacle','blocked_then_clear','goal_change','controller_recovery','cancel_goal'] and elapsed()<2.:visible=np.empty((0,3))
 if args.scene=='blocked_then_clear' and elapsed()>12.:visible=np.empty((0,3))
 near=visible[np.linalg.norm(visible[:,:2]-origin[:2],axis=1)<6.] if len(visible) else visible
 body=rot.inv().apply(near-origin) if len(near) else near
 # Obstacle cloud is expressed in lidar so its observation origin is physical.
 lidar=Rotation.from_euler('z',-math.pi/2).apply(body-np.array([.10011,0.,.09874])) if len(body) else body
 cloud.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),lidar))
 if args.scene=='blocked_then_clear' and elapsed()>12.:
  # Empty scene observed with full-range rays. Only clearing consumes these
  # synthetic ground returns; the ground classifier is disabled in this replay.
  angles=np.linspace(-math.pi,math.pi,720,endpoint=False)
  rays=np.column_stack((7.9*np.cos(angles),7.9*np.sin(angles),np.full(len(angles),-.4)))
  raw.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),rays))
node.create_timer(.025,tick);node.create_timer(.1,sense)
worker=threading.Thread(target=ex.spin);worker.start()
log=(case/'stack.log').open('w')
stack=subprocess.Popen(['ros2','launch','dog_nav_bringup','grid_nav.launch.py','map_meta:='+str(ROOT/'maps/lite3_480s_stride4/map_meta.yaml'),'robot_params_file:='+profile['robot_params_file'],'cmd_vel_topic:=/diagnostic/cmd_vel','classify_obstacles:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
record={'scene':args.scene,'recorded_start_t':start_t,'start':pose.copy(),'goal':goal_pose,'profile':metadata,'obstacle_points':len(obstacles),'max_duration':args.duration,'ros_domain':os.environ['ROS_DOMAIN_ID'],'height_offset_m':args.height_offset}
handle=None
def wait(f,t=30):
 end=time.monotonic()+t
 while not f.done() and time.monotonic()<end:time.sleep(.01)
 if not f.done():raise TimeoutError('ROS response')
 return f.result()
try:
 lifecycle=node.create_client(GetState,'/collision_monitor/get_state')
 assert lifecycle.wait_for_service(timeout_sec=40)
 deadline=time.monotonic()+40
 while time.monotonic()<deadline:
  if wait(lifecycle.call_async(GetState.Request())).current_state.id==3:break
  time.sleep(.2)
 else:raise RuntimeError('Nav2 not active')
 assert not any('base_bridge' in n for n in node.get_node_names())
 record['runtime_parameters']={}
 for target,names in {
  '/local_costmap/local_costmap':['global_frame','obstacle_layer.min_obstacle_height','obstacle_layer.max_obstacle_height','obstacle_layer.classified_obstacles.min_obstacle_height','obstacle_layer.classified_obstacles.max_obstacle_height','obstacle_layer.observation_sources'],
  '/global_costmap/global_costmap':['global_frame','obstacle_layer.min_obstacle_height','obstacle_layer.max_obstacle_height','obstacle_layer.classified_obstacles.min_obstacle_height','obstacle_layer.classified_obstacles.max_obstacle_height','obstacle_layer.observation_sources'],
  '/bt_navigator':['default_server_timeout','default_cancel_timeout'],
  '/collision_monitor':['polygons','FootprintApproach.action_type','FootprintApproach.time_before_collision','FootprintApproach.min_points','classified_obstacles.min_height','classified_obstacles.max_height'],
 }.items():
  pc=node.create_client(GetParameters,target+'/get_parameters');assert pc.wait_for_service(timeout_sec=5)
  req=GetParameters.Request();req.names=names
  record['runtime_parameters'][target]={k:parameter_value_to_python(v) for k,v in zip(names,wait(pc.call_async(req)).values)}
 files=['navigation_agent/src/dog_nav_bringup/launch/grid_nav.launch.py','navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid.xml','navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml','application/nav2_field_plugins/path_policy_bt.cpp','install/outdoor_nav2_field_plugins/lib/liboutdoor_path_policy_bt_node.so']
 record['sha256']={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files}
 client=ActionClient(node,NavigateToPose,'/navigate_to_pose');assert client.wait_for_server(timeout_sec=30)
 time.sleep(2)
 goal=NavigateToPose.Goal();goal.pose=PoseStamped(header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map'))
 goal.pose.pose.position.x,goal.pose.pose.position.y,goal.pose.pose.position.z=goal_pose[:3]
 goal.pose.pose.orientation.x,goal.pose.pose.orientation.y,goal.pose.pose.orientation.z,goal.pose.pose.orientation.w=goal_pose[3:]
 begin=time.monotonic();moving=True;handle=wait(client.send_goal_async(goal));assert handle.accepted
 result=handle.get_result_async();report_at=10;preempted=False
 while not result.done() and elapsed()<args.duration:
  if args.scene=='cancel_goal' and not preempted and elapsed()>4.:
   record['cancel_time']=elapsed();response=wait(handle.cancel_goal_async())
   record['cancel_accepted']=bool(response.goals_canceling);preempted=True
  if args.scene=='goal_change' and not preempted and elapsed()>4.:
   record['initial_goal']=record['goal'];record['goal']=short_goal
   goal.pose.pose.position.x,goal.pose.pose.position.y,goal.pose.pose.position.z=short_goal[:3]
   goal.pose.pose.orientation.x,goal.pose.pose.orientation.y,goal.pose.pose.orientation.z,goal.pose.pose.orientation.w=short_goal[3:]
   goal.pose.header.stamp=node.get_clock().now().to_msg()
   previous_result=result;handle=wait(client.send_goal_async(goal));assert handle.accepted
   result=handle.get_result_async();preempted=True;record['goal_change_time']=elapsed()
  if elapsed()>=report_at:
   print(args.scene,'t',round(elapsed(),1),'pose',np.round(pose,3).tolist(),'v',np.round(vel,3).tolist(),'plans',len(plans),'decision',decisions[-1:] ,'cm',cm[-1:],flush=True);report_at+=10
  time.sleep(.05)
 if result.done():
  result=wait(result);record['action_status']=result.status;record['action_result']=str(result.result)
  # Observe the post-result command pipeline instead of exiting before its zero.
  record['result_time']=elapsed()
  time.sleep(2.)
  record['settled_velocity']=vel.copy()
 else:
  wait(handle.cancel_goal_async());record['action_status']='diagnostic_duration'
 record['endpoint']=pose.copy()
 if args.scene=='goal_change' and preempted and previous_result.done():
  record['previous_goal_status']=previous_result.result().status
except Exception as e:
 record['exception']=repr(e);raise
finally:
 moving=False
 if stack.poll() is None:
  stack.send_signal(signal.SIGINT)
  try:stack.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(stack.pid,signal.SIGTERM);stack.wait(timeout=10)
 log.close();ex.shutdown();worker.join(5);node.destroy_node();ctx.shutdown()
 record.update(trace=trace,plans=plans,decisions=decisions,collision_states=cm,costmaps=costs,commands=commands,raw_commands=raw_commands)
 (case/'result.json').write_text(json.dumps(record))
 print('RESULT',args.scene,record.get('action_status'),record.get('action_result'),record.get('exception'),'plans',len(plans),flush=True)
