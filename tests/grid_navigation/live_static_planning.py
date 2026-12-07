import time,json,subprocess,signal,math,os
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
ROOT=Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'tests/output/grid_navigation/live_static_planning';OUT.mkdir(parents=True,exist_ok=True)
existing=subprocess.run(['pgrep','-af','nonmotion_imu_bridge|nonmotion_lidar_bridge|fastlivo_mapping|point_goal_test.launch.py'],capture_output=True,text=True).stdout;assert not existing,existing
rclpy.init();n=rclpy.create_node('live_static_planning_probe');group=ReentrantCallbackGroup();shutdown=n.create_client(ManageLifecycleNodes,'/point_goal_test_lifecycle/manage_nodes',callback_group=group);ac=ActionClient(n,ComputePathToPose,'/compute_path_to_pose',callback_group=group)
stateclients={name:n.create_client(GetState,'/'+name+'/get_state',callback_group=group) for name in ['planner_server','controller_server','bt_navigator','velocity_smoother','collision_monitor']}
latest={};counts={};cmd=[]
def callback(t,m):latest[t]=m;counts[t]=counts.get(t,0)+1
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
for t,typ in [('/lio/odom',Odometry),('/global_costmap/costmap_raw',Costmap),('/local_costmap/costmap_raw',Costmap)]:n.create_subscription(typ,t,lambda m,t=t:callback(t,m),q)
n.create_subscription(Twist,'/point_goal_test/cmd_vel',lambda m:cmd.append(time.time()),q)
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def wait(f,seconds=5):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 return f.result() if f.done() else None
result={'scope':'Real sensor costmaps and ComputePathToPose only; robot remains on table; no navigation goals/arm/bridge/43893'};processes=[]
try:
 for launch,log in [('point_goal_inputs.launch.py','inputs.log'),('point_goal_test.launch.py','nav2.log')]:processes.append(subprocess.Popen(['ros2','launch',str(ROOT/'application/launch'/launch)],stdout=open(OUT/log,'w'),stderr=subprocess.STDOUT,start_new_session=True))
 spin(25);result['lifecycle']={}
 for name,c in stateclients.items():
  if c.wait_for_service(timeout_sec=.5):
   response=wait(c.call_async(GetState.Request()));result['lifecycle'][name]=response.current_state.label if response else 'timeout'
 result['costmaps']={}
 for t in ['/global_costmap/costmap_raw','/local_costmap/costmap_raw']:
  if t in latest:
   m=latest[t];data=list(m.data);result['costmaps'][t]=dict(count=counts[t],frame=m.header.frame_id,width=m.metadata.size_x,height=m.metadata.size_y,resolution=m.metadata.resolution,unknown=data.count(255),free=data.count(0),lethal=data.count(254),minimum=min(data),maximum=max(data),stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
 if '/lio/odom' in latest and ac.wait_for_server(timeout_sec=1):
  pose=latest['/lio/odom'].pose.pose;o=pose.orientation;yaw=math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z));goal=ComputePathToPose.Goal();goal.use_start=False;goal.goal.header.frame_id='odom';goal.goal.header.stamp=n.get_clock().now().to_msg();goal.goal.pose.position.x=pose.position.x+.5*math.cos(yaw);goal.goal.pose.position.y=pose.position.y+.5*math.sin(yaw);goal.goal.pose.orientation=o;goal.planner_id='GridBased'
  result['goal']=[goal.goal.pose.position.x,goal.goal.pose.position.y,yaw];h=wait(ac.send_goal_async(goal));result['planning_accepted']=h.accepted if h else False
  if h and h.accepted:
   r=wait(h.get_result_async(),8)
   if r:result['planning_result']=dict(status=r.status,error_code=r.result.error_code,error_msg=r.result.error_msg,poses=len(r.result.path.poses),frame=r.result.path.header.frame_id)
 result['nodes']=n.get_node_names();result['cmd_vel_publishers']=n.count_publishers('/cmd_vel');result['command_message_count']=len(cmd);assert result['cmd_vel_publishers']==0;assert len(cmd)==0
except Exception as e:result['error']=repr(e)
finally:
 if shutdown.wait_for_service(timeout_sec=1):
  request=ManageLifecycleNodes.Request();request.command=4;r=wait(shutdown.call_async(request),8);result['lifecycle_shutdown_success']=r.success if r else False
 for p in reversed(processes):
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();result['cleanup_timeout']=True
 result['launch_returncodes']=[p.returncode for p in processes];n.destroy_node();rclpy.shutdown();(OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
