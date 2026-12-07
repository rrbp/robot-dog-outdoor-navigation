import os, math, time, json, subprocess, signal
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import TransformStamped,Twist,TwistStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from lifecycle_msgs.srv import GetState
ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'tests/output/point_goal_test/simulation'; OUT.mkdir(parents=True,exist_ok=True)
rclpy.init(); n=Node('synthetic_point_goal'); tf=TransformBroadcaster(n)
odom=n.create_publisher(Odometry,'/lio/odom',10); cloud=n.create_publisher(__import__('sensor_msgs.msg',fromlist=['PointCloud2']).PointCloud2,'/sensors/lidar/points',10)
x=y=yaw=0.; v=w=0.; peak=[0.,0.]; last=time.monotonic()
def cmd(m):
 global v,w
 if hasattr(m,'twist'): m=m.twist
 v=m.linear.x; w=m.angular.z
 peak[0]=max(peak[0],abs(v));peak[1]=max(peak[1],abs(w))
n.create_subscription(Twist,'/point_goal_test/cmd_vel',cmd,10)
def tick():
 global x,y,yaw,last
 now=time.monotonic();dt=min(now-last,.1);last=now
 x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw+=w*dt
 stamp=n.get_clock().now().to_msg()
 t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_link';t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);tf.sendTransform(t)
 o=Odometry();o.header=t.header;o.child_frame_id='base_link';o.pose.pose.position.x=x;o.pose.pose.position.y=y;o.pose.pose.orientation=t.transform.rotation;o.twist.twist.linear.x=v;o.twist.twist.angular.z=w;odom.publish(o)
 # Dense 7m ring at valid obstacle height: clearing rays cover observed interior; endpoints outside marking range.
 h=Header();h.stamp=stamp;h.frame_id='base_link'
 cloud.publish(create_cloud_xyz32(h,[(7*math.cos(i*math.tau/7200),7*math.sin(i*math.tau/7200),.5) for i in range(7200)]))
n.create_timer(.05,tick)
log=open(OUT/'nav2.log','w')
p=subprocess.Popen(['ros2','launch',str(ROOT/'application/launch/point_goal_test.launch.py')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
result={}
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
def wait(f,seconds):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 if not f.done():raise RuntimeError('future timeout')
 return f.result()
try:
 ac=ActionClient(n,NavigateToPose,'navigate_to_pose')
 for i in range(60):
  spin(.5)
  if ac.server_is_ready():break
 spin(5)
 states={}
 for name in ['planner_server','controller_server','bt_navigator','velocity_smoother','collision_monitor']:
  c=n.create_client(GetState,name+'/get_state');f=c.call_async(GetState.Request());states[name]=wait(f,10).current_state.label
 result['native_states']=states
 g=NavigateToPose.Goal();g.pose.header.frame_id='odom';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=1.;g.pose.pose.orientation.w=1.
 handle=wait(ac.send_goal_async(g),10);result['accepted']=handle.accepted
 r=wait(handle.get_result_async(),150);result['status']=r.status;result['endpoint']=[x,y,yaw];result['position_error_m']=math.hypot(x-1,y)
 g.pose.pose.position.x=x+1;g.pose.header.stamp=n.get_clock().now().to_msg()
 h=wait(ac.send_goal_async(g),10);result['cancel_goal_accepted']=h.accepted
 spin(.5);c=wait(h.cancel_goal_async(),10);result['cancel_response_count']=len(c.goals_canceling);result['cancel_status']=wait(h.get_result_async(),15).status
except Exception as e:result['error']=repr(e)
finally:
 result['peak_velocity']=peak
 os.killpg(p.pid,signal.SIGINT)
 try:p.wait(timeout=15)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 result['cleanup_launch_returncode']=p.returncode
 result['scope']='Synthetic software only; no physical evidence, sensors, bridge, map server or static map.'
 (OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));n.destroy_node();rclpy.shutdown()

