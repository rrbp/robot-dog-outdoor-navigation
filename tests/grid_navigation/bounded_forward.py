"""Operator-approved forward pulse via existing smoother/collision monitor/base bridge.
Default is a dry-run: no ROS node or arm call. Requires live local test inputs and
an explicitly started DISARMED bridge subscribing /point_goal_test/cmd_vel.
"""
ALLOW_PHYSICAL_MOTION = False
SPEED_M_S = 0.05
DURATION_S = 1.0
if not ALLOW_PHYSICAL_MOTION:
    print('DRY RUN: forward 0.05 m/s for at most 1 second; zero then disarm. No robot connection.')
    raise SystemExit(0)
import os,time,json,math
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from dog_nav_interfaces.msg import BaseState
from std_srvs.srv import Trigger
assert os.environ.get('ROS_DOMAIN_ID') == '97'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
rclpy.init();n=rclpy.create_node('bounded_forward_test');state=None;seen=0.;pose=None;pose_seen=0.
def on_state(m):
 global state,seen
 state=m;seen=time.monotonic()
def on_odom(m):
 global pose,pose_seen
 pose=m.pose.pose;pose_seen=time.monotonic()
n.create_subscription(BaseState,'/dog/base_state',on_state,10)
n.create_subscription(Odometry,'/lio/odom',on_odom,10)
pub=n.create_publisher(Twist,'/point_goal_test/cmd_vel_raw',10)
arm=n.create_client(Trigger,'/lite3_base_bridge/arm');disarm=n.create_client(Trigger,'/lite3_base_bridge/disarm')
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
def call(c):
 assert c.wait_for_service(timeout_sec=2.)
 f=c.call_async(Trigger.Request());end=time.monotonic()+3.
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 assert f.done() and f.result().success
result={'requested_speed_m_s':SPEED_M_S,'max_duration_s':DURATION_S,'scope':'Explicitly approved short physical forward pulse'};armed=False
try:
 spin(1.5)
 assert state is not None and time.monotonic()-seen<.2 and state.connected and state.ready and state.basic_state==6
 assert not state.armed and not state.in_control and abs(state.vx)<.02 and abs(state.wz)<.05
 assert pose is not None and time.monotonic()-pose_seen<.3
 x0,y0=pose.position.x,pose.position.y
 q=pose.orientation;yaw0=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 result["initial_lio_pose"]=[x0,y0,yaw0]
 armed=True;call(arm);spin(.12);assert state.armed
 start=time.monotonic();peak=0.
 while time.monotonic()-start<DURATION_S:
  assert time.monotonic()-seen<.2 and state.connected and state.ready and state.armed and not state.fault
  assert time.monotonic()-pose_seen<.3
  assert math.hypot(pose.position.x-x0,pose.position.y-y0)<.08
  assert max(abs(state.vx),abs(state.vy))<.15 and abs(state.wz)<.2
  msg=Twist();msg.linear.x=SPEED_M_S;pub.publish(msg);peak=max(peak,abs(state.vx));spin(min(.04,max(0.,DURATION_S-(time.monotonic()-start))))
 result['command_window_s']=time.monotonic()-start
 result['peak_reported_vx']=peak
except Exception as e:result['error']=repr(e)
finally:
 if armed:
  end=time.monotonic()+.7
  while time.monotonic()<end:pub.publish(Twist());spin(.04)
  try:call(disarm);result['disarmed']=True
  except Exception as e:result['disarm_error']=repr(e)
  spin(.3)
 if pose is not None and 'x0' in locals():
  dx,dy=pose.position.x-x0,pose.position.y-y0
  result['lio_displacement_m']=math.hypot(dx,dy);result['body_relative_displacement_m']=[dx*math.cos(yaw0)+dy*math.sin(yaw0),-dx*math.sin(yaw0)+dy*math.cos(yaw0)]
 if state is not None:result['final_reported_velocity']=[state.vx,state.vy,state.wz];result['final_armed']=state.armed
 out=Path('/home/zhaolab/outdoor_navigation/tests/output/grid_navigation/physical_forward');out.mkdir(parents=True,exist_ok=True);(out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));n.destroy_node();rclpy.shutdown()
