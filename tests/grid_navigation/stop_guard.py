"""Isolated native CollisionMonitor STOP test; never starts a robot sender."""
import os,time,json,subprocess,signal
from pathlib import Path
import yaml,rclpy
from geometry_msgs.msg import Twist,TransformStamped,PolygonStamped,Point32
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
R=Path('/home/zhaolab/outdoor_navigation');O=R/'tests/output/grid_navigation/stop_guard';O.mkdir(parents=True,exist_ok=True)
assert os.environ.get('ROS_DOMAIN_ID')=='99' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
base=R/'navigation_agent/src/dog_nav_bringup/config'
override=O/'params.yaml';override.write_text(yaml.safe_dump({'collision_monitor':{'ros__parameters':{'cmd_vel_in_topic':'/stop_test/input','cmd_vel_out_topic':'/stop_test/output','observation_sources':['classified_obstacles'],'classified_obstacles':{'topic':'/stop_test/obstacles'},'FootprintApproach':{'footprint_topic':'/stop_test/footprint'}}}}))
rclpy.init();n=rclpy.create_node('stop_guard_probe');tf=TransformBroadcaster(n)
vel=n.create_publisher(Twist,'/stop_test/input',10);cloud=n.create_publisher(PointCloud2,'/stop_test/obstacles',10);foot=n.create_publisher(PolygonStamped,'/stop_test/footprint',10)
received=[];phase='clear';publishing=True
n.create_subscription(Twist,'/stop_test/output',lambda m:received.append((phase,time.monotonic(),m.linear.x,m.angular.z)),10)
def tick():
 stamp=n.get_clock().now().to_msg();t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_link';t.transform.rotation.w=1.;tf.sendTransform(t)
 poly=PolygonStamped();poly.header.stamp=stamp;poly.header.frame_id='base_link';poly.polygon.points=[Point32(x=x,y=y,z=0.) for x,y in [(.41,.27),(.41,-.27),(-.41,-.27),(-.41,.27)]];foot.publish(poly)
 if publishing:
  h=Header();h.stamp=stamp;h.frame_id='base_link';pts=[(.5,-.1+i*.025,.05) for i in range(9)] if phase=='near' else [];cloud.publish(create_cloud_xyz32(h,pts))
 v=Twist();v.linear.x=.1;vel.publish(v)
n.create_timer(.05,tick)
client=n.create_client(ChangeState,'/collision_monitor/change_state')
def spin(seconds):
 until=time.monotonic()+seconds
 while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.02)
def transition(value):
 req=ChangeState.Request();req.transition.id=value;f=client.call_async(req);end=time.monotonic()+10
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 assert f.done() and f.result().success, value
cmd=['/opt/ros/jazzy/lib/nav2_collision_monitor/collision_monitor','--ros-args']
for path in [base/'nav2_params.yaml',base/'nav2_params_lite3.yaml',base/'lidar_obstacles.yaml',override]:cmd+=['--params-file',str(path)]
p=subprocess.Popen(cmd,stdout=open(O/'native.log','w'),stderr=subprocess.STDOUT,start_new_session=True);result={'scope':'Synthetic domain99 localhost; no bridge/arm or UDP43893; velocities only /stop_test/*'}
try:
 assert client.wait_for_service(timeout_sec=10)
 transition(Transition.TRANSITION_CONFIGURE);transition(Transition.TRANSITION_ACTIVATE)
 for phase,publishing,duration in [('clear',True,2.5),('near',True,2.),('removed',True,2.),('stale',False,2.5)]:
  begin=time.monotonic();spin(duration);vals=[x[2] for x in received if x[0]==phase and x[1]>begin+max(.8,duration-1.)]
  result[phase]={'count':len(vals),'min_vx':min(vals) if vals else None,'max_vx':max(vals) if vals else None}
 assert result['clear']['min_vx']>.09,result
 assert result['near']['count']>0 and result['near']['max_vx']==0.,result
 assert result['removed']['min_vx']>.09,result
 assert result['stale']['count']>0 and result['stale']['max_vx']==0.,result
 result['physical_cmd_publishers']=n.count_publishers('/cmd_vel');assert result['physical_cmd_publishers']==0
 result['passed']=True
except Exception as e:result['error']=repr(e);result['passed']=False
finally:
 try:transition(Transition.TRANSITION_DEACTIVATE);transition(Transition.TRANSITION_CLEANUP)
 except Exception as e:result['shutdown_error']=repr(e)
 p.send_signal(signal.SIGINT)
 try:p.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 result['returncode']=p.returncode;n.destroy_node();rclpy.shutdown();(O/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
