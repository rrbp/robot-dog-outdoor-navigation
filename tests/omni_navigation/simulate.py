"""Software-only native Nav2/CollisionMonitor acceptance; never starts a base bridge."""
import os
assert os.environ['ROS_DOMAIN_ID'] == '91'
assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
import math, time, json, signal, subprocess, threading, importlib.util
from pathlib import Path
import yaml, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped, Twist, PolygonStamped, Point32
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition
ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'runs/omni_navigation'; OUT.mkdir(parents=True,exist_ok=True)
FIX=OUT/'fixture'; FIX.mkdir(exist_ok=True)
(FIX/'map.pgm').write_bytes(b'P5\n200 200\n255\n'+bytes([254])*40000)
(FIX/'grid.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=.1,origin=[-10.,-10.,0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
(FIX/'annotations.yaml').write_text(yaml.safe_dump(dict(map_version='omni-synthetic',annotations=[])))
for name in ['extrinsics.yaml','rtabmap.yaml']:(FIX/name).write_text('{}\n')
(FIX/'map_meta.yaml').write_text(yaml.safe_dump(dict(map_version='omni-synthetic',frame='map',frame_id='map',nav_grid='grid.yaml',nav_grid_image='map.pgm',annotations='annotations.yaml',extrinsics='extrinsics.yaml',rtabmap_config='rtabmap.yaml')))
spec=importlib.util.spec_from_file_location('field_runner',ROOT/'application/scripts/outdoor_field_session.py')
field=importlib.util.module_from_spec(spec);spec.loader.exec_module(field);field.MAP_META=FIX/'map_meta.yaml'
GEN=OUT/'generated'; GEN.mkdir(exist_ok=True)
if (GEN/'map_snapshot').exists():
 import shutil
 shutil.rmtree(GEN/'map_snapshot')
manifest=field.prepare(GEN)
robot=GEN/'nav2_lite3_field.yaml'
result=dict(scope='Synthetic free map; domain91 localhost; no physical bridge or arm',manifest=manifest)
rclpy.init();n=Node('omni_virtual_test');tf=TransformBroadcaster(n)
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n)
thread=threading.Thread(target=ex.spin);thread.start()
odom=n.create_publisher(Odometry,'/odom',10)
raw=n.create_publisher(PointCloud2,'/sensors/lidar/points',10)
x=y=yaw=0.;velocity=[0.,0.,0.];samples=[];last=time.monotonic();integrate=True
def receive(m):
 global velocity
 velocity=[m.linear.x,m.linear.y,m.angular.z]
 samples.append([time.monotonic(),*velocity,x,y,yaw])
n.create_subscription(Twist,'/grid_nav/cmd_vel',receive,10)
def tick():
 global x,y,yaw,last
 now=time.monotonic();dt=min(now-last,.1);last=now
 if integrate:
  vx,vy,wz=velocity
  x+=(vx*math.cos(yaw)-vy*math.sin(yaw))*dt
  y+=(vx*math.sin(yaw)+vy*math.cos(yaw))*dt
  yaw+=wz*dt
 stamp=n.get_clock().now().to_msg()
 t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_link'
 t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);tf.sendTransform(t)
 t0=TransformStamped();t0.header.stamp=stamp;t0.header.frame_id='map';t0.child_frame_id='odom';t0.transform.rotation.w=1.;tf.sendTransform(t0)
 o=Odometry();o.header=t.header;o.child_frame_id='base_link';o.pose.pose.position.x=x;o.pose.pose.position.y=y;o.pose.pose.orientation=t.transform.rotation
 o.twist.twist.linear.x=velocity[0];o.twist.twist.linear.y=velocity[1];o.twist.twist.angular.z=velocity[2];odom.publish(o)
n.create_timer(.05,tick)
def empty_cloud():raw.publish(create_cloud_xyz32(Header(stamp=n.get_clock().now().to_msg(),frame_id='base_link'),[]))
raw_timer=n.create_timer(.1,empty_cloud)
def wait(f,seconds=20):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:time.sleep(.05)
 assert f.done(),'future timeout'
 return f.result()
def stop(process):
 if process.poll() is not None:return process.returncode
 process.send_signal(signal.SIGINT)
 try:process.wait(timeout=20)
 except subprocess.TimeoutExpired:
  os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)
 return process.returncode
def shutdown_stack():
 c=n.create_client(ManageLifecycleNodes,'/lifecycle_manager_navigation/manage_nodes')
 assert c.wait_for_service(timeout_sec=5)
 req=ManageLifecycleNodes.Request();req.command=req.SHUTDOWN
 result['stack_lifecycle_shutdown']=wait(c.call_async(req),30).success
def transition(name,ident):
 c=n.create_client(ChangeState,name+'/change_state');assert c.wait_for_service(timeout_sec=10)
 req=ChangeState.Request();req.transition.id=ident
 assert wait(c.call_async(req)).success
p=None;cm=None
try:
 command=['ros2','launch','dog_nav_bringup','grid_stack.launch.py','map_meta:='+str(FIX/'map_meta.yaml'),'robot_params_file:='+str(robot),'start_base_bridge:=false','with_agent:=false','cmd_vel_topic:=/grid_nav/cmd_vel']
 result['stack_command']=command
 p=subprocess.Popen(command,stdout=(OUT/'stack.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 client=ActionClient(n,NavigateToPose,'navigate_to_pose');assert client.wait_for_server(timeout_sec=60)
 time.sleep(10)
 result['nodes']=n.get_node_names();assert 'lite3_base_bridge' not in result['nodes']
 result['cmd_vel_publishers']=[e.node_name for e in n.get_publishers_info_by_topic('/grid_nav/cmd_vel')]
 assert result['cmd_vel_publishers']==['collision_monitor'],result['cmd_vel_publishers']
 goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg();goal.pose.pose.position.y=2.;goal.pose.pose.orientation.w=1.
 handle=wait(client.send_goal_async(goal));assert handle.accepted
 outcome=wait(handle.get_result_async(),150)
 result['navigation_status']=outcome.status;result['endpoint']=[x,y,yaw]
 result['peak_velocity']=[max(abs(s[i]) for s in samples) for i in [1,2,3]]
 assert outcome.status==4,result
 assert result['peak_velocity'][1]>.1,result
 assert abs(x)<.4 and abs(y-2)<.3 and abs(yaw)<.3,result
 shutdown_stack();result['stack_exit']=stop(p);p=None
 integrate=False;velocity=[0.,0.,0.];raw_timer.cancel()
 # Retain production CM geometry/settings; only isolate input/output topics.
 cfg=ROOT/'navigation_agent/src/dog_nav_bringup/config'
 merged={}
 for path in [cfg/'nav2_params.yaml',robot,cfg/'lidar_obstacles.yaml']:
  merged.update(yaml.safe_load(path.read_text()).get('collision_monitor',{}).get('ros__parameters',{}))
 merged.update(cmd_vel_in_topic='/omni_test/input',cmd_vel_out_topic='/omni_test/output')
 merged['classified_obstacles']['topic']='/omni_test/obstacles'
 params=OUT/'collision_monitor_test.yaml';params.write_text(yaml.safe_dump(dict(collision_monitor_omni_test=dict(ros__parameters=merged))))
 cm=subprocess.Popen(['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','-r','__node:=collision_monitor_omni_test','--params-file',str(params)],stdout=(OUT/'collision_monitor.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 inp=n.create_publisher(Twist,'/omni_test/input',10);obs=n.create_publisher(PointCloud2,'/omni_test/obstacles',10)
 foot=n.create_publisher(PolygonStamped,'/local_costmap/published_footprint',10)
 output=[];n.create_subscription(Twist,'/omni_test/output',lambda m:output.append([time.monotonic(),m.linear.y]),10)
 transition('/collision_monitor_omni_test',Transition.TRANSITION_CONFIGURE)
 transition('/collision_monitor_omni_test',Transition.TRANSITION_ACTIVATE)
 def phase(name,points,duration=2.,publish=True):
  start=time.monotonic();end=start+duration
  while time.monotonic()<end:
   stamp=n.get_clock().now().to_msg()
   polygon=PolygonStamped();polygon.header=Header(stamp=stamp,frame_id='base_link');polygon.polygon.points=[Point32(x=a,y=b,z=0.) for a,b in [( .41,.27),(.41,-.27),(-.41,-.27),(-.41,.27)]];foot.publish(polygon)
   if publish:obs.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),points))
   cmd=Twist();cmd.linear.y=.4;inp.publish(cmd);time.sleep(.05)
  values=[v for t,v in output if t>start+duration-.7]
  assert values, name+' no output'
  record=dict(phase=name,min_vy=min(values),max_vy=max(values),samples=len(values));result.setdefault('collision_phases',[]).append(record)
  return record
 clear=phase('clear',[]);assert clear['max_vy']>.35,clear
 # Inside lateral swept footprint, outside FrontStop x=[.41,.65].
 side=[(-.10+i*.04,.29+j*.01,.5) for i in range(6) for j in range(3)]
 blocked=phase('side_obstacle',side);assert blocked['max_vy']<=.025,blocked
 removed=phase('removed',[]);assert removed['max_vy']>.35,removed
 stale=phase('source_timeout',[],3.5,False);assert abs(stale['max_vy'])<1e-6,stale
 transition('/collision_monitor_omni_test',Transition.TRANSITION_DEACTIVATE)
 transition('/collision_monitor_omni_test',Transition.TRANSITION_CLEANUP)
 transition('/collision_monitor_omni_test',Transition.TRANSITION_UNCONFIGURED_SHUTDOWN)
 result['cm_lifecycle_shutdown']=True;result['cm_exit']=stop(cm);cm=None
 result['passed']=True
except Exception as e:
 result.update(passed=False,error=repr(e))
finally:
 if p:
  try:shutdown_stack()
  except Exception as e:result['shutdown_error']=repr(e)
  result['stack_exit']=stop(p)
 if cm:result['cm_exit']=stop(cm)
 (OUT/'velocity_samples.json').write_text(json.dumps(samples))
 ex.shutdown();thread.join();n.destroy_node();rclpy.shutdown()
 (OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
assert result['passed'],result.get('error')
