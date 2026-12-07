
import json,os,time,threading,subprocess,signal
from pathlib import Path
import numpy as np,yaml
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from lifecycle_msgs.srv import ChangeState
from geometry_msgs.msg import Twist,PolygonStamped,Point32,TransformStamped
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import TransformBroadcaster
assert os.environ['ROS_DOMAIN_ID']=='118' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path.cwd();out=root/os.environ.get('COLLISION_AUDIT_DIR','runs/field_navigation_fix/collision_directions');out.mkdir(exist_ok=True)
sources={'first_stop':np.load(root/'runs/south_gate_audit/first.npz')['cloud_73'],'second_stop':np.load(root/'runs/south_gate_audit/second.npz')['cloud_52']}
# Dense synthetic obstruction under the footprint verifies actual collision still stops.
sources['inside_footprint']=np.array([[x,y,.1] for x in [.15,.2,.25] for y in [-.05,0,.05]])
directions={'forward':[.3,0,0],'right':[0,-.3,0],'reverse':[-.1,0,0],'turn_ccw':[0,0,.3]}
results={}
def wait(f,t=20):
 end=time.monotonic()+t
 while not f.done() and time.monotonic()<end:time.sleep(.01)
 if not f.done():raise TimeoutError()
 return f.result()
for variant in ['original','trajectory']:
 ctx=Context();ctx.init();n=rclpy.create_node('collision_direction_audit',context=ctx);ex=SingleThreadedExecutor(context=ctx);ex.add_node(n)
 br=TransformBroadcaster(n);pub=n.create_publisher(Twist,'/diagnostic/cm_in',10);cloud=n.create_publisher(PointCloud2,'/navigation/obstacles',10);fp=n.create_publisher(PolygonStamped,'/local_costmap/published_footprint',10)
 state={'cloud':sources['first_stop'],'command':[0,0,0],'outputs':[]}
 def output(m):state['outputs'].append([time.monotonic(),m.linear.x,m.linear.y,m.angular.z])
 n.create_subscription(Twist,'/diagnostic/cm_out',output,10)
 def tick():
  stamp=n.get_clock().now().to_msg()
  t=TransformStamped(header=Header(stamp=stamp,frame_id='odom'),child_frame_id='base_link');t.transform.rotation.w=1.;br.sendTransform(t)
  poly=PolygonStamped(header=Header(stamp=stamp,frame_id='base_link'));poly.polygon.points=[Point32(x=x,y=y,z=0.) for x,y in [(.41,.27),(.41,-.27),(-.41,-.27),(-.41,.27)]];fp.publish(poly)
  cloud.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),state['cloud']))
  cmd=Twist();cmd.linear.x,cmd.linear.y,cmd.angular.z=map(float,state['command']);pub.publish(cmd)
 n.create_timer(.05,tick);worker=threading.Thread(target=ex.spin);worker.start()
 base=root/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml'
 robot=root/'runs/field_navigation_fix/clear/nav2_lite3_field.yaml'
 lidar=root/('runs/field_navigation_fix/before/navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml' if variant=='original' else 'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml')
 if variant=='trajectory' and os.environ.get('FIELD_LIDAR_PARAMS'):lidar=root/os.environ['FIELD_LIDAR_PARAMS']
 log=(out/(variant+'.log')).open('w')
 proc=subprocess.Popen(['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','--params-file',str(base),'--params-file',str(robot),'--params-file',str(lidar),'-p','cmd_vel_in_topic:=/diagnostic/cm_in','-p','cmd_vel_out_topic:=/diagnostic/cm_out','-p','stop_pub_timeout:=60.0'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  cl=n.create_client(ChangeState,'/collision_monitor/change_state');assert cl.wait_for_service(timeout_sec=30)
  for transition in [1,3]:
   req=ChangeState.Request();req.transition.id=transition;assert wait(cl.call_async(req)).success
  time.sleep(.4)
  for scene,pts in sources.items():
   state['cloud']=pts;results.setdefault(scene,{})[variant]={}
   for name,v in directions.items():
    state['command']=v;begin=time.monotonic();time.sleep(1.)
    a=np.array([r[1:] for r in state['outputs'] if r[0]>begin+.5])
    result={'requested':v,'samples':len(a),'median_output':np.median(a,axis=0).tolist() if len(a) else None}
    results[scene][variant][name]=result;print(scene,variant,name,result,flush=True)
 finally:
  state['command']=[0.,0.,0.]
  proc.send_signal(signal.SIGINT)
  try:proc.wait(timeout=10)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=10)
  log.close();ex.shutdown();worker.join(5);n.destroy_node();ctx.shutdown()
(out/'results.json').write_text(json.dumps(results,indent=2))

# Diagnostic publication timeout is extended solely to observe every zero output.
for scene in sources:
 for variant in ['original','trajectory']:
  for direction in directions:
   assert results[scene][variant][direction]['samples'] >= 5, (scene,variant,direction)
for scene in ['first_stop','second_stop']:
 assert np.allclose(results[scene]['original']['right']['median_output'],0)
 assert np.allclose(results[scene]['trajectory']['right']['median_output'],directions['right'])
 assert 0 < results[scene]['trajectory']['forward']['median_output'][0] < directions['forward'][0]
for variant in ['original','trajectory']:
 for direction in directions:
  assert np.allclose(results['inside_footprint'][variant][direction]['median_output'],0)
print('PASS: recorded obstacles permit moving away; predicted collision slows; footprint obstruction stops.')
