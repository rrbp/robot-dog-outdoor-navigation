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
from dog_nav_interfaces.msg import BaseState,LocalizationStatus
from dog_nav_agent.backend_ros import RosBackend
from rclpy.executors import MultiThreadedExecutor
import threading,yaml
ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'tests/output/grid_navigation'; OUT.mkdir(parents=True,exist_ok=True)
rclpy.init(); n=Node('synthetic_point_goal'); tf=TransformBroadcaster(n)
odom=n.create_publisher(Odometry,'/odom',10); cloud=n.create_publisher(__import__('sensor_msgs.msg',fromlist=['PointCloud2']).PointCloud2,'/sensors/lidar/points',10)
base=n.create_publisher(BaseState,'/grid_nav/base_state',10);loc=n.create_publisher(LocalizationStatus,'/localization/status',10)
x=y=yaw=0.; v=w=0.; peak=[0.,0.]; last=time.monotonic()
classified_ages=[]; tf_tick_gaps=[]
def classified_received(m):
 classified_ages.append((n.get_clock().now().nanoseconds-(m.header.stamp.sec*1000000000+m.header.stamp.nanosec))/1e9)
n.create_subscription(__import__('sensor_msgs.msg',fromlist=['PointCloud2']).PointCloud2,'/navigation/obstacles',classified_received,10)
def cmd(m):
 global v,w
 if hasattr(m,'twist'): m=m.twist
 v=m.linear.x; w=m.angular.z
 peak[0]=max(peak[0],abs(v));peak[1]=max(peak[1],abs(w))
n.create_subscription(Twist,'/grid_nav/cmd_vel',cmd,10)
def tick():
 global x,y,yaw,last
 now=time.monotonic();tf_tick_gaps.append(now-last);dt=min(now-last,.1);last=now
 x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw+=w*dt
 stamp=n.get_clock().now().to_msg()
 t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_link';t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);tf.sendTransform(t)
 t0=TransformStamped();t0.header.stamp=stamp;t0.header.frame_id='map';t0.child_frame_id='odom';t0.transform.rotation.w=1.;tf.sendTransform(t0)
 base.publish(BaseState(stamp=stamp,connected=True,armed=True,ready=True,battery_pct=80.));loc.publish(LocalizationStatus(state='OK'))
 o=Odometry();o.header=t.header;o.child_frame_id='base_link';o.pose.pose.position.x=x;o.pose.pose.position.y=y;o.pose.pose.orientation=t.transform.rotation;o.twist.twist.linear.x=v;o.twist.twist.angular.z=w;odom.publish(o)
n.create_timer(.05,tick)
# Precompute geometry once; stamp each independent 10 Hz sensor publication.
# TF, odometry and readiness remain on the 20 Hz timer above.
ring_header=Header();ring_header.frame_id='base_link'
ring_cloud=create_cloud_xyz32(ring_header,[(7*math.cos(i*math.tau/7200),7*math.sin(i*math.tau/7200),.5) for i in range(7200)])
def publish_cloud():
 ring_cloud.header.stamp=n.get_clock().now().to_msg()
 cloud.publish(ring_cloud)
n.create_timer(.1,publish_cloud)


FIX=ROOT/'tests/grid_navigation/fixture';FIX.mkdir(parents=True,exist_ok=True)
(FIX/'map.pgm').write_bytes(b'P5\n200 200\n255\n'+bytes(0 if i<200 or i>=39800 or i%200 in (0,199) else 254 for i in range(40000)))
(FIX/'grid.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=.1,origin=[-10.,-10.,0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
(FIX/'map_meta.yaml').write_text(yaml.safe_dump(dict(map_version='synthetic-grid-test',frame='map',frame_id='map',units='m',nav_grid='grid.yaml',annotations='annotations.yaml')))
(FIX/'annotations.yaml').write_text(yaml.safe_dump(dict(map_version='synthetic-grid-test',annotations=[dict(name='target',type='point',vertices=[[2.,0.,0.]],approach_pose=dict(x=2.,y=0.,yaw=0.)),dict(name='return',type='point',vertices=[[-2.,0.,0.]],approach_pose=dict(x=-2.,y=0.,yaw=0.)),dict(name='unready',type='polygon',vertices=[[0.,2.,0.],[1.,2.,0.],[1.,3.,0.],[0.,3.,0.]]) ])))
log=open(OUT/'stack.log','w');p=None;result={'scope':'Synthetic localhost domain98 only; no hardware bridge or physical movement','calls':[]}
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.callback_groups import ReentrantCallbackGroup
cleanup=n.create_client(ManageLifecycleNodes,'/lifecycle_manager_navigation/manage_nodes',callback_group=ReentrantCallbackGroup())
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n);thread=threading.Thread(target=ex.spin);thread.start();backend=RosBackend(n)
def call(name,**args):
 r=backend.call(name,args);result['calls'].append(dict(tool=name,args=args,result=r));return r
try:
 p=subprocess.Popen(['ros2','launch','dog_nav_bringup','grid_stack.launch.py','map_meta:='+str(FIX/'map_meta.yaml'),'publish_map:=true','with_agent:=false','start_base_bridge:=false','cmd_vel_topic:=/grid_nav/cmd_vel','base_state_topic:=/grid_nav/base_state','battery_topic:=/grid_nav/battery'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 for _ in range(100):
  if backend.clients['find_place'].wait_for_service(timeout_sec=1.):break
 time.sleep(12)
 result['nodes']=n.get_node_names()
 result['cmd_vel_publishers']=n.count_publishers('/cmd_vel');result['test_cmd_vel_publishers']=n.count_publishers('/grid_nav/cmd_vel')
 assert result['cmd_vel_publishers']==0,result['cmd_vel_publishers']
 assert not any(q in result['nodes'] for q in ['lite3_base_bridge','fastlio_mapping','fast_livo']),result['nodes']
 result['lifecycle']={}
 for name in ['map_server','planner_server','controller_server','smoother_server','bt_navigator','velocity_smoother','collision_monitor']:
  c=n.create_client(GetState,name+'/get_state')
  if c.wait_for_service(timeout_sec=2):
   f=c.call_async(GetState.Request())
   for _ in range(100):
    if f.done():break
    time.sleep(.05)
   result['lifecycle'][name]=f.result().current_state.label if f.done() else 'timeout'
 assert not any('route_server' in q for q in result['nodes']),result['nodes']
 call('find_place',query='unready');call('get_place_info',place_id='unready')
 assert 'TARGET_NOT_READY' in str(call('preview_route',place_id='unready'))
 for name,args in [('find_road',dict(query='road')),('close_road',dict(edge_ids=[1])),('reopen_road',dict(edge_ids=[1]))]:
  assert 'UNSUPPORTED' in str(call(name,**args)).upper()
 call('find_place',query='target');call('get_place_info',place_id='target');preview=call('preview_route',place_id='target');assert 'error' not in preview,preview
 start=call('start_navigation',place_id='target');assert start['accepted'],start
 deadline=time.monotonic()+150
 while time.monotonic()<deadline:
  status=call('get_navigation_status',task_id=start['task_id'])
  if status.get('state') in ['SUCCEEDED','FAILED','CANCELED']:break
  time.sleep(1)
 assert status['state']=='SUCCEEDED',status
 from dog_nav_agent.agent import AgentCore
 class ScriptLLM:
  def __init__(self,steps):self.steps=iter(steps)
  def chat(self,messages,tools):
   step=next(self.steps)
   if step is None:return dict(role='assistant',content='完成。'),0.
   name,args=step
   return dict(role='assistant',content='',tool_calls=[dict(id=str(time.monotonic()),type='function',function=dict(name=name,arguments=json.dumps(args)))]),0.
 llm=ScriptLLM([('start_navigation',dict(place_id='return')),('find_place',dict(query='return')),('preview_route',dict(place_id='return')),('start_navigation',dict(place_id='return')),None,('cancel_navigation',{}),None])
 agent=AgentCore(backend,llm,dict(max_tool_calls_per_turn=10,confirm_distance_m=100))
 result['agent_start']=agent.user_turn('导航到 return')
 assert result['agent_start']['calls'][0]['blocked'],result['agent_start']
 assert result['agent_start']['calls'][-1]['result']['accepted'],result['agent_start']
 time.sleep(1);result['agent_cancel']=agent.user_turn('停下')
 assert result['agent_cancel']['calls'][0]['result']['canceled'],result['agent_cancel']
 call('get_navigation_status');result['passed']=True
except Exception as e:
 result['error']=repr(e);result['passed']=False
finally:
 result['endpoint']=[x,y,yaw];result['peak_velocity']=peak
 def timing_summary(samples):
  ordered=sorted(samples)
  return dict(count=len(ordered),median_s=ordered[len(ordered)//2],p95_s=ordered[min(len(ordered)-1,int(.95*len(ordered)))],max_s=ordered[-1]) if ordered else dict(count=0)
 result['classified_receive_age']=timing_summary(classified_ages)
 result['tf_publication_gap']=timing_summary(tf_tick_gaps)
 if p:
  from nav2_msgs.srv import ManageLifecycleNodes
  ex.wake()
  if cleanup.wait_for_service(timeout_sec=3.):
   request=ManageLifecycleNodes.Request();request.command=ManageLifecycleNodes.Request.SHUTDOWN
   future=cleanup.call_async(request);deadline=time.monotonic()+20
   while not future.done() and time.monotonic()<deadline:time.sleep(.1)
   result['lifecycle_shutdown_success']=future.result().success if future.done() else False
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  result['launch_returncode']=p.returncode
 ex.shutdown();thread.join();n.destroy_node();rclpy.shutdown();(OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))

