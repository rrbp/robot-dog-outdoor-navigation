import os,time,json,subprocess,signal,hashlib,threading,yaml
from pathlib import Path
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray
from dog_nav_interfaces.msg import LocalizationStatus
from dog_nav_agent.backend_ros import RosBackend
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,Imu,Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data
def finalize(r,out):
 log=(out/'session.log').read_text()
 r['agent_tool_log']=[line for line in log.splitlines() if 'user=' in line and 'tools=' in line]
 r['native_startup_succeeded']='Nav2 startup succeeded after native localization became available' in log
 required=['/sensors/imu/data','/sensors/lidar/points','/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw','/camera/color/camera_info','/lio/odom','/rtabmap/localization_pose','/localization/pose']
 r['checks']={
  'real_inputs_and_poses':all(r.get('topic_counts',{}).get(t,0)>0 for t in required),
  'native_tf':all(r.get('tf',{}).get(t,0)>0 for t in ['map->odom','odom->base_link']),
  'all_seven_active':len(r.get('lifecycle',{}))==7 and all(v=='active' for v in r['lifecycle'].values()) and len(r.get('readiness_states',{}))==7 and all(v=='active' for v in r['readiness_states'].values()),
  'real_query_tools':any("tools=['get_robot_state']" in line for line in r['agent_tool_log']) and any("tools=['find_place', 'get_place_info']" in line for line in r['agent_tool_log']),
  'two_replies':len(r.get('replies',[]))==2 and all(x.get('text') for x in r['replies']) and not r.get('query_timeouts'),
  'no_commands_or_goals':r.get('nonzero_commands')==0 and not r.get('goal_statuses') and r.get('cmd_vel_publishers')==0,
  'no_bridge':not any('base_bridge' in name for name in r.get('nodes',[])),
  'one_map_publisher':r.get('map_publishers')==1,
  'database_unchanged':r.get('db_unchanged') is True,
  'clean_parent_shutdown':r.get('returncodes')==[0,0] and len(r.get('manager_shutdown',{}))==2 and all(r['manager_shutdown'].values()) and not r.get('cleanup_timeout'),
  'native_startup':r['native_startup_succeeded'],
  'no_exception':not r.get('error')}
 r['passed']=all(r['checks'].values())
 r['topic_counts_note']='Probe received message counts during startup/query window; not full bag totals or publisher throughput measurement.'

R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/software_session_flow';O.mkdir(parents=True,exist_ok=True);meta=R/'maps/lite3_480s_b/map_meta.yaml';db=meta.parent/yaml.safe_load(meta.read_text())['source_database']
def protect():
 st=db.stat();h=hashlib.sha256()
 with db.open('rb') as f:
  for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
 return dict(size=st.st_size,mtime_ns=st.st_mtime_ns,sha256=h.hexdigest())
r={'before':protect(),'replies':[],'localization':[],'tf':{},'nonzero_commands':0,'goal_statuses':[],'scope':'Recorded real five sensor inputs, real LIO/RTAB/Agent/LLM only; no fake pose/status/TF/base; no physical bridges'}
rclpy.init();n=rclpy.create_node('software_session_probe');group=ReentrantCallbackGroup();backend=RosBackend(n,callback_group=group);pub=n.create_publisher(String,'/agent/user_text',10)
def command(m):
 if abs(m.linear.x)+abs(m.angular.z)>1e-8:r['nonzero_commands']+=1
def tfcb(m):
 for t in m.transforms:
  k=t.header.frame_id+'->'+t.child_frame_id;r['tf'][k]=r['tf'].get(k,0)+1
r['topic_counts']={}
def count_topic(topic,m):r['topic_counts'][topic]=r['topic_counts'].get(topic,0)+1
for topic,typ in [('/localization/pose',PoseWithCovarianceStamped),('/rtabmap/localization_pose',PoseWithCovarianceStamped),('/lio/odom',Odometry),('/sensors/lidar/points',PointCloud2),('/sensors/imu/data',Imu),('/camera/color/image_raw',Image),('/camera/aligned_depth_to_color/image_raw',Image),('/camera/color/camera_info',CameraInfo)]:n.create_subscription(typ,topic,lambda m,tp=topic:count_topic(tp,m),qos_profile_sensor_data)
n.create_subscription(String,'/agent/reply',lambda m:r['replies'].append(dict(wall=time.time(),text=m.data)),10);n.create_subscription(LocalizationStatus,'/localization/status',lambda m:r['localization'].append(m.state),10);n.create_subscription(Twist,'/grid_nav/cmd_vel',command,10);n.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',lambda m:r['goal_statuses'].extend(x.status for x in m.status_list),10);n.create_subscription(TFMessage,'/tf',tfcb,10)
managers={name:n.create_client(ManageLifecycleNodes,'/'+name+'/manage_nodes',callback_group=group) for name in ['lifecycle_manager_navigation','map_lifecycle_manager']};states={name:n.create_client(GetState,'/'+name+'/get_state',callback_group=group) for name in ['map_server','planner_server','smoother_server','controller_server','bt_navigator','collision_monitor','velocity_smoother']}
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n);th=threading.Thread(target=ex.spin);th.start();procs=[]
def wait(f,s):
 end=time.monotonic()+s
 while not f.done() and time.monotonic()<end:time.sleep(.1)
 return f.result() if f.done() else None
try:
 procs.append(subprocess.Popen(['ros2','launch','outdoor_navigation','navigation_session.launch.py','map_meta:='+str(meta),'start_sensors:=false','use_sim_time:=true','with_agent:=true','start_base_bridge:=false'],stdout=open(O/'session.log','w'),stderr=subprocess.STDOUT,start_new_session=True));time.sleep(10)
 topics=['/sensors/lidar/points','/sensors/imu/data','/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw','/camera/color/camera_info'];procs.append(subprocess.Popen(['ros2','bag','play',str(R/'tests/output/lite3_480s_input/bag'),'--rate','0.5','--clock','--playback-duration','90','--topics']+topics,stdout=open(O/'bag.log','w'),stderr=subprocess.STDOUT,start_new_session=True))
 deadline=time.monotonic()+90
 while time.monotonic()<deadline and ('OK' not in r['localization'][-3:]):time.sleep(.5)
 r['robot_state']=backend.call('get_robot_state',{})
 while time.monotonic()<deadline and (r['robot_state'].get('localization_state')!='OK' or 'pose' not in r['robot_state']):
  time.sleep(.3);r['robot_state']=backend.call('get_robot_state',{})
 r['readiness_states']={}
 while time.monotonic()<deadline:
  for name,c in states.items():
   if c.wait_for_service(timeout_sec=.2):
    response=wait(c.call_async(GetState.Request()),2);r['readiness_states'][name]=response.current_state.label if response else 'timeout'
  if len(r['readiness_states'])==7 and all(x=='active' for x in r['readiness_states'].values()):break
  time.sleep(.5)
 assert len(r['readiness_states'])==7 and all(x=='active' for x in r['readiness_states'].values()),r['readiness_states']
 for text in ['我们现在在哪里','只查询校门的地点信息，不要开始导航']:
  count=len(r['replies']);pub.publish(String(data=text));end=time.monotonic()+40
  while len(r['replies'])==count and time.monotonic()<end:time.sleep(.2)
  if len(r['replies'])==count:r.setdefault('query_timeouts',[]).append(text)
 r['lifecycle']={}
 for name,c in states.items():
  if c.wait_for_service(timeout_sec=1):
   q=wait(c.call_async(GetState.Request()),3);r['lifecycle'][name]=q.current_state.label if q else 'timeout'
 r['nodes']=n.get_node_names();r['map_publishers']=n.count_publishers('/map');r['cmd_vel_publishers']=n.count_publishers('/cmd_vel');assert r['nonzero_commands']==0;assert not r['goal_statuses'];assert r['cmd_vel_publishers']==0
except Exception as e:r['error']=repr(e)
finally:
 r['manager_shutdown']={}
 for name,c in managers.items():
  if c.wait_for_service(timeout_sec=.5):
   req=ManageLifecycleNodes.Request();req.command=4;response=wait(c.call_async(req),10);r['manager_shutdown'][name]=response.success if response else False
 for p in reversed(procs):
  if p.poll() is None:p.send_signal(signal.SIGINT)
  try:p.wait(timeout=12)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();r['cleanup_timeout']=True
 r['returncodes']=[p.returncode for p in procs];ex.shutdown();th.join();n.destroy_node();rclpy.shutdown();r['after']=protect();r['db_unchanged']=r['before']==r['after'];finalize(r,O);(O/'result.json').write_text(json.dumps(r,ensure_ascii=False,indent=2));print(json.dumps(r,ensure_ascii=False))
