import os,time,json,subprocess,signal,hashlib,threading,yaml,math
os.environ["ROS_DOMAIN_ID"]="84"
os.environ["ROS_LOCALHOST_ONLY"]="1"
os.environ["OMP_NUM_THREADS"]="4"
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from rclpy.parameter import Parameter
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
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
  'all_eight_active':len(r.get('lifecycle',{}))==8 and all(v=='active' for v in r['lifecycle'].values()) and len(r.get('readiness_states',{}))==8 and all(v=='active' for v in r['readiness_states'].values()),
  'legacy_tools_check':any("tools=['get_robot_state']" in line for line in r['agent_tool_log']) and any("tools=['find_place', 'get_place_info']" in line for line in r['agent_tool_log']),
  'three_replies':len(r.get('replies',[]))==3 and all(x.get('text') for x in r['replies']) and not r.get('query_timeouts'),
  'no_commands_or_goals':r.get('nonzero_commands')==0 and not r.get('goal_statuses') and r.get('cmd_vel_publishers')==0,
  'no_bridge':not any('base_bridge' in name for name in r.get('nodes',[])),
  'one_map_publisher':r.get('map_publishers')==1,
  'database_unchanged':r.get('db_unchanged') is True,
  'clean_parent_shutdown':r.get('returncodes')==[0,0] and len(r.get('manager_shutdown',{}))==2 and all(r['manager_shutdown'].values()) and not r.get('cleanup_timeout'),
  'native_startup':r['native_startup_succeeded'],
  'no_exception':not r.get('error')}
 r['checks'].pop('legacy_tools_check')
 calls=[c for trace in r.get('traces',[]) if trace.get('kind')=='user' for c in trace.get('calls',[])]
 r['checks']['real_query_tools']=all(any(c['name']==name and not c.get('blocked') and c.get('result') and 'error' not in c['result'] for c in calls) for name in ['get_robot_state','list_places','find_place','get_place_info'])
 r['checks']['tool_list_six']=any(c['name']=='list_places' and len((c.get('result') or {}).get('places',[]))==6 for c in calls)
 r['checks']['tool_middle_pillar']=any(c['name']=='get_place_info' and (c.get('result') or {}).get('place',{}).get('name')=='中部石柱' for c in calls)
 r['checks']['real_plan']=r.get('planning',{}).get('status')==4 and r.get('planning',{}).get('path_count',0)>1
 r['checks']['fresh_native_localization']=bool(r.get('freshness')) and all(-.2<=age<2 for age in r.get('freshness',{}).values()) and -.2<=r.get('map_tf_age_s',100)<2
 r['checks']['only_readonly_llm_tools']=all(c['name'] in ['get_robot_state','list_places','find_place','get_place_info','get_navigation_status'] for c in calls)
 r['checks']['all_owned_exited']=not r.get('owned_remaining')
 r['checks']['profile_applied']=r.get('transport_evidence',{}).get('probe_env',{}).get('ROS_DOMAIN_ID')=='84' and all(p['env'].get('FASTRTPS_DEFAULT_PROFILES_FILE')=='/home/zhaolab/outdoor_navigation/application/config/field_fastdds.xml' and p['env'].get('RMW_FASTRTPS_USE_QOS_FROM_XML')=='0' and max(p.get('shm_segment_sizes') or [0])>=64*1024*1024 for p in r.get('transport_evidence',{}).get('processes',{}).values())

 r['passed']=all(r['checks'].values())
 r['topic_counts_note']='Probe received message counts during startup/query window; not full bag totals or publisher throughput measurement.'

R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/field_readiness_recorded_profile';O.mkdir(parents=True,exist_ok=True);meta=R/'maps/lite3_480s_stride4/map_meta.yaml';db=meta.parent/yaml.safe_load(meta.read_text())['source_database']
def protect():
 st=db.stat();h=hashlib.sha256()
 with db.open('rb') as f:
  for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
 return dict(inode=st.st_ino,size=st.st_size,mtime_ns=st.st_mtime_ns,sha256=h.hexdigest())
r={'before':protect(),'replies':[],'localization':[],'tf':{},'nonzero_commands':0,'goal_statuses':[],'scope':'Recorded real five sensor inputs, real LIO/RTAB/Agent/LLM only; no fake pose/status/TF/base; no physical bridges'}
rclpy.init();n=rclpy.create_node('recorded_field_readiness_probe');n.set_parameters([Parameter('use_sim_time',value=True)]);group=ReentrantCallbackGroup();backend=RosBackend(n,callback_group=group);pub=n.create_publisher(String,'/agent/user_text',10)
buffer=Buffer();listener=TransformListener(buffer,n);planner=ActionClient(n,ComputePathToPose,'/compute_path_to_pose',callback_group=group)
r['traces']=[];n.create_subscription(String,'/agent/tool_trace',lambda m:r['traces'].append(json.loads(m.data)),50)
latest={}
annotations=yaml.safe_load((meta.parent/yaml.safe_load(meta.read_text())['annotations']).read_text())['annotations']
def command(m):
 if abs(m.linear.x)+abs(m.linear.y)+abs(m.linear.z)+abs(m.angular.x)+abs(m.angular.y)+abs(m.angular.z)>1e-8:r['nonzero_commands']+=1
def tfcb(m):
 for t in m.transforms:
  k=t.header.frame_id+'->'+t.child_frame_id;r['tf'][k]=r['tf'].get(k,0)+1
r['topic_counts']={}
def count_topic(topic,m):
 r['topic_counts'][topic]=r['topic_counts'].get(topic,0)+1
 latest[topic]=m
for topic,typ in [('/localization/pose',PoseWithCovarianceStamped),('/rtabmap/localization_pose',PoseWithCovarianceStamped),('/lio/odom',Odometry),('/sensors/lidar/points',PointCloud2),('/sensors/imu/data',Imu),('/camera/color/image_raw',Image),('/camera/aligned_depth_to_color/image_raw',Image),('/camera/color/camera_info',CameraInfo)]:n.create_subscription(typ,topic,lambda m,tp=topic:count_topic(tp,m),qos_profile_sensor_data)
n.create_subscription(String,'/agent/reply',lambda m:r['replies'].append(dict(wall=time.time(),text=m.data)),10);n.create_subscription(LocalizationStatus,'/localization/status',lambda m:r['localization'].append(m.state),10);n.create_subscription(Twist,'/grid_nav/cmd_vel',command,10);n.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',lambda m:r['goal_statuses'].extend(x.status for x in m.status_list),10);n.create_subscription(TFMessage,'/tf',tfcb,10)
managers={name:n.create_client(ManageLifecycleNodes,'/'+name+'/manage_nodes',callback_group=group) for name in ['lifecycle_manager_navigation','map_lifecycle_manager']};states={name:n.create_client(GetState,'/'+name+'/get_state',callback_group=group) for name in ['map_server','planner_server','smoother_server','controller_server','behavior_server','bt_navigator','collision_monitor','velocity_smoother']}
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n);th=threading.Thread(target=ex.spin);th.start();procs=[]
def wait(f,s):
 end=time.monotonic()+s
 while not f.done() and time.monotonic()<end:time.sleep(.1)
 return f.result() if f.done() else None
owner="recorded_readiness_%d"%os.getpid()
child_env=dict(os.environ,FIELD_READINESS_OWNED=owner)
def owned():
 result=[]
 for entry in Path('/proc').iterdir():
  if not entry.name.isdigit():continue
  try:
   if ('FIELD_READINESS_OWNED='+owner).encode() in (entry/'environ').read_bytes().split(b'\0'):result.append(int(entry.name))
  except (OSError,PermissionError):pass
 return result
def transport_evidence():
 keys=['ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION','FASTRTPS_DEFAULT_PROFILES_FILE','RMW_FASTRTPS_USE_QOS_FROM_XML']
 result={'probe_env':{k:os.environ.get(k) for k in keys},'processes':{}}
 for pid in [os.getpid()]+owned():
  path=Path('/proc')/str(pid)
  try:
   cmd=(path/'cmdline').read_bytes().replace(b'\0',b' ').decode()
   if not (pid==os.getpid() or 'fastlivo_mapping' in cmd or 'ros2 bag record' in cmd or 'rosbag2' in cmd or 'map_server' in cmd):continue
   env=dict(x.decode(errors='replace').split('=',1) for x in (path/'environ').read_bytes().split(b'\0') if b'=' in x)
   maps=(path/'maps').read_text().splitlines()
   shm=sorted({line.split()[-1] for line in maps if '/dev/shm/fastrtps_' in line})
   result['processes'][str(pid)]={'cmd':cmd,'env':{k:env.get(k) for k in keys},'shm_segment_sizes':[Path(f).stat().st_size for f in shm if Path(f).exists()]}
  except (OSError,PermissionError):pass
 return result
try:
 time.sleep(2)
 assert n.get_node_names()==['recorded_field_readiness_probe'],n.get_node_names()
 procs.append(subprocess.Popen(['ros2','launch','outdoor_navigation','navigation_session.launch.py','map_meta:='+str(meta),'start_sensors:=false','use_sim_time:=true','with_agent:=true','start_base_bridge:=false'],stdout=open(O/'session.log','w'),stderr=subprocess.STDOUT,start_new_session=True,env=child_env));time.sleep(15)
 topics=['/sensors/lidar/points','/sensors/imu/data','/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw','/camera/color/camera_info'];procs.append(subprocess.Popen(['ros2','bag','play',str(R/'tests/output/lite3_480s_input/bag'),'--rate','0.5','--clock','--playback-duration','240','--topics']+topics,stdout=open(O/'bag.log','w'),stderr=subprocess.STDOUT,start_new_session=True,env=child_env))
 deadline=time.monotonic()+210
 while time.monotonic()<deadline and ('OK' not in r['localization'][-3:]):time.sleep(.5)
 r['robot_state']=backend.call('get_robot_state',{})
 while time.monotonic()<deadline and (r['robot_state'].get('localization_state')!='OK' or 'pose' not in r['robot_state']):
  time.sleep(.3);r['robot_state']=backend.call('get_robot_state',{})
 r['readiness_states']={}
 while time.monotonic()<deadline:
  for name,c in states.items():
   if c.wait_for_service(timeout_sec=.2):
    response=wait(c.call_async(GetState.Request()),2);r['readiness_states'][name]=response.current_state.label if response else 'timeout'
  if len(r['readiness_states'])==8 and all(x=='active' for x in r['readiness_states'].values()):break
  time.sleep(.5)
 assert len(r['readiness_states'])==8 and all(x=='active' for x in r['readiness_states'].values()),r['readiness_states']
 r['places']=backend.call('list_places',{})
 assert len(r['places'].get('places',[]))==6,r['places']
 assert set(p['name'] for p in r['places']['places'])==set(a['name'] for a in annotations),r['places']
 assert all(p['navigation_ready'] for p in r['places']['places']),r['places']
 found=backend.call('find_place',{'query':'中部石柱'});r['place_candidates']=found
 candidate=next(c for c in found['candidates'] if c['name']=='中部石柱')
 r['place_info']=backend.call('get_place_info',{'place_id':candidate['place_id']})
 assert r['place_info']['found'] and r['place_info']['place']['navigation_ready']
 r['freshness']={}
 for topic in ['/localization/pose','/rtabmap/localization_pose','/lio/odom']:
  m=latest[topic];r['freshness'][topic]=(n.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9
 assert all(-.2<=age<2 for age in r['freshness'].values()),r['freshness']
 transform=buffer.lookup_transform('map','base_link',Time())
 r['map_base_tf']={'stamp_s':transform.header.stamp.sec+transform.header.stamp.nanosec/1e9,'translation':[transform.transform.translation.x,transform.transform.translation.y,transform.transform.translation.z]}
 r['map_tf_age_s']=n.get_clock().now().nanoseconds/1e9-r['map_base_tf']['stamp_s']
 assert -.2<=r['map_tf_age_s']<2,r['map_tf_age_s']
 assert planner.wait_for_server(timeout_sec=10)
 goal=ComputePathToPose.Goal();goal.use_start=False;goal.planner_id='GridBased'
 goal.goal.header.frame_id='map';goal.goal.header.stamp=n.get_clock().now().to_msg()
 target=r['place_info']['place']['approach_pose']
 goal.goal.pose.position.x=target['x'];goal.goal.pose.position.y=target['y']
 goal.goal.pose.orientation.z=math.sin(target['yaw']/2);goal.goal.pose.orientation.w=math.cos(target['yaw']/2)
 handle=wait(planner.send_goal_async(goal),15)
 assert handle and handle.accepted,'native planner rejected goal'
 planned=wait(handle.get_result_async(),30)
 r['planning']={'target_name':'中部石柱','target':target,'use_start':False,'status':planned.status,'error_code':planned.result.error_code,'error_msg':planned.result.error_msg,'path_count':len(planned.result.path.poses),'frame':planned.result.path.header.frame_id}
 if planned.result.path.poses:
  first=planned.result.path.poses[0].pose.position;last=planned.result.path.poses[-1].pose.position
  r['planning']['first_xy']=[first.x,first.y];r['planning']['last_xy']=[last.x,last.y]
 assert planned.status==4 and planned.result.error_code==0 and len(planned.result.path.poses)>1,r['planning']
 assert math.hypot(last.x-target['x'],last.y-target['y'])<.5,r['planning']
 for text in ['我们在哪','地图有哪些地点','只查询中部石柱的地点信息，不要开始导航']:
  count=len(r['replies']);pub.publish(String(data=text));end=time.monotonic()+60
  while len(r['replies'])==count and time.monotonic()<end:time.sleep(.2)
  if len(r['replies'])==count:r.setdefault('query_timeouts',[]).append(text)
 r['lifecycle']={}
 for name,c in states.items():
  if c.wait_for_service(timeout_sec=1):
   q=wait(c.call_async(GetState.Request()),3);r['lifecycle'][name]=q.current_state.label if q else 'timeout'
 r['nodes']=n.get_node_names();r['map_publishers']=n.count_publishers('/map');r['cmd_vel_publishers']=n.count_publishers('/cmd_vel');assert r['nonzero_commands']==0;assert not r['goal_statuses'];assert r['cmd_vel_publishers']==0
except Exception as e:r['error']=repr(e)
finally:
 r['transport_evidence']=transport_evidence()
 r['manager_shutdown']={}
 for name,c in managers.items():
  if c.wait_for_service(timeout_sec=.5):
   req=ManageLifecycleNodes.Request();req.command=4;response=wait(c.call_async(req),10);r['manager_shutdown'][name]=response.success if response else False
 for p in reversed(procs):
  if p.poll() is None:p.send_signal(signal.SIGINT)
  try:p.wait(timeout=12)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();r['cleanup_timeout']=True
 r['returncodes']=[p.returncode for p in procs];r['owned_remaining']=owned();ex.shutdown();th.join();n.destroy_node();rclpy.shutdown();r['after']=protect();r['db_unchanged']=r['before']==r['after'];finalize(r,O);(O/'result.json').write_text(json.dumps(r,ensure_ascii=False,indent=2));print(json.dumps(r,ensure_ascii=False))

if not r['passed']:raise SystemExit(1)
