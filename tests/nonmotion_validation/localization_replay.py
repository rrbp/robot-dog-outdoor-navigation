import os,json,time,subprocess,signal,hashlib,threading,collections
from pathlib import Path
import yaml,rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2,Imu,Image,CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage
from rtabmap_msgs.msg import Info
from dog_nav_interfaces.msg import LocalizationStatus
base=Path('/home/zhaolab/outdoor_navigation');out=base/'tests/output/nonmotion_validation/localization_replay'
out.mkdir(exist_ok=False)
meta=base/'tests/output/terrain_sampling/grid_coarse/navigation/map_meta.yaml';m=yaml.safe_load(meta.read_text());db=(meta.parent/m['source_database']).resolve()
def protect():
 st=db.stat();h=hashlib.sha256()
 with db.open('rb') as f:
  for b in iter(lambda:f.read(8*1024*1024),b''):h.update(b)
 return {'size':st.st_size,'mtime_ns':st.st_mtime_ns,'sha256':h.hexdigest()}
report={'before':protect(),'scope':'same recording first 30 source seconds at 0.5x; no initialpose; default native localization parameters; domain96 localhost','topics':{},'infos':[],'status':[],'tf':{}}
rclpy.init();n=Node('saved_replay_probe');ex=SingleThreadedExecutor();ex.add_node(n);th=threading.Thread(target=ex.spin);th.start()
def cb(topic,msg):
 d=report['topics'].setdefault(topic,{'count':0,'first_stamp':None,'last_stamp':None,'max_clock_age_s':None});d['count']+=1
 if hasattr(msg,'header'):
  ts=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;d['first_stamp']=d['first_stamp'] or ts;d['last_stamp']=ts
  age=n.get_clock().now().nanoseconds*1e-9-ts
  if abs(age)<10000:d['max_clock_age_s']=max(d['max_clock_age_s'] or age,age)
 if isinstance(msg,Info):report['infos'].append({'loop':msg.loop_closure_id,'proximity':msg.proximity_detection_id,'ref':msg.ref_id,'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9})
 if isinstance(msg,LocalizationStatus):report['status'].append({'state':msg.state,'stamp':msg.stamp.sec+msg.stamp.nanosec*1e-9})
 if isinstance(msg,TFMessage):
  for x in msg.transforms:
   key=x.header.frame_id+'->'+x.child_frame_id
   a=report['tf'].setdefault(key,{'count':0,'first_stamp':None,'last_stamp':None});ts=x.header.stamp.sec+x.header.stamp.nanosec*1e-9;a['count']+=1;a['first_stamp']=a['first_stamp'] or ts;a['last_stamp']=ts
topics=[('/sensors/lidar/points',PointCloud2),('/sensors/imu/data',Imu),('/camera/color/image_raw',Image),('/camera/aligned_depth_to_color/image_raw',Image),('/camera/color/camera_info',CameraInfo),('/lio/odom',Odometry),('/rtabmap/info',Info),('/localization/status',LocalizationStatus),('/tf',TFMessage),('/localization/pose',PoseWithCovarianceStamped)]
for topic,typ in topics:n.create_subscription(typ,topic,lambda msg,tp=topic:cb(tp,msg),qos_profile_sensor_data)
launchlog=open(out/'launch.log','w');baglog=open(out/'bag.log','w');procs=[]
try:
 p=subprocess.Popen(['ros2','launch',str(base/'application/launch/saved_map_localization.launch.py'),'use_sim_time:=true','lio:=true'],stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True);procs.append(p);time.sleep(8)
 cmd=['ros2','bag','play',str(base/'tests/output/lite3_480s_input/bag'),'--rate','0.5','--clock','--playback-duration','30','--topics']+[x[0] for x in topics[:5]]
 b=subprocess.Popen(cmd,stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True);procs.append(b)
 try:b.wait(timeout=85)
 except subprocess.TimeoutExpired:report['bag_timeout']=True
 report['bag_returncode']=b.poll();time.sleep(10)
finally:
 for p in reversed(procs):
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in reversed(procs):
  try:p.wait(timeout=12)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 ex.shutdown();th.join();n.destroy_node();rclpy.shutdown();launchlog.close();baglog.close()
 report['after']=protect();report['db_unchanged']=report['before']==report['after'];report['children_exited']=all(p.poll() is not None for p in procs)
 (out/'result.json').write_text(json.dumps(report,indent=2))
print(json.dumps({'counts':{k:v['count'] for k,v in report['topics'].items()},'infos':len(report['infos']),'db_unchanged':report['db_unchanged']}))