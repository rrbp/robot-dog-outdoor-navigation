from pathlib import Path
import json,math,collections,yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path('/home/zhaolab/outdoor_navigation');S=R/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c';O=R/'runs/nov17_evening_review_20261117/tracking';O.mkdir(parents=True,exist_ok=True)
topics=['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel','/navigation/controller_diagnostics','/navigation/execution','/navigation/path_decision','/collision_monitor_state','/dog/base_state','/navigation/odom','/localization/pose','/nav_executive/events','/plan_smoothed','/navigation/controller_reference','/navigation/map_correction','/tf','/local_costmap/costmap_raw']
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
for label,field in [('1726','field_c5727502edc94741bd7da65e23616236'),('1731','field_6b7a86af3a544a878b2855d80b313f8f'),('1736','field_2648c64540764bfaa5234c669c27bd16')]:
 data=collections.defaultdict(list);reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(S/field/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'));types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics};reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
 while reader.has_next():
  name,raw,t=reader.read_next();msg=deserialize_message(raw,types[name]);v=None
  if name in ['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']:v=[msg.linear.x,msg.linear.y,msg.angular.z]
  elif name=='/navigation/odom':
   p=msg.pose.pose;w=msg.twist.twist;v=[p.position.x,p.position.y,yaw(p.orientation),w.linear.x,w.linear.y,w.angular.z]
  elif name=='/localization/pose':p=msg.pose.pose;v=[p.position.x,p.position.y,yaw(p.orientation)]
  elif name in ['/plan_smoothed','/navigation/controller_reference']:v={'frame':msg.header.frame_id,'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'points':[[p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)] for p in msg.poses]}
  elif name=='/tf':
   v=[]
   for tr in msg.transforms:
    if tr.header.frame_id=='map' and tr.child_frame_id=='nav_odom':v.append([tr.transform.translation.x,tr.transform.translation.y,yaw(tr.transform.rotation)])
   if not v:continue
  elif name=='/local_costmap/costmap_raw':
   f=O/(label+'_'+str(t)+'_grid.bin');f.write_bytes(bytes(msg.data));m=msg.metadata;v={'file':str(f),'nx':m.size_x,'ny':m.size_y,'res':m.resolution,'ox':m.origin.position.x,'oy':m.origin.position.y,'frame':msg.header.frame_id}
  elif hasattr(msg,'data'):
   try:v=json.loads(msg.data)
   except:v=msg.data
  else:v=message_to_ordereddict(msg)
  data[name].append([t*1e-9,v])
 (O/(label+'.json')).write_text(json.dumps(data));print(label,{k:len(v) for k,v in data.items()},flush=True)
