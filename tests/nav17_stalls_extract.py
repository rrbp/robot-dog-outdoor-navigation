from pathlib import Path
import json, math, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
root=Path('/home/zhaolab/outdoor_navigation'); session=root/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec'; out=root/'runs/nav_review_20261117_11/stalls';out.mkdir(parents=True,exist_ok=True)
topics=['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel','/navigation/controller_diagnostics','/navigation/execution','/navigation/path_decision','/collision_monitor_state','/dog/base_state','/dog/control_mode','/navigation/odom','/odom','/dog/leg_odom','/localization/pose','/localization/status','/nav_executive/events']
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(session/'field_b9fe8f1842c340669bf28c5409b060c7/bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics};reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
data=collections.defaultdict(list)
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
while reader.has_next():
 name,raw,t=reader.read_next();msg=deserialize_message(raw,types[name]);value=None
 if name in ['/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']:value=dict(vx=msg.linear.x,vy=msg.linear.y,wz=msg.angular.z)
 elif name in ['/navigation/odom','/odom','/dog/leg_odom']:
  p=msg.pose.pose;v=msg.twist.twist;value=dict(x=p.position.x,y=p.position.y,z=p.position.z,yaw=yaw(p.orientation),vx=v.linear.x,vy=v.linear.y,wz=v.angular.z,frame=msg.header.frame_id,child_frame=msg.child_frame_id,stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
 elif name=='/localization/pose':
  p=msg.pose.pose;value=dict(x=p.position.x,y=p.position.y,z=p.position.z,yaw=yaw(p.orientation),frame=msg.header.frame_id,stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
 elif hasattr(msg,'data'):
  try:value=json.loads(msg.data)
  except ValueError:value=msg.data
 else:value=message_to_ordereddict(msg)
 data[name].append([t*1e-9,value])
 if sum(map(len,data.values()))%10000==0: print({k:len(v) for k,v in data.items()},flush=True)
(out/'small_topics.json').write_text(json.dumps(data))
print({k:len(v) for k,v in data.items()},flush=True)
