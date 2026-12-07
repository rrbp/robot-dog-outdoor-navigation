from pathlib import Path
import json,yaml
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nav_review_20261117_11/events/newpath';B=R/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec/field_b9fe8f1842c340669bf28c5409b060c7/bag'
M=yaml.safe_load((B/'metadata.yaml').read_text())['rosbag2_bagfile_information'];T=['/global_costmap/costmap_raw','/global_costmap/costmap_raw_updates','/navigation/terrain_obstacles/rgbd','/navigation/terrain_obstacles/lidar','/navigation/planar_terrain','/navigation/planar_obstacles']
rows=[];lo=1794885244.;hi=1794885256.
for f in M['files']:
 t=f['starting_time']['nanoseconds_since_epoch']/1e9;e=t+f['duration']['nanoseconds']/1e9
 if e<lo or t>hi:continue
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(B/f['path']),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={x.name:get_message(x.type) for x in r.get_all_topics_and_types() if x.name in T};r.set_filter(rosbag2_py.StorageFilter(topics=T));r.seek(int(lo*1e9))
 while r.has_next():
  topic,data,ns=r.read_next();t=ns/1e9
  if t>hi:break
  if t<lo:continue
  rows.append((t,topic,deserialize_message(data,types[topic])))
rows.sort(key=lambda q:q[0]);grid=None;records=[];clouds={};decisions=[1794885254.5115342,1794885255.520374,1794885255.9]
(O/'update_times.json').write_text(json.dumps([[t,topic] for t,topic,m in rows if 'costmap' in topic],indent=2))
for t,topic,m in rows:
 while decisions and t>decisions[0]:
  target=decisions.pop(0);n=len(records);np.save(O/f'exact_{n}_global.npy',grid);rec=dict(target=target,global_time=mapt,global_header=met,clouds={})
  for name,(ct,cm) in clouds.items():
   fn=f'exact_{n}_'+name.strip('/').replace('/','_')+'.npy';p=point_cloud2.read_points_numpy(cm,field_names=('x','y','z'),skip_nans=True).reshape(-1,3);np.save(O/fn,p);rec['clouds'][name]=dict(receive=ct,stamp=cm.header.stamp.sec+cm.header.stamp.nanosec/1e9,frame=cm.header.frame_id,file=fn,count=len(p))
  records.append(rec)
 if topic=='/global_costmap/costmap_raw':
  q=m.metadata;grid=np.asarray(m.data,np.uint8).reshape(q.size_y,q.size_x).copy();met=dict(origin=[q.origin.position.x,q.origin.position.y,q.origin.position.z],res=q.resolution,width=q.size_x,height=q.size_y);mapt=t
 elif topic=='/global_costmap/costmap_raw_updates' and grid is not None:
  grid[m.y:m.y+m.size_y,m.x:m.x+m.size_x]=np.asarray(m.data,np.uint8).reshape(m.size_y,m.size_x);mapt=t
 else:clouds[topic]=(t,m)
(O/'exact_frames.json').write_text(json.dumps(records,indent=2));print(json.dumps(records,indent=2))
