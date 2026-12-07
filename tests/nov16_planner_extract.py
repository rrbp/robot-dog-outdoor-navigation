import json,math,os
from pathlib import Path
import numpy as np,yaml,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov16_current_recheck_20261117/planner';O.mkdir(parents=True,exist_ok=True)
inventory=json.loads((O/'session_inventory.json').read_text())
selected=[('morning_occupied',inventory[1]),('afternoon13',inventory[6]),('afternoon17',inventory[7])]
def yaw(q):return Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]
allcases=[]
for label,session in selected:
 out=O/label;out.mkdir(exist_ok=True);bag=Path(session['bag']);meta=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
 maps=[];paths=[];tf=[];events=[];params=[];map_now=None;chosen=None;plans=[]
 for f in meta['relative_file_paths']:
  rd=rosbag2_py.SequentialReader();rd.open(rosbag2_py.StorageOptions(uri=str(bag/f),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
  topics={x.name:get_message(x.type) for x in rd.get_all_topics_and_types()}
  rd.set_filter(rosbag2_py.StorageFilter(topics=['/global_costmap/costmap_raw','/plan','/tf','/tf_static','/nav_executive/events','/agent/tool_trace','/parameter_events']))
  while rd.has_next():
   topic,data,t=rd.read_next();t/=1e9;m=deserialize_message(data,topics[topic])
   if topic=='/global_costmap/costmap_raw':
    q=m.metadata;g=np.array(m.data,np.uint8).reshape(q.size_y,q.size_x);map_now=(t,g,dict(resolution=q.resolution,origin=[q.origin.position.x,q.origin.position.y],frame=m.header.frame_id,stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9))
    if label=='morning_occupied' and abs(t-1794799314.931)<(abs(chosen[0]-1794799314.931) if chosen else 10000):chosen=map_now
   elif topic=='/plan' and m.poses:
    p=np.array([[x.pose.position.x,x.pose.position.y,yaw(x.pose.orientation)] for x in m.poses]);paths.append([t,len(p),p[0].tolist(),p[-1].tolist()])
    if map_now is not None and len(plans)<3:
     name=f'plan{len(plans)}';np.save(out/(name+'.npy'),p);np.save(out/(name+'_grid.npy'),map_now[1]);(out/(name+'_map.json')).write_text(json.dumps(map_now[2]|{'receive_time':map_now[0]}));plans.append(name)
   elif topic in ['/tf','/tf_static']:
    for tr in m.transforms:
     q=tr.transform.rotation;p=tr.transform.translation;tf.append([t,tr.header.frame_id,tr.child_frame_id,p.x,p.y,p.z,q.x,q.y,q.z,q.w])
   elif topic=='/parameter_events':params.append({'t':t,'node':m.node,'parameters':[str(x)for x in m.changed_parameters]})
   else:events.append([t,topic,m.data if hasattr(m,'data') else message_to_ordereddict(m)])
  print(label,f,len(paths),flush=True)
 if chosen:
  np.save(out/'occupied_grid.npy',chosen[1]);(out/'occupied_map.json').write_text(json.dumps(chosen[2]|{'receive_time':chosen[0]}))
 data=dict(label=label,session=session['session'],bag=str(bag),paths=paths,tf=tf,events=events,parameter_events=params)
 (out/'extracted.json').write_text(json.dumps(data,ensure_ascii=False));allcases.append({'label':label,'plans':len(paths),'saved':plans,'events':len(events),'tf':len(tf)})
(O/'extraction_summary.json').write_text(json.dumps(allcases,indent=2));os.sync()
print(json.dumps(allcases))
