from pathlib import Path
import json,datetime,re,collections,yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path('/home/zhaolab/outdoor_navigation');RUN=R/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c';O=R/'runs/nov17_evening_review_20261117/obstacles';O.mkdir(parents=True,exist_ok=True)
TOPICS=['/agent/user_text','/agent/reply','/agent/tool_trace','/nav_executive/events','/navigation/execution','/dog/control_mode','/dog/base_state','/navigation/path_decision','/navigation/map_correction','/navigation/odom','/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel','/collision_monitor_state']
def bj(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat(timespec='milliseconds')
changes=[];counts=collections.Counter();states=[];motion=[];inventory=[]
for bag in sorted(RUN.glob('field_*/bag')):
 meta=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information'];a=meta['starting_time']['nanoseconds_since_epoch']/1e9;b=a+meta['duration']['nanoseconds']/1e9
 inventory.append(dict(bag=str(bag),start=a,end=b,start_bj=bj(a),end_bj=bj(b),topics=[x['topic_metadata']['name'] for x in meta['topics_with_message_count']]))
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in TOPICS};reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)));last={}
 while reader.has_next():
  tp,data,ns=reader.read_next();t=ns/1e9;m=message_to_ordereddict(deserialize_message(data,types[tp]));counts[tp]+=1
  if list(m)==['data']:
   try:p=json.loads(m['data'])
   except ValueError:p=m['data']
  else:p=m
  row=dict(t=t,bj=bj(t),topic=tp,value=p,bag=bag.parent.name)
  if tp=='/dog/base_state':
   states.append(row);key={k:v for k,v in p.items() if k in ('ready','armed','in_control','connected','fault','mode','control_mode','control_source','fault_reason','fault_code')}
   if key!=last.get(tp):changes.append(dict(row,transition=key));last[tp]=key
  elif tp in ['/navigation/odom','/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']:motion.append(row)
  else:changes.append(row)
 print(bag.parent.name,bj(a),bj(b),flush=True)
for name,value in [('timeline',changes),('states',states),('motion',motion),('inventory',inventory)]:
 (O/(name+'.json')).write_text(json.dumps(value,ensure_ascii=False))
logs=[]
for n,line in enumerate((RUN/'field.log').read_text().splitlines(),1):
 m=re.search(r'\[(179\d+\.\d+)\]',line)
 if m:logs.append(dict(t=float(m[1]),bj=bj(float(m[1])),line=n,text=line))
(O/'logs.json').write_text(json.dumps(logs,ensure_ascii=False));(O/'counts.json').write_text(json.dumps(counts,indent=2));print(counts)
