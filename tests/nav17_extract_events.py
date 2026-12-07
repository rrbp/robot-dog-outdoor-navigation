from pathlib import Path
import json, datetime, collections, re
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

ROOT=Path('/home/zhaolab/outdoor_navigation')
RUN=ROOT/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec'
BAG=RUN/'field_b9fe8f1842c340669bf28c5409b060c7/bag'
OUT=ROOT/'runs/nav_review_20261117_11/events'
OUT.mkdir(parents=True, exist_ok=True)
TOPICS=['/agent/user_text','/agent/reply','/agent/tool_trace','/nav_executive/events','/navigation/execution',
        '/dog/control_mode','/dog/base_state','/parameter_events','/follow_path/_action/status','/navigate_to_pose/_action/status']
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(BAG),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in TOPICS}
reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
counts=collections.Counter(); last={}; changes=[]; tools=[]
def beijing(t):
    return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat(timespec='milliseconds')
with (OUT/'events.jsonl').open('w') as output:
    while reader.has_next():
        tp,data,ns=reader.read_next(); t=ns/1e9
        m=message_to_ordereddict(deserialize_message(data,types[tp])); counts[tp]+=1
        if list(m)==['data']:
            try: payload=json.loads(m['data'])
            except ValueError: payload=m['data']
        else: payload=m
        row=dict(t=t,beijing=beijing(t),topic=tp,value=payload)
        output.write(json.dumps(row,ensure_ascii=False)+'\n')
        if tp.startswith('/agent/') or tp in ('/nav_executive/events','/navigation/execution'):
            changes.append(row)
        if tp=='/dog/base_state':
            key={k:v for k,v in payload.items() if k in ('ready','armed','in_control','connected','fault','mode','control_mode','control_source','fault_reason','fault_code')}
        elif tp in ('/dog/control_mode',): key=payload
        else:continue
        if key!=last.get(tp):
            changes.append(dict(row,transition=key)); last[tp]=key
(OUT/'event_timeline.json').write_text(json.dumps(changes,ensure_ascii=False,indent=2))
logs=[]
for path in sorted((RUN/'ros').glob('*.log')):
    if not path.name.startswith(('controller_server','bt_navigator','collision_monitor','behavior_server','python3_25799','planner_server_25770')):continue
    for n,line in enumerate(path.read_text().splitlines(),1):
        match=re.search(r'\[(179\d+\.\d+)\]',line)
        if match and any(x in line for x in ('ERROR','WARN','Route decision:','Begin navigating','Goal succeeded','Goal failed','Received a goal','Reached the goal','user=','event task_','event=task_')):
            t=float(match[1]);logs.append(dict(t=t,beijing=beijing(t),file=str(path.relative_to(ROOT)),line=n,text=line))
logs.sort(key=lambda r:r['t'])
(OUT/'log_timeline.json').write_text(json.dumps(logs,ensure_ascii=False,indent=2))
(OUT/'counts.json').write_text(json.dumps(counts,indent=2))
print(json.dumps(counts,indent=2))
print('Events',len(changes),'logs',len(logs))
