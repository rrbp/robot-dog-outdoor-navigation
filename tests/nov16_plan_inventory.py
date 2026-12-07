from pathlib import Path
import yaml,json,datetime,hashlib
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov16_current_recheck_20261117/planner';O.mkdir(parents=True,exist_ok=True)
rows=[]
for p in (R/'runs/web_console').glob('*/field_*/bag/metadata.yaml'):
 d=yaml.safe_load(p.read_text())['rosbag2_bagfile_information'];t=d['starting_time']['nanoseconds_since_epoch']/1e9
 dt=datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8)))
 if dt.strftime('%Y-%m-%d')!='2026-11-16':continue
 session=p.parents[2];cfg=session/'nav2_lite3_field.yaml';v=yaml.safe_load(cfg.read_text()) if cfg.exists() else {}
 cp=v.get('controller_server',{}).get('ros__parameters',{}).get('FollowPath',{});pp=v.get('planner_server',{}).get('ros__parameters',{}).get('GridBased',{})
 rows.append(dict(start=dt.isoformat(),epoch=t,duration_s=d['duration']['nanoseconds']/1e9,session=str(session),bag=str(p.parent),messages=d['message_count'],files=len(d['relative_file_paths']),controller=cp,planner=pp,topics=[{'name':x['topic_metadata']['name'],'count':x['message_count']}for x in d['topics_with_message_count']]))
rows.sort(key=lambda d:d['epoch']);(O/'session_inventory.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2));print(json.dumps([{k:v for k,v in x.items() if k not in ('topics','controller','planner')}|{'controller':x['controller'].get('plugin'),'planner':x['planner'].get('plugin')}for x in rows],ensure_ascii=False,indent=2))
