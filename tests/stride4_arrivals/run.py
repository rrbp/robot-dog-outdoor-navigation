"""One six-goal native static planning run; lifecycle shutdown precedes parent-only SIGINT."""
import json,math,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from nav2_msgs.srv import ManageLifecycleNodes
P=Path('/home/zhaolab/outdoor_navigation');OUT=P/'runs/stride4_arrivals'
assert os.environ['ROS_DOMAIN_ID']=='90' and os.environ['ROS_LOCALHOST_ONLY']=='1'
rclpy.init();node=Node('stride4_arrival_shutdown_client');proc=None
summary={'map_meta':str(P/'maps/lite3_480s_stride4/map_meta.yaml'),'domain':90,'localhost_only':True,'allow_unknown':False,'use_start':True,'rows':[],'passed':False}
try:
 log=(OUT/'stack.log').open('w')
 proc=subprocess.Popen(['ros2','launch','tests/stride4_arrivals/preview.launch.py'],cwd=P,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 for i in range(6):
  env=dict(os.environ,ARRIVAL_INDEX=str(i),PREVIEW_CASE=f'final_{i}')
  subprocess.run(['python3','tests/stride4_arrivals/request_path.py'],cwd=P,env=env,check=True,timeout=100)
  d=json.loads((OUT/f'final_{i}.json').read_text());poses=d['path']['poses'];g=d['request']['goal'];q=poses[-1]['pose']['orientation'];pos=poses[-1]['pose']['position']
  yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))
  xyerr=math.hypot(pos['x']-g['x'],pos['y']-g['y']);yawerr=math.atan2(math.sin(yaw-g['yaw']),math.cos(yaw-g['yaw']))
  length=sum(math.hypot(b['pose']['position']['x']-a['pose']['position']['x'],b['pose']['position']['y']-a['pose']['position']['y']) for a,b in zip(poses[:-1],poses[1:]))
  row=dict(name=d['request']['name'],goal=g,goal_source=d['request']['goal_source'],status=d['status'],error_code=d['error_code'],poses=len(poses),length_m=length,end_xy_error_m=xyerr,end_yaw_error_rad=yawerr,planning_time=d['planning_time'],action_wall_s=d['action_wall_s'])
  row['passed']=d['status']==4 and d['error_code']==0 and xyerr<1e-5 and abs(yawerr)<1e-5;summary['rows'].append(row)
 summary['passed']=all(row['passed'] for row in summary['rows'])
except Exception as exc:summary['error']=repr(exc)
finally:
 if proc:
  try:
   client=node.create_client(ManageLifecycleNodes,'/preview_lifecycle_manager/manage_nodes');assert client.wait_for_service(timeout_sec=15)
   req=ManageLifecycleNodes.Request();req.command=req.SHUTDOWN
   future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=20)
   summary['native_shutdown']=bool(future.done() and future.result().success)
  except Exception as exc:summary['shutdown_error']=repr(exc)
  proc.send_signal(signal.SIGINT);proc.wait(timeout=30);summary['launch_exit']=proc.returncode;log.close()
  text=(OUT/'stack.log').read_text();summary['clean_children']=[l for l in text.splitlines() if 'process has finished cleanly' in l];summary['failed_children']=[l for l in text.splitlines() if 'process has died' in l]
  summary['cleanup_passed']=summary.get('native_shutdown',False) and proc.returncode==0 and len(summary['clean_children'])==4 and not summary['failed_children']
  summary['passed']=summary['passed'] and summary['cleanup_passed']
 node.destroy_node();rclpy.shutdown();(OUT/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary,ensure_ascii=False,indent=2))
assert summary['passed']
