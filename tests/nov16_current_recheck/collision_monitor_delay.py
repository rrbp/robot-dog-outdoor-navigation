"""Two native CollisionMonitors on loopback; no base bridge or hardware node.

Reproduce the recorded 20 Hz input / 10 Hz, 36 ms-old navigation TF cadence.
Compare shift correction branches, then inject approach/overlap observations.
"""
import json, math, os, signal, subprocess, threading, time
from pathlib import Path
import numpy as np
import yaml
assert os.environ.get('ROS_DOMAIN_ID') == '193'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist, TransformStamped, PolygonStamped, Point32
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from lifecycle_msgs.srv import ChangeState
from tf2_ros import TransformBroadcaster

ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'runs/nov16_current_recheck_20261117/collision_monitor';OUT.mkdir(parents=True,exist_ok=True)
run=ROOT/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4'
params={}
def merge(a,b):
 for k,v in b.items():
  if isinstance(v,dict) and isinstance(a.get(k),dict):merge(a[k],v)
  else:a[k]=v
for path in [ROOT/'navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml',run/'nav2_lite3_field.yaml',ROOT/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml']:
 merge(params,yaml.safe_load(path.read_text()).get('collision_monitor',{}).get('ros__parameters',{}))
params.update(base_frame_id='audit_base',odom_frame_id='audit_odom',cmd_vel_in_topic='/audit/input',enable_stamped_cmd_vel=False)
params['FootprintApproach']['footprint_topic']='/audit/footprint'
for name in params['observation_sources']:params[name]['topic']='/audit/'+name

rclpy.init();node=Node('collision_delay_fixture');ex=SingleThreadedExecutor();ex.add_node(node)
thread=threading.Thread(target=ex.spin);thread.start()
tf=TransformBroadcaster(node);cmd=node.create_publisher(Twist,'/audit/input',10)
foot=node.create_publisher(PolygonStamped,'/audit/footprint',10)
sources={k:node.create_publisher(PointCloud2,'/audit/'+k,10)for k in params['observation_sources']}
sent=[];received={'before':[],'after':[]};processes=[];logs=[]
for label,flag in [('before',True),('after',False)]:
 p=dict(params);p.update(base_shift_correction=flag,cmd_vel_out_topic='/audit/'+label,state_topic='/audit/state_'+label)
 name='cm_'+label;path=OUT/(name+'.yaml');path.write_text(yaml.safe_dump({name:{'ros__parameters':p}}))
 log=(OUT/(name+'.log')).open('w');logs.append(log)
 processes.append(subprocess.Popen(['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','-r','__node:='+name,'--params-file',str(path)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
 node.create_subscription(Twist,'/audit/'+label,lambda m,k=label:received[k].append([time.monotonic(),m.linear.x,m.angular.z]),20)

def wait(f,seconds=15):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:time.sleep(.01)
 assert f.done(),'lifecycle timed out'
 return f.result()
def stamp(t):
 h=node.get_clock().now().nanoseconds+int(t*1e9)
 from builtin_interfaces.msg import Time
 return Time(sec=h//10**9,nanosec=h%10**9)
def sensors(phase,seq,elapsed=0.):
 tr=TransformStamped();tr.header.frame_id='audit_odom';tr.child_frame_id='audit_base';tr.header.stamp=stamp(-.036);tr.transform.rotation.w=1.
 if phase=='moving':
  tr.transform.translation.x=max(0.,.3*(elapsed-17.-.036))
 tf.sendTransform(tr)
 fp=PolygonStamped();fp.header.frame_id='audit_base';fp.header.stamp=stamp(0)
 fp.polygon.points=[Point32(x=x,y=y,z=0.)for x,y in [(.25,.195),(.25,-.195),(-.4,-.195),(-.4,.195)]];foot.publish(fp)
 points=[]
 if phase=='approach':points=[[.65+dx,dy,0.]for dx in [0.,.01,.02]for dy in [-.02,0.,.02]]
 if phase=='overlap':points=[[.1+dx,dy,0.]for dx in [0.,.01,.02]for dy in [-.02,0.,.02]]
 if phase=='moving':points=[[1.4+dx,dy,0.]for dx in [0.,.01,.02]for dy in [-.02,0.,.02]]
 for k,p in sources.items():p.publish(create_cloud_xyz32(Header(stamp=stamp(-.16),frame_id='audit_odom'),points if k=='terrain' else []))

try:
 for label in received:
  c=node.create_client(ChangeState,'/cm_'+label+'/change_state');assert c.wait_for_service(timeout_sec=15)
  for tid in [1,3]:
   q=ChangeState.Request();q.transition.id=tid;assert wait(c.call_async(q)).success
 # Warm up both native subscribers and their TF buffers.
 for i in range(20):sensors('clear',i);time.sleep(.1)
 start=time.monotonic();schedule=[(0,8,'clear'),(8,11,'approach'),(11,14,'overlap'),(14,17,'clear'),(17,23,'moving')]
 i=0
 while time.monotonic()-start<23:
  target=start+i*.05
  remaining=target-time.monotonic()
  if remaining>0:time.sleep(remaining)
  elapsed=time.monotonic()-start;phase=next((p for a,b,p in schedule if a<=elapsed<b),'clear')
  if i%2==0:sensors(phase,i,elapsed)
  m=Twist();m.linear.x=.5+(i%1000)*.00001;m.angular.z=0.;sent.append([time.monotonic(),m.linear.x,phase]);cmd.publish(m);i+=1
 time.sleep(.6)
 result={}
 for k,rows in received.items():
  clear=[r for r in rows if start+1<r[0]<start+7.5];lags=[]
  for r in clear:
   candidates=[s for s in sent if s[0]<=r[0] and abs(s[1]-r[1])<1e-8]
   if candidates:lags.append(r[0]-candidates[-1][0])
  approach=[r[1]for r in rows if start+8.5<r[0]<start+10.5]
  overlap=[r[1]for r in rows if start+11.3<r[0]<start+12.3]
  recovered=[r[1]for r in rows if start+15<r[0]<start+16.5]
  moving_stop=[r[0]-start-17 for r in rows if start+17<r[0]<start+22 and r[1]==0]
  result[k]={'hz':(len(clear)-1)/(clear[-1][0]-clear[0][0]),'latency_ms_p50_p95_max':(1000*np.quantile(lags,[.5,.95,1])).tolist(),
    'matched':len(lags),'approach_speed_max':max(approach),'overlap_speed_max':max(overlap),'recovered_speed_min':min(recovered),
    'moving_first_stop_s':min(moving_stop)}
  assert result[k]['approach_speed_max']<.5 and result[k]['overlap_speed_max']==0 and result[k]['recovered_speed_min']>.5,result[k]
  assert 3.6<result[k]['moving_first_stop_s']<4.2,result[k]
 assert result['after']['hz']>18 and result['after']['latency_ms_p50_p95_max'][1]<30,result
 assert result['before']['latency_ms_p50_p95_max'][0]>60,result
 result['passed']=True
 print(json.dumps(result,indent=2),flush=True)
 (OUT/'result.json').write_text(json.dumps(result,indent=2))
finally:
 (OUT/'samples.json').write_text(json.dumps({'sent':sent,'received':received}))
 for p in processes:
  if p.poll() is None:
   os.killpg(p.pid,signal.SIGINT)
   try:p.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
 for f in logs:f.close()
 ex.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
