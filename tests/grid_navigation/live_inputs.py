import time,json,subprocess,signal,math
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2,Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
ROOT=Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'tests/output/grid_navigation/live_inputs';OUT.mkdir(parents=True,exist_ok=True)
existing=subprocess.run(['pgrep','-af','nonmotion_imu_bridge|nonmotion_lidar_bridge|fastlivo_mapping'],text=True,capture_output=True).stdout
assert not existing,existing
rclpy.init();n=rclpy.create_node('nonmotion_live_inputs_probe');q=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE);records={};poses=[]
def receive(topic,m):
 now=time.time();stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9 if hasattr(m,'header') else None
 records.setdefault(topic,[]).append((time.monotonic(),stamp,now-stamp if stamp else None))
 if topic=='/lio/odom':
  p=m.pose.pose.position;o=m.pose.pose.orientation;poses.append([p.x,p.y,p.z,o.x,o.y,o.z,o.w])
 if topic=='/tf':
  for t in m.transforms:records.setdefault('tf_frames',set()).add((t.header.frame_id,t.child_frame_id))
for topic,typ in [('/sensors/lidar/points',PointCloud2),('/sensors/imu/data',Imu),('/lio/odom',Odometry),('/tf',TFMessage)]:n.create_subscription(typ,topic,lambda m,t=topic:receive(t,m),q)
p=None;result={'scope':'Real sensor inputs/LIO only, robot stationary on table; no navigation/bridge/arm/UDP43893','existing_sensor_processes':existing}
try:
 log=open(OUT/'inputs.log','w');p=subprocess.Popen(['ros2','launch',str(ROOT/'application/launch/point_goal_inputs.launch.py')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 start=time.monotonic()
 while time.monotonic()-start<30:rclpy.spin_once(n,timeout_sec=.05)
 result['duration_s']=time.monotonic()-start;result['topics']={}
 for topic,data in records.items():
  if topic=='tf_frames':continue
  recent=[x for x in data if x[0]>time.monotonic()-5];ages=[x[2] for x in recent if x[2] is not None]
  result['topics'][topic]=dict(count=len(data),hz=(len(data)-1)/(data[-1][0]-data[0][0]) if len(data)>1 else 0,first_stamp=data[0][1],last_stamp=data[-1][1],latest_arrival_age_s=time.monotonic()-data[-1][0],max_recent_message_age_s=max(ages) if ages else None)
 result['tf_frames']=list(records.get('tf_frames',set()));result['nodes']=n.get_node_names();result['physical_cmd_publishers']=n.count_publishers('/cmd_vel')
 if poses:
  origin=poses[0][:3];result['lio_pose']=dict(first=poses[0],last=poses[-1],max_translation_from_first_m=max(math.dist(origin,p[:3]) for p in poses))
 result['input_checks_pass']=all(result['topics'].get(t,{}).get('count',0)>10 for t in ['/sensors/lidar/points','/sensors/imu/data','/lio/odom','/tf'])
except Exception as e:result['error']=repr(e)
finally:
 if p:
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=10)
  except subprocess.TimeoutExpired:result['cleanup_timeout']=True;__import__('os').killpg(p.pid,signal.SIGKILL);p.wait()
  result['launch_returncode']=p.returncode
 n.destroy_node();rclpy.shutdown();(OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
