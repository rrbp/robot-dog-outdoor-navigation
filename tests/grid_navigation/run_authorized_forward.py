"""One user-authorized physical forward test. No retry, turn or navigation goal."""
ALLOW_PHYSICAL_MOTION = False
if not ALLOW_PHYSICAL_MOTION:
    print("Disabled: prior physical test was stopped. No ROS nodes or robot commands started.")
    raise SystemExit(0)
import os,time,json,subprocess,signal,math,hashlib
from pathlib import Path
import numpy as np,rclpy
from dog_nav_interfaces.msg import BaseState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from scipy.spatial.transform import Rotation
R=Path('/home/zhaolab/outdoor_navigation');O=R/'tests/output/grid_navigation/physical_forward';O.mkdir(parents=True,exist_ok=True)
assert os.environ.get('ROS_DOMAIN_ID')=='97' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
clock=json.loads(Path('/run/dognav-time-sync/status.json').read_text());assert clock['ready'] and clock['helpers_healthy']
existing=subprocess.run(['pgrep','-af','nonmotion_imu_bridge|nonmotion_lidar_bridge|fastlivo_mapping|lite3_base_bridge|point_goal_test.launch.py'],capture_output=True,text=True).stdout
assert not existing,existing
rclpy.init();n=rclpy.create_node('physical_forward_supervisor');buf=Buffer();listener=TransformListener(buf,n)
last={};when={};record=[];outputs=[]
def received(topic,m):
 last[topic]=m;when[topic]=time.monotonic()
 if isinstance(m,BaseState):record.append({'t':time.monotonic(),'armed':m.armed,'in_control':m.in_control,'ready':m.ready,'basic_state':m.basic_state,'vx':m.vx,'vy':m.vy,'wz':m.wz,'cmd_vx':m.cmd_vx,'cmd_wz':m.cmd_wz,'fault':m.fault})
 if isinstance(m,Twist):outputs.append({'t':time.monotonic(),'vx':m.linear.x,'wz':m.angular.z})
for topic,typ in [('/dog/base_state',BaseState),('/lio/odom',Odometry),('/navigation/obstacles',PointCloud2),('/point_goal_test/cmd_vel',Twist)]:n.create_subscription(typ,topic,lambda m,t=topic:received(t,m),20)
stop=n.create_client(Trigger,'/lite3_base_bridge/disarm');shutdown=n.create_client(ManageLifecycleNodes,'/point_goal_test_lifecycle/manage_nodes')
states={name:n.create_client(GetState,'/'+name+'/get_state') for name in ['planner_server','controller_server','bt_navigator','velocity_smoother','collision_monitor']}
zero=n.create_publisher(Twist,'/point_goal_test/cmd_vel_raw',10)
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
def wait(f,sec):
 end=time.monotonic()+sec
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 return f.result() if f.done() else None
procs=[];child=None;result={'authorization':'User explicitly allowed 0.05m/s forward max1s then stop/disarm, operator with remote ready. No retries or turns.','motion_attempted':False}
try:
 launches=[(['ros2','launch',str(R/'application/launch/point_goal_inputs.launch.py')],'inputs.log'),(['ros2','launch',str(R/'application/launch/point_goal_test.launch.py')],'nav2.log')]
 bridge=R/'navigation_agent/install/dog_nav_base/lib/dog_nav_base/lite3_base_bridge'
 cmd=[str(bridge),'--ros-args','--params-file',str(R/'navigation_agent/src/dog_nav_bringup/config/lite3_base.yaml'),'-p','cmd_vel_topic:=/point_goal_test/cmd_vel','-p','publish_odom_tf:=false','-p','odom_topic:=/dog/leg_odom','-p','max_vx:=0.05','-p','max_reverse_vx:=0.0','-p','max_wz:=0.0']
 launches.append((cmd,'bridge.log'))
 for cmd,log in launches:procs.append(subprocess.Popen(cmd,stdout=open(O/log,'w'),stderr=subprocess.STDOUT,start_new_session=True))
 spin(22)
 result['lifecycle']={}
 for name,c in states.items():
  assert c.wait_for_service(timeout_sec=1),name
  response=wait(c.call_async(GetState.Request()),3);result['lifecycle'][name]=response.current_state.label if response else 'timeout'
 assert all(v=='active' for v in result['lifecycle'].values()),result['lifecycle']
 for topic,age in [('/dog/base_state',.2),('/lio/odom',.3),('/navigation/obstacles',.5)]:assert topic in last and time.monotonic()-when[topic]<age,(topic,'not fresh')
 b=last['/dog/base_state'];assert b.connected and b.ready and b.basic_state==6 and not b.armed and not b.in_control
 assert abs(b.vx)<.02 and abs(b.vy)<.02 and abs(b.wz)<.05
 assert n.count_publishers('/cmd_vel')==0
 assert all(abs(x['vx'])<1e-6 and abs(x['wz'])<1e-6 for x in outputs)
 cloud=last['/navigation/obstacles'];tf=buf.lookup_transform('base_link',cloud.header.frame_id,Time.from_msg(cloud.header.stamp));q=tf.transform.rotation;t=tf.transform.translation
 pts=read_points_numpy(cloud,field_names=('x','y','z'),skip_nans=True);pts=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(pts)+[t.x,t.y,t.z]
 close=(pts[:,0]>=.41)&(pts[:,0]<=.65)&(abs(pts[:,1])<=.32);result['front_stop_points']=int(close.sum());assert result['front_stop_points']<6
 result['preflight_passed']=True
 code=(R/'tests/grid_navigation/bounded_forward.py').read_text();assert 'ALLOW_PHYSICAL_MOTION = False' in code
 result['script_sha256']=hashlib.sha256(code.encode()).hexdigest()
 code=code.replace('ALLOW_PHYSICAL_MOTION = False','ALLOW_PHYSICAL_MOTION = True',1)
 result['motion_attempted']=True;child=subprocess.Popen(['/usr/bin/python3','-c',code],stdout=open(O/'pulse.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
 deadline=time.monotonic()+10
 while child.poll() is None and time.monotonic()<deadline:spin(.03)
 assert child.poll() is not None,'pulse watchdog timeout'
 result['pulse_returncode']=child.returncode;spin(.3)
except Exception as e:result['error']=repr(e)
finally:
 # Independent stop path also covers child failure or lost arm response.
 if stop.wait_for_service(timeout_sec=1):
  end=time.monotonic()+.4
  while time.monotonic()<end:zero.publish(Twist());spin(.03)
  response=wait(stop.call_async(Trigger.Request()),3);result['supervisor_disarm_success']=bool(response and response.success);spin(.4)
 if child is not None and child.poll() is None:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
 if '/dog/base_state' in last:
  b=last['/dog/base_state'];result['final_state']={'armed':b.armed,'in_control':b.in_control,'vx':b.vx,'vy':b.vy,'wz':b.wz,'basic_state':b.basic_state,'fault':b.fault}
 (O/'states.json').write_text(json.dumps(record));(O/'command_outputs.json').write_text(json.dumps(outputs))
 if shutdown.wait_for_service(timeout_sec=1):
  req=ManageLifecycleNodes.Request();req.command=4;response=wait(shutdown.call_async(req),8);result['nav2_shutdown_success']=bool(response and response.success)
 for p in reversed(procs):
  if p.poll() is None:p.send_signal(signal.SIGINT)
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();result['cleanup_timeout']=True
 result['process_returncodes']=[p.returncode for p in procs];(O/'supervisor.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));n.destroy_node();rclpy.shutdown()
