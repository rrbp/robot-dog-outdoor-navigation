import os,time,json,subprocess,pathlib
os.environ.update(ROS_DOMAIN_ID='94',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1')
import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import ChangeState
ROOT=pathlib.Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'tests/output/nonmotion_validation/nav2_components';OUT.mkdir(parents=True,exist_ok=True)
CFG=ROOT/'navigation_agent/src/dog_nav_bringup/config'
rclpy.init(); n=rclpy.create_node('nonmotion_smoother_probe'); samples=[]
pub=n.create_publisher(Twist,'/nonmotion_test/smoother/input',10)
n.create_subscription(Twist,'/nonmotion_test/smoother/output',lambda m:samples.append([time.monotonic(),m.linear.x,m.angular.z]),100)
log=open(OUT/'smoother.log','w')
p=subprocess.Popen(['/opt/ros/jazzy/lib/nav2_velocity_smoother/velocity_smoother','--ros-args','--params-file',str(CFG/'nav2_params.yaml'),'--params-file',str(CFG/'nav2_params_lite3.yaml'),'-r','cmd_vel:=/nonmotion_test/smoother/input','-r','cmd_vel_smoothed:=/nonmotion_test/smoother/output','-r','odom:=/nonmotion_test/odom'],stdout=log,stderr=log)
result={'domain':94,'discovery':'LOCALHOST','synthetic':True}
def spin(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
try:
 c=n.create_client(ChangeState,'/velocity_smoother/change_state'); assert c.wait_for_service(timeout_sec=15)
 for state in [1,3]:
  q=ChangeState.Request();q.transition.id=state; f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.result().success
 spin(1)
 start=time.monotonic()
 while time.monotonic()-start<3:
  m=Twist();m.linear.x=2.;m.angular.z=2.;pub.publish(m);spin(.05)
 before=len(samples);spin(2.5)
 result.update(sample_count=len(samples),max_vx=max(x[1] for x in samples),max_wz=max(x[2] for x in samples),last=samples[-1][1:],timeout_stop=all(abs(v)<1e-8 for v in samples[-1][1:]),limits_pass=all(abs(x[1])<=.300001 and abs(x[2])<=.400001 for x in samples),samples=samples)
except Exception as e:result['error']=repr(e)
finally:
 p.terminate()
 try:p.wait(timeout=8)
 except subprocess.TimeoutExpired:p.kill();p.wait()
 log.close();n.destroy_node();rclpy.shutdown();(OUT/'smoother_result.json').write_text(json.dumps(result,indent=2))
print(json.dumps({k:v for k,v in result.items() if k!='samples'}))

