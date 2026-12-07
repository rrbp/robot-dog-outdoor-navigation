"""Isolated synthetic recorder integration check; no launch or hardware."""
import importlib.util,json,os,signal,subprocess,time
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID="93",ROS_LOCALHOST_ONLY="1")
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import Twist,TransformStamped
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
root=Path('/home/zhaolab/outdoor_navigation')
out=root/'runs/field_startup_checks/recorder_test';out.mkdir(parents=True,exist_ok=True)
spec=importlib.util.spec_from_file_location('field_runner',root/'application/scripts/outdoor_field_session.py')
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
rclpy.init();node=rclpy.create_node('field_recorder_synthetic_check')
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
tfpub=node.create_publisher(TFMessage,'/tf_static',q)
t=TransformStamped();t.header.frame_id='recorder_test_parent';t.child_frame_id='recorder_test_child';t.transform.rotation.w=1.0
tfpub.publish(TFMessage(transforms=[t]))
pubs=[node.create_publisher(String,'/agent/tool_trace',10),node.create_publisher(String,'/agent/reply',10),node.create_publisher(Twist,'/grid_nav/cmd_vel',10)]
payload=json.dumps({'kind':'synthetic_test','calls':[{'name':'test_only','args':{'value':1},'result':{'ok':True},'blocked':''}]},ensure_ascii=False)
log=(out/'recorder.log').open('w');proc=subprocess.Popen(runner.bag_command(out),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
    deadline=time.monotonic()+12
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    for _ in range(8):
        pubs[0].publish(String(data=payload));pubs[1].publish(String(data='synthetic recorder check'));pubs[2].publish(Twist())
        rclpy.spin_once(node,timeout_sec=.3)
    time.sleep(2)
finally:
    os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=20);log.close();node.destroy_node();rclpy.shutdown()
info=subprocess.run(['ros2','bag','info',str(out/'bag')],text=True,capture_output=True);(out/'bag_info.txt').write_text(info.stdout+info.stderr)
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(out/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
types={x.name:x.type for x in r.get_all_topics_and_types()};counts={};checks={'trace_exact':False,'zero_twist':False,'latched_tf':False}
while r.has_next():
    topic,data,stamp=r.read_next();counts[topic]=counts.get(topic,0)+1;m=deserialize_message(data,get_message(types[topic]))
    if topic=='/agent/tool_trace':checks['trace_exact']=m.data==payload
    if topic=='/grid_nav/cmd_vel':checks['zero_twist']=all(getattr(v,a)==0 for v in [m.linear,m.angular] for a in ['x','y','z'])
    if topic=='/tf_static':checks['latched_tf']=any(x.child_frame_id=='recorder_test_child' for x in m.transforms)
result={'recorder_exit_code':proc.returncode,'bag_info_exit_code':info.returncode,'counts':counts,'checks':checks,'domain':93,'localhost_only':True,'tf_published_before_recorder':True}
(out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));assert all(checks.values()) and counts.get('/agent/reply',0)>0
