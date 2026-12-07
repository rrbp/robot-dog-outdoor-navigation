"""No-goal startup and native shutdown check, preserving navigation evidence."""
import os, json, time, signal, subprocess, threading
from pathlib import Path
assert os.environ['ROS_DOMAIN_ID']=='91' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
OUT=Path('/home/zhaolab/outdoor_navigation/runs/omni_navigation')
rclpy.init();n=Node('omni_cleanup_check');tf=TransformBroadcaster(n)
odom=n.create_publisher(Odometry,'/odom',10)
def tick():
 stamp=n.get_clock().now().to_msg()
 for parent,child in [('map','odom'),('odom','base_link')]:
  t=TransformStamped();t.header.stamp=stamp;t.header.frame_id=parent;t.child_frame_id=child;t.transform.rotation.w=1.;tf.sendTransform(t)
 o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.;odom.publish(o)
n.create_timer(.05,tick)
ex=MultiThreadedExecutor(num_threads=2);ex.add_node(n);thread=threading.Thread(target=ex.spin);thread.start()
def wait(f,seconds=30):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:time.sleep(.05)
 assert f.done()
 return f.result()
p=None;result={}
try:
 command=json.loads((OUT/'result.json').read_text())['stack_command']
 p=subprocess.Popen(command,stdout=(OUT/'cleanup_stack.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 c=n.create_client(GetState,'/collision_monitor/get_state');assert c.wait_for_service(timeout_sec=60)
 for _ in range(100):
  state=wait(c.call_async(GetState.Request())).current_state.label
  if state=='active':break
  time.sleep(.2)
 assert state=='active',state
 result['active']=state
 manage=n.create_client(ManageLifecycleNodes,'/lifecycle_manager_navigation/manage_nodes');assert manage.wait_for_service(timeout_sec=10)
 req=ManageLifecycleNodes.Request();req.command=req.SHUTDOWN
 result['native_shutdown']=wait(manage.call_async(req)).success
 assert result['native_shutdown']
 p.send_signal(signal.SIGINT);p.wait(timeout=25);result['launch_exit']=p.returncode;p=None
 text=(OUT/'cleanup_stack.log').read_text()
 result['clean_children']=[line for line in text.splitlines() if 'process has finished cleanly' in line]
 result['failed_children']=[line for line in text.splitlines() if 'process has died' in line]
 assert not result['failed_children'],result['failed_children']
 assert len(result['clean_children'])==12,len(result['clean_children'])
 result['passed']=True
except Exception as e:result.update(passed=False,error=repr(e))
finally:
 if p:
  p.send_signal(signal.SIGINT);p.wait(timeout=25)
 ex.shutdown();thread.join();n.destroy_node();rclpy.shutdown()
 (OUT/'cleanup_result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
assert result['passed']
