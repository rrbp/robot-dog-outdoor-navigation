import os,json,subprocess,time,signal
from pathlib import Path
assert os.environ['ROS_DOMAIN_ID']=='116' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_revision_20261114';audit=root/'runs/nov14_field_audit'
rclpy.init();node=rclpy.create_node('projection_replay_monitor')
counts={'odometry':0,'obstacles':0,'diagnostics':0};heights=[];frames=set()
def odom(m):
    counts['odometry']+=1;heights.append(abs(m.pose.pose.position.z));frames.add((m.header.frame_id,m.child_frame_id))
node.create_subscription(Odometry,'/navigation/odom',odom,50)
node.create_subscription(PointCloud2,'/navigation/planar_obstacles',lambda m:counts.update(obstacles=counts['obstacles']+1),10)
node.create_subscription(String,'/navigation/projection',lambda m:counts.update(diagnostics=counts['diagnostics']+1),10)
logs=[(out/'projection_node.log').open('w'),(out/'projection_bag.log').open('w')]
adapter=subprocess.Popen(['ros2','run','outdoor_navigation','planar_navigation','--ros-args','-p','use_sim_time:=true'],stdout=logs[0],stderr=subprocess.STDOUT,start_new_session=True)
bag=None
try:
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    source=json.loads((audit/'5.json').read_text())['source']
    bag=subprocess.Popen(['ros2','bag','play',source,'--clock','--rate','5','--disable-keyboard-controls','--topics','/tf','/tf_static','/lio/odom','/navigation/obstacles'],stdout=logs[1],stderr=subprocess.STDOUT,start_new_session=True)
    end=time.monotonic()+90
    while time.monotonic()<end and bag.poll() is None:
        rclpy.spin_once(node,timeout_sec=.02)
        assert adapter.poll() is None,'adapter exited'
    assert bag.poll()==0,'bag playback did not finish'
    for _ in range(30):rclpy.spin_once(node,timeout_sec=.05)
    report={**counts,'frames':[list(f) for f in frames],'maximum_planar_z':max(heights,default=None),'bag':source,'rate':5}
    assert counts['odometry']>1800 and counts['obstacles']>100 and frames=={('nav_odom','nav_base')}
    assert max(heights)==0
    (out/'projection_replay.json').write_text(json.dumps(report,indent=2));print(report)
finally:
    for p in (bag,adapter):
        if p and p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try:p.wait(timeout=6)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=3)
    for f in logs:f.close()
    node.destroy_node();rclpy.shutdown()
