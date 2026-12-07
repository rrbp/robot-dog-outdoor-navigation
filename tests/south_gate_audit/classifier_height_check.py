import os,signal,subprocess,threading,time,json
from pathlib import Path
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32,read_points_numpy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
assert os.environ.get('ROS_DOMAIN_ID')=='118' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path.cwd();out=root/'runs/height_filter_disabled/classifier';out.mkdir(exist_ok=True)
ground=np.array([[x,y,-.4] for x in np.arange(.5,3,.05) for y in np.arange(-1,1,.05)])
wall=np.array([[2.,y,z] for y in np.arange(-.8,.8,.05) for z in np.arange(-.3,2.1,.05)])
cloud=np.vstack((ground,wall))
results={}
for name,config in [('before',root/'runs/height_filter_disabled/before.yaml'),('unbounded',root/'navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml')]:
 ctx=Context();ctx.init();node=rclpy.create_node('height_classifier_test',context=ctx)
 ex=SingleThreadedExecutor(context=ctx);ex.add_node(node)
 pub=node.create_publisher(PointCloud2,'/diagnostic/height_points',10);tf=TransformBroadcaster(node);received={}
 def save(msg,key):received[key]=read_points_numpy(msg,field_names=['x','y','z'],skip_nans=True).copy()
 node.create_subscription(PointCloud2,'/diagnostic/height_obstacles',lambda m:save(m,'obstacles'),10)
 node.create_subscription(PointCloud2,'/diagnostic/height_ground',lambda m:save(m,'ground'),10)
 def tick():
  stamp=node.get_clock().now().to_msg()
  t=TransformStamped(header=Header(stamp=stamp,frame_id='odom'),child_frame_id='base_link');t.transform.rotation.w=1.;tf.sendTransform(t)
  pub.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),cloud))
 node.create_timer(.1,tick);worker=threading.Thread(target=ex.spin);worker.start()
 log=(out/(name+'.log')).open('w')
 proc=subprocess.Popen(['ros2','run','rtabmap_util','obstacles_detection','--ros-args','-r','__node:=navigation_obstacles','--params-file',str(config),'-r','cloud:=/diagnostic/height_points','-r','obstacles:=/diagnostic/height_obstacles','-r','ground:=/diagnostic/height_ground'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  deadline=time.monotonic()+15
  while time.monotonic()<deadline and not all(k in received for k in ['ground','obstacles']):time.sleep(.1)
  time.sleep(.5)
  assert all(k in received for k in ['ground','obstacles']),name
  obstacle=received['obstacles'];g=received['ground']
  results[name]={'obstacle_points':len(obstacle),'obstacle_max_z':float(obstacle[:,2].max()),'high_obstacle_points':int((obstacle[:,2]>1.3).sum()),'ground_points':len(g),'ground_median_z':float(np.median(g[:,2]))}
 finally:
  os.killpg(proc.pid,signal.SIGINT)
  try:proc.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
  log.close();ex.shutdown();worker.join(5);node.destroy_node();ctx.shutdown()
 print(name,results[name],flush=True)
assert results['before']['high_obstacle_points']==0
assert results['unbounded']['high_obstacle_points']>100
assert results['unbounded']['ground_points']>100
assert abs(results['unbounded']['ground_median_z']+.4)<.05
(out/'results.json').write_text(json.dumps(results,indent=2))
print('PASS: height clipping disabled; normal-based ground separation retained.')
