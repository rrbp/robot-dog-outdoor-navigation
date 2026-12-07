import json,time,subprocess,signal,numpy as np,yaml
from pathlib import Path
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32,read_points_numpy
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
O=Path('/home/zhaolab/outdoor_navigation/tests/output/grid_navigation/standing_obstacle/ground_diagnosis');OUT=O/'native_obstacles';OUT.mkdir(exist_ok=True);meta=json.loads((O/'result.json').read_text());pts=np.load(O/'full_lidar_odom.npy');cfg=yaml.safe_load(Path('/home/zhaolab/outdoor_navigation/third_party/fast_livo/config/jt128_lio.yaml').read_text())['/**']['ros__parameters']['extrin_calib'];R=Rotation.from_quat(meta['transform_quaternion']).as_matrix()@np.array(cfg['extrinsic_R']).reshape(3,3).T;t=np.array(meta['transform_translation'])-R@cfg['extrinsic_T'];quat=Rotation.from_matrix(R).as_quat()
rclpy.init();n=rclpy.create_node('saved_native_obstacles_probe');tf=StaticTransformBroadcaster(n);msg=TransformStamped();msg.header.frame_id='odom';msg.child_frame_id='base_link';msg.header.stamp=n.get_clock().now().to_msg();msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=map(float,t);msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z,msg.transform.rotation.w=map(float,quat);tf.sendTransform(msg)
received={};q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
def callback(key,m):received[key]=(m,read_points_numpy(m,field_names=('x','y','z'),skip_nans=True))
for name in ['ground','obstacles']:n.create_subscription(PointCloud2,'/'+name,lambda m,key=name:callback(key,m),q)
pub=n.create_publisher(PointCloud2,'/cloud',q)
params={'frame_id':'base_link','map_frame_id':'odom','wait_for_transform':.2,'qos':1,'Grid/CellSize':'0.05','Grid/NormalsSegmentation':'true','Grid/NormalK':'20','Grid/ClusterRadius':'0.1','Grid/MinClusterSize':'10','Grid/MaxGroundAngle':'45','Grid/FlatObstacleDetected':'true','Grid/MaxGroundHeight':'0','Grid/MaxObstacleHeight':'1.2','Grid/RangeMax':'8','Grid/RangeMin':'0.4'}
# YAML parameter file preserves Grid strings exactly.
(OUT/'params.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}));p=subprocess.Popen(['/opt/ros/jazzy/lib/rtabmap_util/obstacles_detection','--ros-args','--params-file',str(OUT/'params.yaml')],stdout=open(OUT/'native.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
result={'parameters':params,'saved_actual_base_transform':{'translation':t.tolist(),'quaternion':quat.tolist()},'scope':'Offline saved cloud only; no hardware/sensors/Nav2/bridge'}
try:
 start=time.monotonic();last=0
 while time.monotonic()-start<12:
  if time.monotonic()-last>1:
   h=Header();h.frame_id='odom';h.stamp=n.get_clock().now().to_msg();pub.publish(create_cloud_xyz32(h,pts));last=time.monotonic()
  rclpy.spin_once(n,timeout_sec=.05)
 result['outputs']={}
 for name,(m,a) in received.items():
  np.save(OUT/(name+'.npy'),a);candidate=(a[:,0]>=1.36)&(a[:,0]<=1.52)&(a[:,1]>=-.13)&(a[:,1]<=.22)&(a[:,2]<.15);z=a[candidate,2];result['outputs'][name]={'frame':m.header.frame_id,'total':len(a),'candidate_low_count':len(z),'candidate_z_range':[float(z.min()),float(z.max())] if len(z) else [],'candidate_centroid':a[candidate].mean(axis=0).tolist() if len(z) else []}
except Exception as e:result['error']=repr(e)
finally:
 p.send_signal(signal.SIGINT)
 try:p.wait(timeout=5)
 except subprocess.TimeoutExpired:p.kill();p.wait()
 result['returncode']=p.returncode;n.destroy_node();rclpy.shutdown();(OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
