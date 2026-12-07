import subprocess,signal,os,time,json,numpy as np
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
ROOT=Path('/home/zhaolab/outdoor_navigation');O=ROOT/'tests/output/grid_navigation/standing_obstacle/ground_diagnosis';O.mkdir(parents=True,exist_ok=True)
assert not subprocess.run(['pgrep','-af','nonmotion_imu_bridge|nonmotion_lidar_bridge|fastlivo_mapping'],capture_output=True,text=True).stdout
rclpy.init();n=rclpy.create_node('ground_geometry_probe');b=Buffer();l=TransformListener(b,n);latest=[]
n.create_subscription(PointCloud2,'/sensors/lidar/points',lambda m:latest.append(m) or (latest.pop(0) if len(latest)>1 else None),QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE))
def spin(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
p=subprocess.Popen(['ros2','launch',str(ROOT/'application/launch/point_goal_inputs.launch.py')],stdout=open(O/'inputs.log','w'),stderr=subprocess.STDOUT,start_new_session=True);r={}
try:
 spin(18);m=latest[-1];spin(.3);t=b.lookup_transform('odom',m.header.frame_id,Time.from_msg(m.header.stamp),timeout=Duration(seconds=.1));q=t.transform.rotation;v=t.transform.translation;points=read_points_numpy(m,field_names=('x','y','z'),skip_nans=True);points=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(points)+[v.x,v.y,v.z];np.save(O/'full_lidar_odom.npy',points)
 r=dict(frame='odom',source_frame=m.header.frame_id,source_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,transform_translation=[v.x,v.y,v.z],transform_quaternion=[q.x,q.y,q.z,q.w],point_count=len(points));rad=np.linalg.norm(points[:,:2],axis=1)
 r['radial_height_stats']={}
 for lo,hi in [(0,1),(1,2),(2,4),(4,6)]:
  z=points[(rad>=lo)&(rad<hi),2];r['radial_height_stats'][str([lo,hi])]=dict(count=len(z),quantiles=np.quantile(z,[0,.01,.05,.1,.5,.9,1]).tolist())
 cand=points[(rad>.6)&(rad<6)&(points[:,2]>-1)&(points[:,2]<-.15)];r['floor_candidate_count']=len(cand)
 if len(cand)>100:
  rng=np.random.default_rng(42);best=np.zeros(len(cand),bool)
  for i in range(500):
   pp=cand[rng.choice(len(cand),3,replace=False)];normal=np.cross(pp[1]-pp[0],pp[2]-pp[0]);norm=np.linalg.norm(normal)
   if norm<1e-8:continue
   normal/=norm
   if abs(normal[2])<.98:continue
   mask=abs((cand-pp[0])@normal)<.025
   if mask.sum()>best.sum():best=mask
  if best.sum()>50:
   inliers=cand[best];coef=np.linalg.lstsq(np.column_stack([inliers[:,:2],np.ones(len(inliers))]),inliers[:,2],rcond=None)[0];err=inliers[:,2]-np.column_stack([inliers[:,:2],np.ones(len(inliers))])@coef;r['floor_plane']=dict(z_equals_ax_by_c=coef.tolist(),inliers=len(inliers),candidate_fraction=float(best.mean()),residual_quantiles_m=np.quantile(err,[0,.05,.5,.95,1]).tolist(),xy_bounds=[inliers[:,:2].min(axis=0).tolist(),inliers[:,:2].max(axis=0).tolist()])
except Exception as e:r['error']=repr(e)
finally:
 p.send_signal(signal.SIGINT)
 try:p.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 r['launch_returncode']=p.returncode;n.destroy_node();rclpy.shutdown();(O/'result.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))
