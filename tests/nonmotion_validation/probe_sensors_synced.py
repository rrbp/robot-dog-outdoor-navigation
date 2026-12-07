"""Bounded real ROS subscription check; metadata only, no sensor recordings."""
import time,json,rclpy
from sensor_msgs.msg import Image,CameraInfo,Imu,PointCloud2
from rclpy.qos import QoSProfile, ReliabilityPolicy
qos_profile_sensor_data = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
rclpy.init();n=rclpy.create_node('nonmotion_sensor_probe');data={}
topics={'/camera/color/image_raw':Image,'/camera/aligned_depth_to_color/image_raw':Image,'/camera/color/camera_info':CameraInfo,'/sensors/imu/data':Imu,'/sensors/lidar/points':PointCloud2}
def cb(t,m):
 s=m.header.stamp.sec*10**9+m.header.stamp.nanosec;r=data.setdefault(t,dict(count=0,first=s,last=s,nonmonotonic=0,frame=m.header.frame_id,type=type(m).__name__))
 if r['count'] and s<=r['last']:r['nonmonotonic']+=1
 r['last']=s;r['count']+=1;r['last_age_s']=(time.time_ns()-s)*1e-9
 if isinstance(m,Image):r.update(width=m.width,height=m.height,encoding=m.encoding,bytes=len(m.data))
 if isinstance(m,CameraInfo):r.update(width=m.width,height=m.height,distortion_model=m.distortion_model,k=list(m.k),d=list(m.d),r=list(m.r),p=list(m.p))
 if isinstance(m,Imu):r.update(gyro=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z],accel=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z])
 if isinstance(m,PointCloud2):r.update(points=m.width*m.height,fields=[dict(name=f.name,datatype=f.datatype,offset=f.offset) for f in m.fields])
subs=[n.create_subscription(c,t,lambda m,t=t:cb(t,m),qos_profile_sensor_data) for t,c in topics.items()];end=time.monotonic()+8
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
for r in data.values():r['stamp_hz']=(r['count']-1)*1e9/(r['last']-r['first']) if r['last']>r['first'] else None
result=dict(window_s=8,subscription_qos='RELIABLE KEEP_LAST depth10',endpoints={t:[dict(node=e.node_name,type=e.topic_type,reliability=str(e.qos_profile.reliability),depth=e.qos_profile.depth) for e in n.get_publishers_info_by_topic(t)] for t in topics},topics=data,missing=[t for t in topics if t not in data]);print(json.dumps(result),flush=True);json.dump(result,open('/home/zhaolab/outdoor_navigation/tests/output/nonmotion_validation/sensors_synced/ros_probe.json','w'),indent=2);n.destroy_node();rclpy.shutdown()