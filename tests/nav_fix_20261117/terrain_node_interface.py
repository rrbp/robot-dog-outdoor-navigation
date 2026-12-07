"""Exercise production ROS depth subscription/TF/fusion; static offline fixture."""
import os,json,time,threading,subprocess,signal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.spatial import cKDTree
assert os.environ['ROS_DOMAIN_ID']=='145' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo,Image,PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32,read_points_numpy
from std_msgs.msg import Header,String
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

root=Path('/tmp/recheck_curb');out=Path('/home/zhaolab/outdoor_navigation/runs/nav_fix_20261117/terrain_node_interface');out.mkdir(parents=True,exist_ok=True)
manifest=json.load(open(root/'manifest.json'));static=json.load(open(root/'static.json'))
depths=json.load(open(root/'depth_manifest.json'));depth=min(depths,key=lambda x:abs(x['t']-1794835664));a=np.load(root/depth['file']).astype('<f4')
rows=np.array(manifest['tf']['odom|base_link']);rows=rows[np.argsort(rows[:,0])];_,ii=np.unique(rows[:,0],return_index=True);rows=rows[ii]
t=depth['stamp'];r=Slerp(rows[:,0],Rotation.from_quat(rows[:,4:8]))(t);origin=np.array([np.interp(t,rows[:,0],rows[:,j])for j in range(1,4)])
curb=np.load(root/'curb_rgb_odom.npy');dense=np.concatenate([np.linspace(p,q,60)for p,q in zip(curb[:-1],curb[1:])]);tree=cKDTree(dense[:,:2])
rclpy.init();node=Node('offline_depth_fixture');tf=StaticTransformBroadcaster(node)
log=(out/'node.log').open('w');proc=subprocess.Popen(['python3','-c','from outdoor_navigation.terrain_obstacles import main; main()'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
transforms=[]
for frame in ('lidar','camera_color_optical_frame'):
    v=static['base_link|'+frame];o=r.apply(v[:3])+origin;rr=r*Rotation.from_quat(v[3:]);q=rr.as_quat()
    tr=TransformStamped();tr.header.frame_id='odom';tr.child_frame_id=frame;tr.header.stamp=node.get_clock().now().to_msg();tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z=map(float,o);tr.transform.rotation.x,tr.transform.rotation.y,tr.transform.rotation.z,tr.transform.rotation.w=map(float,q);transforms.append(tr)
tf.sendTransform(transforms)
depth_pub=node.create_publisher(Image,'/camera/aligned_depth_to_color/image_raw',qos_profile_sensor_data)
info_pub=node.create_publisher(CameraInfo,'/camera/color/camera_info',qos_profile_sensor_data);lidar_pub=node.create_publisher(PointCloud2,'/sensors/lidar/points',qos_profile_sensor_data)
observations=[];diagnostics=[];mode='malformed';published=[]
def receive(m):
    p=read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
    n=0
    if len(p):
        distance,idx=tree.query(p[:,:2]);n=int(np.sum((distance<.2)&(abs(p[:,2]-dense[idx,2])<.2)))
    observations.append(dict(t=time.monotonic(),stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,curb_points=n,total_points=len(p),frame=m.header.frame_id))
node.create_subscription(PointCloud2,'/navigation/terrain_obstacles',receive,20)
node.create_subscription(String,'/navigation/terrain_diagnostics',lambda m:diagnostics.append(json.loads(m.data)),20)
def publish_depth():
    stamp=node.get_clock().now().to_msg();info=CameraInfo();info.header=Header(stamp=stamp,frame_id='camera_color_optical_frame');info.width=a.shape[1];info.height=a.shape[0];info.k=manifest['camera_info']['k'];info_pub.publish(info)
    m=Image();m.header=info.header;m.width=info.width;m.height=info.height;m.encoding='32FC1';m.step=m.width*4;m.data=(a if mode=='depth' else np.full_like(a,np.nan)).tobytes()
    if mode=='malformed':m.encoding='8UC1'
    depth_pub.publish(m);published.append(stamp.sec+stamp.nanosec/1e9)
def publish_empty_lidar():
    stamp=node.get_clock().now().to_msg();lidar_pub.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),np.empty((0,3),np.float32)))
node.create_timer(1/15,publish_depth);node.create_timer(.1,publish_empty_lidar)
executor=SingleThreadedExecutor();executor.add_node(node);thread=threading.Thread(target=executor.spin);thread.start();report={}
try:
    time.sleep(2)
    report['malformed_frames_rejected']=sum(x.get('status')=='rejected_frame'for x in diagnostics)
    assert report['malformed_frames_rejected']>0 and proc.poll() is None
    mode='depth'
    time.sleep(6);assert observations
    report['depth_stage_curb_points']=observations[-1]['curb_points'];assert report['depth_stage_curb_points']>0
    mode='invalid_depth';time.sleep(2)
    report['invalid_depth_and_blind_lidar_curb_points']=observations[-1]['curb_points'];assert report['invalid_depth_and_blind_lidar_curb_points']>0
    report['messages']=len(observations);report['depth_processed']=sum(x['source']=='rgbd'and x.get('status')=='processed'for x in diagnostics)
    report['depth_published']=len(published);report['sensor_depth_hz']=(len(published)-1)/(published[-1]-published[0])
    report['source_frame']=observations[-1]['frame'];assert report['source_frame']=='odom'
    rgbd=[x for x in diagnostics if x['source']=='rgbd'and x.get('status')=='processed'];assert rgbd
    report['all_depth_stamps_preserved']=all(any(abs(x['source_stamp']-p)<1e-6 for p in published)for x in rgbd);assert report['all_depth_stamps_preserved']
    report['rgbd_processing_ms_p50_p95']=np.quantile([x['processing_ms']for x in rgbd],[.5,.95]).tolist()
finally:
    (out/'report.json').write_text(json.dumps(report,indent=2));(out/'diagnostics.json').write_text(json.dumps(diagnostics));print(json.dumps(report,indent=2))
    os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=8);log.close()
    executor.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
