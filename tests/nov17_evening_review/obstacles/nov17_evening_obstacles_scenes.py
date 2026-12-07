"""Decode selected recorded sensor frames only; no ROS nodes or publishers."""
from pathlib import Path
import json
import datetime
import numpy as np
import yaml
import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

ROOT=Path('/home/zhaolab/outdoor_navigation')
RUN=ROOT/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c'
bags=[RUN/'field_c5727502edc94741bd7da65e23616236/bag',RUN/'field_6b7a86af3a544a878b2855d80b313f8f/bag']
OUT=ROOT/'runs/nov17_evening_review_20261117/obstacles/scenes'
OUT.mkdir(parents=True,exist_ok=True)

times=[1794907742.,1794907744.,1794907746.30,1794907756.49,1794907780.36,1794908033.42,1794908056.30,1794908064.58,1794908123.65]
topics=['/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw','/camera/color/camera_info',
        '/sensors/lidar/points','/navigation/terrain_obstacles/rgbd','/navigation/terrain_obstacles/lidar',
        '/local_costmap/costmap_raw','/global_costmap/costmap_raw',
        '/navigation/planar_terrain','/navigation/planar_obstacles','/navigation/planar_clearing','/tf','/tf_static','/plan','/plan_smoothed','/navigation/controller_reference']
result=[]
for number,t in enumerate(times):
    BAG=bags[0] if number<5 else bags[1]
    meta=yaml.safe_load((BAG/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    transforms=[]
    candidates=[f for f in meta['files'] if f['starting_time']['nanoseconds_since_epoch']/1e9<=t+.7 and
                (f['starting_time']['nanoseconds_since_epoch']+f['duration']['nanoseconds'])/1e9>=t-2.1]
    found={}
    for file in candidates:
        r=rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(BAG/file['path']),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
        types={x.name:get_message(x.type) for x in r.get_all_topics_and_types() if x.name in topics}
        r.set_filter(rosbag2_py.StorageFilter(topics=topics)); r.seek(int((t-2.1)*1e9))
        while r.has_next():
            topic,data,ns=r.read_next()
            if ns/1e9>t+.7:break
            if topic in ['/tf','/tf_static']:
                tm=deserialize_message(data,types[topic])
                for tr in tm.transforms:
                    q=tr.transform.rotation;v=tr.transform.translation
                    transforms.append([ns/1e9,tr.header.stamp.sec+tr.header.stamp.nanosec/1e9,tr.header.frame_id,tr.child_frame_id,v.x,v.y,v.z,q.x,q.y,q.z,q.w])
                continue
            if topic.endswith('costmap_raw'):
                if ns/1e9>t:continue
                if topic in found and found[topic][0]>ns/1e9:continue
            elif topic in found and abs(found[topic][0]-t)<=abs(ns/1e9-t):continue
            found[topic]=(ns/1e9,deserialize_message(data,types[topic]))
    record=dict(index=number,target_time=t,beijing=datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat(),topics={},transforms=transforms,bag=str(BAG))
    for topic,(recv,m) in found.items():
        name=topic.strip('/').replace('/','_')
        info=dict(receive=recv)
        if hasattr(m,'header'):
            info.update(stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,frame=m.header.frame_id)
        if topic.endswith('image_raw'):
            info.update(encoding=m.encoding,width=m.width,height=m.height)
            raw=bytes(m.data)
            if topic=='/camera/color/image_raw':
                assert m.encoding in ('rgb8','bgr8')
                a=np.frombuffer(raw,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
                if m.encoding=='rgb8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
                path=OUT/f'{number:02d}_rgb.jpg'; cv2.imwrite(str(path),a,[cv2.IMWRITE_JPEG_QUALITY,95])
            else:
                dtype={'16UC1':np.uint16,'32FC1':np.float32}[m.encoding]
                a=np.frombuffer(raw,dtype).reshape(m.height,m.step//np.dtype(dtype).itemsize)[:,:m.width]
                path=OUT/f'{number:02d}_depth.npy';np.save(path,a)
            info['file']=path.name
        elif topic in ['/plan','/plan_smoothed','/navigation/controller_reference']:
            a=np.array([[x.pose.position.x,x.pose.position.y,x.pose.orientation.z,x.pose.orientation.w] for x in m.poses]);path=OUT/f'{number:02d}_{name}.npy';np.save(path,a);info['file']=path.name
        elif topic.endswith('camera_info'):
            info.update(k=list(m.k),d=list(m.d),width=m.width,height=m.height)
        elif topic.endswith('costmap_raw'):
            q=m.metadata
            info.update(resolution=q.resolution,width=q.size_x,height=q.size_y,
                        origin=[q.origin.position.x,q.origin.position.y,q.origin.position.z],orientation=[q.origin.orientation.x,q.origin.orientation.y,q.origin.orientation.z,q.origin.orientation.w])
            path=OUT/f'{number:02d}_{name}.npy';np.save(path,np.asarray(m.data,np.uint8).reshape(q.size_y,q.size_x));info['file']=path.name
        else:
            p=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
            path=OUT/f'{number:02d}_{name}.npy';np.save(path,p);info.update(file=path.name,points=len(p))
        record['topics'][topic]=info
    result.append(record)
    print(record['beijing'],len(found),flush=True)
(OUT/'frames.json').write_text(json.dumps(result,indent=2))
# Contact sheet of unmodified frames with time labels in a separate band.
tiles=[]
for r in result:
    m=r['topics'].get('/camera/color/image_raw')
    if not m:continue
    frame=cv2.imread(str(OUT/m['file'])); thumb=cv2.resize(frame,(480,270))
    tile=np.full((305,480,3),255,np.uint8);tile[35:]=thumb
    cv2.putText(tile,f"{r['index']:02d}  {r['beijing'][11:19]}",(10,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,0),1)
    tiles.append(tile)
while len(tiles)%3:tiles.append(np.full_like(tiles[0],255))
sheet=np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)])
cv2.imwrite(str(OUT/'rgb_contact.jpg'),sheet,[cv2.IMWRITE_JPEG_QUALITY,95])
print('OUTPUT',OUT,flush=True)
