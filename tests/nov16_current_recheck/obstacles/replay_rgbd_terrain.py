"""Decode the real bag without ROS publishers, then exercise production fusion."""
import json,time
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.spatial import cKDTree
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2
from outdoor_navigation.terrain_fusion import depth_points,TerrainMemory

base=Path('/home/zhaolab/outdoor_navigation')
bag=base/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4/field_c59447c65f6c4c718a65fd40315f0ff0/bag'
out=base/'runs/nov16_current_recheck_20261117/obstacles/rgbd_replay';out.mkdir(parents=True,exist_ok=True)
manifest=json.load(open('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/obstacles/inputs/manifest.json'));static=json.load(open('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/obstacles/inputs/static.json'))
transforms={}
for key,rows in manifest['tf'].items():
    a=np.asarray(rows);a=a[np.argsort(a[:,0])];_,idx=np.unique(a[:,0],return_index=True);a=a[idx]
    transforms[key]=(a[:,0],a[:,1:4],Rotation.from_quat(a[:,4:8]))
def tf(key,t):
    if key in static:
        v=static[key];return Rotation.from_quat(v[3:]),np.asarray(v[:3])
    ts,p,r=transforms[key];assert ts[0]<=t<=ts[-1]
    return Slerp(ts,r)(t),np.array([np.interp(t,ts,p[:,j]) for j in range(3)])
def world(points,frame,t):
    r,o=tf('odom|base_link',t);rr,oo=tf('base_link|'+frame,t)
    return r.apply(rr.apply(points)+oo)+o
curb=np.load('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/obstacles/inputs/curb_rgb_odom.npy')
dense=np.concatenate([np.linspace(a,b,60) for a,b in zip(curb[:-1],curb[1:])]);tree=cKDTree(dense[:,:2])
def curb_cells(memory):
    p=np.asarray([[(x+.5)*.05,(y+.5)*.05,z]for(x,y),z in memory.cells().items()]).reshape(-1,3)
    if not len(p):return 0
    d,i=tree.query(p[:,:2]);return int(np.sum((d<.2)&(abs(p[:,2]-dense[i,2])<.2)))
info=manifest['camera_info'];info=NS(**{k:v for k,v in info.items() if k!='frame'},header=NS(frame_id=info['frame']))
memory=TerrainMemory();baseline=TerrainMemory();events=[];snapshots=[];start=1794835630.;end=1794835666.4
topics=['/sensors/lidar/points','/camera/aligned_depth_to_color/image_raw']
for index in range(39,46):
    reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(bag/f'bag_{index}.mcap'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while reader.has_next():
        topic,data,ns=reader.read_next();t=ns/1e9
        if not(start<=t<=end):continue
        m=deserialize_message(data,types[topic]);stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        origin=world(np.zeros((1,3)),'lidar',stamp)[0];started=time.perf_counter()
        source='rgbd' if topic==topics[1] else 'lidar'
        points=depth_points(m,info,2) if source=='rgbd' else point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
        points=world(points,m.header.frame_id,stamp);result=memory.observe(source,points,origin)
        elapsed=(time.perf_counter()-started)*1000
        if source=='lidar':baseline.observe(source,points,origin)
        event=dict(t=t,stamp=stamp,source=source,processing_ms=elapsed,curb_cells=curb_cells(memory),baseline_curb_cells=curb_cells(baseline),**result);events.append(event)
        if not snapshots or t-snapshots[-1]['t']>=.25:
            name=f'terrain_{len(snapshots):04}.npy';np.save(out/name,memory.points());snapshots.append(dict(t=t,stamp=stamp,file=name,curb_cells=event['curb_cells'],lidar_origin=origin.tolist()))
    print('read',index,'events',len(events),flush=True)
(out/'events.json').write_text(json.dumps(events,indent=2));(out/'snapshots.json').write_text(json.dumps(snapshots,indent=2))
np.save(out/'final_terrain.npy',memory.points());np.save(out/'baseline_final_terrain.npy',baseline.points())
report=dict(production_module=__import__('outdoor_navigation.terrain_fusion',fromlist=['x']).__file__,events=len(events),first_curb_time=next(x['t'] for x in events if x['curb_cells']),final_curb_cells=curb_cells(memory),baseline_final_curb_cells=curb_cells(baseline),max_curb_cells=max(x['curb_cells']for x in events))
for name in ('lidar','rgbd'):
    v=[x['processing_ms']for x in events if x['source']==name];report[name+'_processing_ms_p50_p95_max']=np.quantile(v,[.5,.95,1.]).tolist()
assert report['baseline_final_curb_cells']==0 and report['final_curb_cells']>0
(out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
