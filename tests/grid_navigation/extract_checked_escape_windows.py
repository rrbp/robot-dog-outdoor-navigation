import json, math, sys, pathlib, yaml
import numpy as np
from rosbag2_py import SequentialReader, StorageOptions,ConverterOptions,StorageFilter
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message
from datetime import datetime
root=pathlib.Path.cwd()
bag=next(root.glob('runs/web_console/1ecc*/field_*/bag'))
out=pathlib.Path('runs/escape_recovery_1118');out.mkdir(exist_ok=True)
targets=[1794985818.822,1794985828.25,1794985866.77,1794985891.70,1794986049.716,1794986065.731,1794986065.96,1794986072.96,1794986078.15,1794986083.29]
targets=sorted(set(targets+[round(1794986049.0+i*.2,2) for i in range(21)]+[1794986001.25]))
targets=sorted(set(targets+[round(1794986050.95+i*.025,3) for i in range(14)]));original_targets=targets.copy()
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))
poses={}; maps={}; clouds={}; frames={}
from scipy.spatial.transform import Rotation
from collections import deque
hist=deque();odhist=deque()
def transform(src,dst):
 q=deque([(src,np.eye(4))]);seen={src}
 while q:
  name,M=q.popleft()
  if name==dst:return M
  for (a,b),T in frames.items():
   if b==name and a not in seen:seen.add(a);q.append((a,T@M))
   if a==name and b not in seen:seen.add(b);q.append((b,np.linalg.inv(T)@M))
 raise ValueError((src,dst,list(frames)))
from sensor_msgs_py.point_cloud2 import read_points_numpy
topics=['/tf_static','/sensors/lidar/points','/tf','/navigation/odom','/navigation/planar_obstacles','/navigation/planar_terrain']
for g in ('/local_costmap','/global_costmap'):
 topics.extend([g+'/costmap_raw',g+'/costmap_raw_updates'])
def dump(t):
 x,y,a=poses['base']
 mr=poses['mapodom'];c,s=math.cos(mr[2]),math.sin(mr[2])
 selected=[v for v in hist if t-1<=v['t']<=t]
 (out/f'{t:.3f}-visibility.json').write_text(json.dumps({'scans':selected, 'poses':[v for v in odhist if t-1<=v[0]<=t]}))
 if selected:
  item=selected[-1];foot=item['endpoints'];np.save(out/f'{t:.3f}-rays.npy',np.array(foot,dtype='float32'));np.save(out/f'{t:.3f}-origin.npy',item['origin'])
 for k,pts in clouds.items():
  if k=='raw':continue
  if pts is not None:np.save(out/f'{t:.3f}-{k}.npy',pts[np.linalg.norm(pts[:,:2]-[x,y],axis=1)<2])
 for key,(g,ox,oy,r) in maps.items():
  X,Y,A=(x,y,a) if 'local' in key else (mr[0]+x*c-y*s,mr[1]+x*s+y*c,a+mr[2])
  ix,iy=math.floor((X-ox)/r),math.floor((Y-oy)/r);h=int(1.6/r)
  arr=g[iy-h:iy+h+1,ix-h:ix+h+1]
  name=f'{t:.3f}-'+key.split('/')[1]
  with (out/(name+'.grid')).open('w') as f:
   print(arr.shape[1],arr.shape[0],r,ox+(ix-h)*r,oy+(iy-h)*r,X,Y,A,file=f);np.savetxt(f,arr,fmt='%d')
for f in sorted(bag.glob('*.mcap'), key=lambda p:int(p.stem.split('_')[-1])):
 rd=SequentialReader();rd.open(StorageOptions(uri=str(f),storage_id='mcap'),ConverterOptions('cdr','cdr'))
 types={v.name:get_message(v.type) for v in rd.get_all_topics_and_types() if v.name in topics}
 rd.set_filter(StorageFilter(topics=topics))
 while targets and rd.has_next():
  n,b,ts=rd.read_next(); t=ts/1e9
  while targets and t>=targets[0]:
   dump(targets.pop(0))
  if n.startswith('/sensors/') and not any(t-.2<=tm<=t+1.4 for tm in original_targets):continue
  m=deserialize_message(b,types[n])
  if n=='/sensors/lidar/points':
   if not any(t-0.2<=tm<=t+1.4 for tm in original_targets):continue
   rp=read_points_numpy(m,field_names=['x','y','z'],skip_nans=True).reshape(-1,3)
   stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   T=transform('lidar','nav_odom')
   vec=rp@T[:3,:3].T;vec=vec[np.all(np.isfinite(vec),axis=1)&(vec[:,2]<=1e-5)]
   ranges=np.linalg.norm(vec[:,:2],axis=1)
   ang=np.clip(((np.arctan2(vec[:,1],vec[:,0])+np.pi)*180/np.pi).astype(int),0,359)
   idx=np.argsort(ranges)[::-1];bins,idx2=np.unique(ang[idx],return_index=True);xy=vec[idx[idx2],:2]
   hist.append({'t':stamp,'origin':T[:2,3].tolist(),'endpoints':np.column_stack((xy,np.zeros(len(xy)))).tolist()})
   while hist and stamp-hist[0]['t']>1.5:hist.popleft()
  elif n.startswith('/navigation/planar_'):
   assert m.header.frame_id=='nav_odom',m.header.frame_id
   clouds[n.split('/')[-1]]=read_points_numpy(m,field_names=['x','y','z'],skip_nans=True)
  elif n=='/navigation/odom':
   p=m.pose.pose;poses['base']=(p.position.x,p.position.y,yaw(p.orientation));odhist.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,*poses['base'],m.twist.twist.linear.x,m.twist.twist.angular.z]);
   while odhist and t-odhist[0][0]>2: odhist.popleft()
  elif n in ('/tf','/tf_static'):
   for tf in m.transforms:
    V=tf.transform;M=np.eye(4);R=V.rotation;M[:3,:3]=Rotation.from_quat([R.x,R.y,R.z,R.w]).as_matrix();M[:3,3]=[V.translation.x,V.translation.y,V.translation.z];frames[tf.header.frame_id,tf.child_frame_id]=M
    if tf.header.frame_id=='map' and tf.child_frame_id=='nav_odom':
     v=tf.transform;poses['mapodom']=(v.translation.x,v.translation.y,yaw(v.rotation))
  elif n.endswith('_updates'):
   k=n.split('/costmap_raw')[0]
   if k in maps:
    g=maps[k][0];g[m.y:m.y+m.size_y,m.x:m.x+m.size_x]=np.asarray(m.data).reshape(m.size_y,m.size_x)
  else:
   o=m.metadata;maps[n.split('/costmap_raw')[0]]=(np.asarray(m.data).copy().reshape(o.size_y,o.size_x),o.origin.position.x,o.origin.position.y,o.resolution)
 if not targets:break
assert not targets