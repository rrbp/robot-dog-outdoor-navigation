"""Recorded world observations for isolated no-strafe counterfactuals."""
import json, hashlib, shutil
from pathlib import Path
from datetime import datetime,timezone,timedelta
import numpy as np,yaml
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
root=Path('/home/zhaolab/outdoor_navigation');audit=root/'runs/nov14_field_audit';out=root/'runs/history_no_strafe_20261114';out.mkdir(exist_ok=True)
for case in (5,1):
 target=out/f'case_{case}';target.mkdir(exist_ok=True)
 d=json.loads((audit/f'{case}.json').read_text());p=d['/plan_smoothed'][0];t0=p[0]
 track=np.load(audit/f'{case}_track.npy');r=track[max(0,np.searchsorted(track[:,0],t0,side='right')-1)]
 start=[*r[2:4],R.from_quat(r[5:9]).as_euler('xyz')[2]]
 g=p[3][-1];goal=[*g[:2],R.from_quat(g[3:]).as_euler('xyz')[2]]
 motion=np.load(audit/f'{case}_motion.npy');duration=float(motion[-1,0]-t0)
 # Do not extend the short curb run beyond the recorded active-motion window.
 limit=duration if case==5 else duration+10
 tf=[x for x in d['/tf'] if x[2:4]==['map','odom']];od=d['/lio/odom'];static={x[3]:x[4] for x in d['/tf_static']}
 def before(rows,t):return rows[max(0,np.searchsorted([r[1] for r in rows],t,side='right')-1)]
 bag=rosbag2_py.SequentialReader();bag.open(rosbag2_py.StorageOptions(uri=str(root/d['source']),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'));bag.set_filter(rosbag2_py.StorageFilter(topics=['/navigation/obstacles']))
 arrays={};times=[];sourcetimes=[];last=-1e9
 while bag.has_next():
  _,raw,ns=bag.read_next();received=ns/1e9-d['epoch']
  if received<t0-1 or received>t0+limit or received-last<.19:continue
  last=received;m=deserialize_message(raw,PointCloud2);stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9-d['epoch']
  pts=read_points_numpy(m,field_names=['x','y','z'],skip_nans=True).reshape(-1,3).astype(float)
  mt=before(tf,stamp)[4];mr=R.from_quat(mt[3:]);o=before(od,stamp)[4];orr=R.from_quat(o[3:])
  if m.header.frame_id=='lidar':
   ex=static['lidar'];pts=R.from_quat(ex[3:]).apply(pts)+ex[:3];pts=orr.apply(pts)+o[:3];pts=mr.apply(pts)+mt[:3]
  elif m.header.frame_id=='base_link':pts=mr.apply(orr.apply(pts)+o[:3])+mt[:3]
  elif m.header.frame_id=='odom':pts=mr.apply(pts)+mt[:3]
  else:assert m.header.frame_id=='map',m.header.frame_id
  body=mr.apply(o[:3])+mt[:3];pts=pts[np.linalg.norm(pts[:,:2]-body[:2],axis=1)<12]
  # The input has already been classified. Preserve its XY world geometry;
  # project to the flat simulator, never move it with the simulated robot.
  pts[:,2]=0
  arrays[f'p{len(times)}']=pts.astype(np.float32);times.append(received-t0);sourcetimes.append(stamp)
 np.savez_compressed(target/'observations.npz',times=times,source_times=sourcetimes,**arrays)
 z=np.load(audit/f'{case}.npz');ms=d['/global_costmap/costmap_raw'];selected=[];last=-1e9
 initial=max(0,np.searchsorted([m[0] for m in ms],t0,side='right')-1)
 for m in ms[initial:]:
  if m[0]>t0+limit:break
  if m[0]-last<.95:continue
  selected.append(m);last=m[0]
 # Remove historical inflation values; preserve occupied/unknown cells and
 # let the current Nav2 inflation layer recreate robot-dependent costs.
 np.savez_compressed(target/'recorded_maps.npz',times=[m[0]-t0 for m in selected],resolution=selected[0][3],origin=selected[0][4][:2],**{f'm{i}':np.where(z[m[-1]]==255,-1,np.where(z[m[-1]]==254,100,0)).astype(np.int8) for i,m in enumerate(selected)})
 np.save(target/'recorded_track.npy',track[(track[:,0]>=t0)&(track[:,0]<=t0+duration)])
 np.save(target/'recorded_path.npy',np.array(p[3]))
 np.save(target/'recorded_motion.npy',motion)
 mapdir=root/'maps/lite3_480s_stride4';ym=yaml.safe_load((mapdir/'nav_grid.yaml').read_text());image=(mapdir/ym['image']).resolve()
 shutil.copyfile(image,target/'grid.pgm');ym['image']='grid.pgm';(target/'grid.yaml').write_text(yaml.safe_dump(ym))
 (target/'map_meta.yaml').write_text(yaml.safe_dump(dict(nav_grid='grid.yaml',frame='map')))
 meta=dict(case=case,source=d['source'],epoch=d['epoch'],recorded_start_offset=t0,recorded_start_local=datetime.fromtimestamp(d['epoch']+t0,timezone(timedelta(hours=8))).isoformat(),start=start,goal=goal,recorded_motion_duration=duration,simulation_limit=limit,observations=len(times),map_source=str(image),map_sha256=hashlib.sha256(image.read_bytes()).hexdigest(),obstacle_mode='recorded classified obstacles transformed through source-time full 3D TF into fixed world XY, replayed by relative receive time; no new viewpoint synthesis',missing_raw_lidar=True,body_response_tau=[.2,.35,.2])
 (target/'input.json').write_text(json.dumps(meta,indent=2));print(meta,flush=True)
