import json, math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
R=Path('/home/zhaolab/outdoor_navigation/runs/nav_review_20261117_11')
D=json.loads((R/'start_bias/paths_tf.json').read_text())
S=json.loads((R/'stalls/small_topics.json').read_text())
TF={}
for a in D['/tf']:TF.setdefault((a[2],a[3]),[]).append(a)
def at(rows,t):return rows[max(0,np.searchsorted([v[0] for v in rows],t,side='right')-1)]
def transform(points,parent,child,t):
 a=at(TF[parent,child],t);return Rotation.from_quat(a[7:11]).apply(points)+a[4:7]
P=np.array(D['/plan_smoothed'][0][3]);P1=np.array(D['/plan_smoothed'][1][3])
arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P[:,:2],axis=0),axis=1))]
out={'decisions':[v for v in S['/navigation/path_decision'] if 1794885245<v[0]<1794885262], 'frames':[]}
for folder in ['scenes','events/newpath']:
 for rec in json.loads((R/folder/'frames.json').read_text()):
  if folder=='scenes' and rec['index']>2:continue
  m=rec['topics'].get('/global_costmap/costmap_raw')
  if not m:continue
  a=np.load(R/folder/m['file']);res=m['resolution'];ox,oy=m['origin'][:2]
  ix=np.floor((P[:,0]-ox)/res).astype(int);iy=np.floor((P[:,1]-oy)/res).astype(int);vals=a[iy,ix];mask=vals>=253
  bad=[]
  for j in np.where(mask)[0]:
   xy=[int(ix[j]),int(iy[j])]
   if any(q['cell']==xy for q in bad):continue
   bad.append(dict(index=int(j),arc=float(arc[j]),xy=P[j,:2].tolist(),cell=xy,cost=int(vals[j])))
  terrain={}
  for topic in ['/navigation/terrain_obstacles/rgbd','/navigation/terrain_obstacles/lidar','/navigation/planar_terrain']:
   mm=rec['topics'].get(topic)
   if not mm:continue
   pts=np.load(R/folder/mm['file'])
   if len(pts):pts=transform(pts,'map',mm['frame'],mm['stamp'])
   terrain[topic]=pts
  for b in bad:
   cxy=np.array([ox+(b['cell'][0]+.5)*res,oy+(b['cell'][1]+.5)*res]);b['center']=cxy.tolist()
   b['terrain']={}
   for topic,pts in terrain.items():
    if not len(pts):continue
    hit=(np.floor((pts[:,0]-ox)/res).astype(int)==b['cell'][0])&(np.floor((pts[:,1]-oy)/res).astype(int)==b['cell'][1])
    dist,ii=cKDTree(pts[:,:2]).query(cxy)
    b['terrain'][topic]=dict(same_cell=int(hit.sum()),nearest_m=float(dist),nearest_xyz=pts[ii].tolist())
  ii,jj=np.where(a>=253)
  out['frames'].append(dict(folder=folder,index=rec['index'],target=rec['target_time'],map_time=m['receive'],origin=m['origin'],res=res,bad_path_cells=bad,three_target_cell_costs=[int(a[y,x]) for x,y in [(87,373),(87,372),(87,371)]],nearby_obstacles=int(((ox+jj*res>-7)&(ox+jj*res<3)&(oy+ii*res>-12)&(oy+ii*res<2)).sum())))
tfrows=[v for v in TF['map','odom'] if 1794885244<v[0]<1794885259]
out['tf_map_odom_summary']=dict(samples=len(tfrows),max_abs_component_change=np.ptp(np.array([v[4:] for v in tfrows]),axis=0).tolist())
out['causal_cloud_cells']=[]
ox,oy,res=out['frames'][0]['origin'][0],out['frames'][0]['origin'][1],out['frames'][0]['res']
final=out['frames'][-1]['bad_path_cells']
for snap in json.loads((R/'events/newpath/exact_frames.json').read_text()):
 row=dict(target=snap['target'],sources={})
 for topic,m in snap['clouds'].items():
  pts=np.load(R/'events/newpath'/m['file']);pts=transform(pts,'map',m['frame'],m['stamp']);ii=np.floor((pts[:,0]-ox)/res).astype(int);jj=np.floor((pts[:,1]-oy)/res).astype(int);hits=[]
  for b in final:
   if b['arc']<1:continue
   hit=(ii==b['cell'][0])&(jj==b['cell'][1]);p=pts[hit]
   hits.append(dict(cell=b['cell'],points=len(p),height_range=[float(p[:,2].min()),float(p[:,2].max())] if len(p) else None))
  row['sources'][topic]=dict(receive=m['receive'],stamp=m['stamp'],hits=hits)
 out['causal_cloud_cells'].append(row)
(R/'events/newpath/analysis.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
