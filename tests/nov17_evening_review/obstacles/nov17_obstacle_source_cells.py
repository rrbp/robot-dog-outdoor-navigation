from pathlib import Path
import json,numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes';frames=json.loads((S/'frames.json').read_text());out=[]
for r in frames:
 if r['index']not in [2,4,6,7,8]:continue
 row=dict(index=r['index'],t=r['target_time'],sources={})
 m=r['topics']['/global_costmap/costmap_raw'];ox,oy=m['origin'][:2];res=m['resolution']
 for tp in ['/navigation/planar_terrain','/navigation/planar_obstacles']:
  q=r['topics'][tp];p=np.load(S/q['file']);x=min([x for x in r['transforms']if x[2:4]==['map','nav_odom']],key=lambda x:abs(x[1]-q['stamp']));p=Rotation.from_quat(x[7:11]).apply(p)+x[4:7];cell=np.floor((p[:,:2]-[ox,oy])/res).astype(int)
  selected=p[(cell[:,0]==87)&(cell[:,1]==381)] if r['index']>=6 else p[np.linalg.norm(p[:,:2]-r['map_pose'][:2],axis=1)<.8]
  row['sources'][tp]=dict(points=len(selected),min_xyz=selected.min(0).tolist()if len(selected)else None,max_xyz=selected.max(0).tolist()if len(selected)else None)
 out.append(row)
(O/'source_cells.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
