from pathlib import Path
import json,math,numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes';frames=json.loads((S/'frames.json').read_text())
def matrix(row):
 M=np.eye(4);M[:3,:3]=Rotation.from_quat(row[7:11]).as_matrix();M[:3,3]=row[4:7];return M
def tf(r,a,b):return matrix(min([x for x in r['transforms'] if x[2:4]==[a,b]],key=lambda x:abs(x[0]-r['target_time'])))
def sat(p,g,m,front=.25,rear=-.40,hy=.195):
 x,y,yaw=p[:3];c,s=math.cos(yaw),math.sin(yaw);hx=(front-rear)/2;cx=(front+rear)/2;x+=cx*c;y+=cx*s;r=m['resolution'];ox,oy=m['origin'][:2];ex=hx*abs(c)+hy*abs(s);ey=hx*abs(s)+hy*abs(c)
 lo=np.floor([(x-ex-ox)/r,(y-ey-oy)/r]).astype(int);hi=np.floor([(x+ex-ox)/r,(y+ey-oy)/r]).astype(int)
 if min(lo)<0 or hi[0]>=g.shape[1] or hi[1]>=g.shape[0]:return ['outside']
 yy,xx=np.where(g[lo[1]:hi[1]+1,lo[0]:hi[0]+1]>=254);xx+=lo[0];yy+=lo[1];dx=ox+(xx+.5)*r-x;dy=oy+(yy+.5)*r-y
 hit=(abs(dx)<=ex+r/2)&(abs(dy)<=ey+r/2)&(abs(dx*c+dy*s)<=hx+r/2*(abs(c)+abs(s)))&(abs(-dx*s+dy*c)<=hy+r/2*(abs(c)+abs(s)))
 return [[int(a),int(b),int(g[b,a])]for a,b in zip(xx[hit],yy[hit])]
def pose(M):return [float(M[0,3]),float(M[1,3]),float(Rotation.from_matrix(M[:3,:3]).as_euler('xyz')[2])]
cases=[]
for r in frames:
 M=tf(r,'map','nav_odom');N=tf(r,'nav_odom','nav_base');start=pose(M@N);r['map_pose']=start;r['nav_pose']=pose(N)
 result={'i':r['index'],'t':r['target_time'],'bj':r['beijing'],'start':start,'maps':{}}
 for name in ['global','local']:
  topic='/'+name+'_costmap/costmap_raw'
  if topic not in r['topics']:continue
  m=r['topics'][topic];g=np.load(S/m['file']);p=start if name=='global' else pose(N)
  hits=sat(p,g,m);angles=[]
  for d in range(-90,91,5):
   z=[p[0],p[1],p[2]+math.radians(d)];angles.append([d,len(sat(z,g,m))])
  result['maps'][name]={'stamp':m['stamp'],'receive':m['receive'],'age':r['target_time']-m['receive'],'exact_body_hit':hits,'angles':angles,'grid_origin':m['origin'],'res':m['resolution']}
  if name=='global':
   near=np.array([math.floor((p[0]-m['origin'][0])/m['resolution'])*m['resolution']+m['origin'][0],math.floor((p[1]-m['origin'][1])/m['resolution'])*m['resolution']+m['origin'][1],p[2]])
   result['maps'][name]['floor_pose']=near.tolist();result['maps'][name]['floor_hit']=sat(near,g,m)
 cases.append(result);print(json.dumps(result),flush=True)
(O/'geometry.json').write_text(json.dumps(cases,indent=2));(S/'frames.json').write_text(json.dumps(frames,indent=2))

import cv2
static=np.flipud(cv2.imread(str(next((R/'maps').glob('1511*/nav_grid.pgm'))),0))
print('STATIC',static[381,87],static.shape,static[379:385,84:92].tolist())
for r in frames:
 m=r['topics'].get('/global_costmap/costmap_raw')
 if not m:continue
 g=np.load(S/m['file']);print('UNPAD',r['index'],sat(r['map_pose'],g,m,.20,-.35,.145))
