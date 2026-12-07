"""Independent rectangle/cell SAT audit of synthetic trajectories on recorded map."""
from pathlib import Path
import json,sys,math
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation')
A=R/'runs/nav17_validated_fix_20261117'
S=R/'runs/nav_review_20261117_11/scenes'
m=json.loads((S/'frames.json').read_text())[0]['topics']['/global_costmap/costmap_raw']
g=np.load(S/m['file']);res=m['resolution'];ox,oy=m['origin'][:2]
for name in sys.argv[1:]:
 p=A/'integration'/name;a=np.array(json.loads((p/'trajectory.json').read_text()))
 collisions=[];hx,hy,cx=.325,.195,-.075
 for t,x,y,yaw,*_ in a:
  c,s=math.cos(yaw),math.sin(yaw);bx=x+cx*c;by=y+cx*s;ex=hx*abs(c)+hy*abs(s);ey=hx*abs(s)+hy*abs(c)
  lo=np.floor([(bx-ex-ox)/res,(by-ey-oy)/res]).astype(int);hi=np.floor([(bx+ex-ox)/res,(by+ey-oy)/res]).astype(int)
  if min(lo)<0 or hi[0]>=g.shape[1] or hi[1]>=g.shape[0]:collisions.append([t,x,y,'outside']);continue
  yy,xx=np.where(g[lo[1]:hi[1]+1,lo[0]:hi[0]+1]>=254);xx=xx+lo[0];yy=yy+lo[1]
  dx=ox+(xx+.5)*res-bx;dy=oy+(yy+.5)*res-by;h=res*.5
  hit=(abs(dx)<=ex+h)&(abs(dy)<=ey+h)&(abs(dx*c+dy*s)<=hx+h*(abs(c)+abs(s)))&(abs(-dx*s+dy*c)<=hy+h*(abs(c)+abs(s)))
  if np.any(hit):collisions.append([t,x,y,int(np.sum(hit))])
 result={'samples':len(a),'static_body_collision_samples':len(collisions),'examples':collisions[:8]}
 (p/'independent_body_check.json').write_text(json.dumps(result,indent=2));print(name,json.dumps(result))
