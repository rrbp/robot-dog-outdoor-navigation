from pathlib import Path
import math,json,time
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/obstacles/resolution_ab')
def collision(grid,res,ox,oy,p):
 x,y,th=p;c,s=math.cos(th),math.sin(th);hx,hy=.325,.195;cx=x-.075*c;cy=y-.075*s;ac,ass=abs(c),abs(s);rx=hx*ac+hy*ass;ry=hx*ass+hy*ac
 x0=math.floor((cx-rx-ox)/res);x1=math.floor((cx+rx-ox)/res);y0=math.floor((cy-ry-oy)/res);y1=math.floor((cy+ry-oy)/res)
 if x0<0 or y0<0 or x1>=grid.shape[1] or y1>=grid.shape[0]:return [[-1,-1]]
 sub=grid[y0:y1+1,x0:x1+1];iy,ix=np.where((sub==254)|(sub==255));wx=ox+(x0+ix+.5)*res-cx;wy=oy+(y0+iy+.5)*res-cy;r=res*.5;proj=r*(ac+ass)
 hit=(abs(wx)<=rx+r)&(abs(wy)<=ry+r)&(abs(wx*c+wy*s)<=hx+proj)&(abs(-wx*s+wy*c)<=hy+proj)
 return np.column_stack([ix[hit]+x0,iy[hit]+y0]).tolist()
results=[];begin=time.monotonic()
for item in json.loads((R/'results.json').read_text()):
 if item['factor']!=3:continue
 tag=str(item['index'])+'_3';p=R/(tag+'.path');a=np.loadtxt(p)[:,:3];a=np.vstack([item['start'],a,item['goal']]);grid=np.fromfile(R/(tag+'.costmap'),np.uint8).reshape(item['shape']);count=0;hits=[];posesteps=0
 for prev,nxt in zip(a,a[1:]):
  delta=nxt-prev;delta[2]=math.remainder(delta[2],2*math.pi);n=max(1,math.ceil(max(np.linalg.norm(delta[:2])/.01,abs(delta[2])/.01)))
  for u in np.linspace(0,1,n+1):
   pose=prev+u*delta;count+=1;h=collision(grid,item['res'],*item['origin'],pose)
   if h:
    posesteps+=1
    if len(hits)<12:hits.append({'pose':pose.tolist(),'cells':h})
 info={'index':item['index'],'poses_checked':count,'collision_poses':posesteps,'first_hits':hits,'exact_start_goal_included':True,'res':item['res'],'shape':item['shape']};results.append(info);print(json.dumps(info),flush=True)
out={'runtime_s':time.monotonic()-begin,'results':results,'total_poses':sum(x['poses_checked'] for x in results),'total_collisions':sum(x['collision_poses'] for x in results)};(R/'independent_sat.json').write_text(json.dumps(out,indent=2));print(json.dumps(out),flush=True)
