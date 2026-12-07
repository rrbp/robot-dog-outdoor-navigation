import math,json
from pathlib import Path
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_planner')
p=np.loadtxt(R/'analytic_curve_dubins_long.path');res=.3
def line(a,b):
 x,y=map(int,a);x1,y1=map(int,b);dx=abs(x1-x);sx=1 if x<x1 else -1;dy=-abs(y1-y);sy=1 if y<y1 else -1;err=dx+dy;out=set()
 while True:
  out.add((x,y))
  if x==x1 and y==y1:break
  e=2*err
  if e>=dy:err+=dy;x+=sx
  if e<=dx:err+=dx;y+=sy
 return out
def cells(x,y,a):
 corners=np.array([[.25,.195],[.25,-.195],[-.4,-.195],[-.4,.195]]);c,s=math.cos(a),math.sin(a);q=corners@np.array([[c,s],[-s,c]])+[x,y];q=np.floor(q/res).astype(int);out={(int(x/res),int(y/res))}
 for a,b in zip(q,np.roll(q,-1,axis=0)):out|=line(a,b)
 return out
coarse=set()
for x,y,a,_ in p:coarse|=cells(x,y,a)
found={}
for i,(a,b)in enumerate(zip(p,p[1:])):
 d=np.linalg.norm(b[:2]-a[:2]);n=max(1,int(np.ceil(d/.025)));th=math.atan2(b[1]-a[1],b[0]-a[0])
 if d<1e-5:continue
 for u in np.linspace(0,1,n+1):
  xy=a[:2]*(1-u)+b[:2]*u
  for cell in cells(*xy,th)-coarse:
   if i>2 and i<len(p)-5:found.setdefault(cell,(i,xy.tolist(),th))
items=list(found.items());print('candidate blind cells',len(items));records=[]
for index,(cell,evidence)in enumerate(items[:12]):
 g=np.zeros((100,100),np.uint8);g[[0,-1],:]=254;g[:,[0,-1]]=254;g[cell[1],cell[0]]=254
 np.savez(R/f'analytic_thin{index:02d}.npz',grid=g,start=[6.,6.,0.],goal=[24.,21.,math.pi/2]);records.append(dict(case=f'analytic_thin{index:02d}',cell=cell,center=[(cell[0]+.5)*res,(cell[1]+.5)*res],segment=evidence[0],robot=evidence[1],tangent=evidence[2]))
(R/'thin_cases.json').write_text(json.dumps(records,indent=2));print(','.join(x['case']for x in records))
