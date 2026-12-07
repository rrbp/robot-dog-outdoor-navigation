"""Independent SAT check of the final planner's 60m fixture artifacts."""
import json,math,hashlib
from pathlib import Path
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation');B=R/'runs/nav17_validated_fix_20261117';O=B/'planner_review';tag='pivot_final';res=.3
items=json.loads((O/f'{tag}_wide_results.json').read_text())
def sat(x,y,h,cx,cy):
 c,s=math.cos(h),math.sin(h);a=np.array([[x+c*u-s*v,y+s*u+c*v] for u,v in [(-.4,-.195),(.25,-.195),(.25,.195),(-.4,.195)]])
 b=np.array([[cx*res,cy*res],[(cx+1)*res,cy*res],[(cx+1)*res,(cy+1)*res],[cx*res,(cy+1)*res]])
 for ax in [np.array([1.,0.]),np.array([0.,1.]),np.array([c,s]),np.array([-s,c])]:
  p=a@ax;q=b@ax
  if p.max()<q.min()-1e-9 or q.max()<p.min()-1e-9:return False
 return True
review=[]
for v in items:
 name=v['case'];version=v['version'];f=O/f'{tag}_{name}_{version}.path'
 if not f.exists():continue
 p=np.loadtxt(f,ndmin=2);g=np.fromfile(O/f'{tag}_{name}_{version}.costmap',np.uint8).reshape(200,200);bad=[];samples=0
 for a,b in zip(p[:-1],p[1:]):
  d=np.linalg.norm(b[:2]-a[:2]);dh=math.remainder(b[2]-a[2],math.tau);n=max(1,math.ceil(max(d/.01,abs(dh)/.01)))
  for j in range(n+1):
   u=j/n;x,y=a[:2]+u*(b[:2]-a[:2]);h=a[2]+u*dh;samples+=1
   ix,iy=int(x/res),int(y/res)
   for cy in range(max(0,iy-3),min(200,iy+4)):
    for cx in range(max(0,ix-3),min(200,ix+4)):
     if g[cy,cx]>=254 and sat(x,y,h,cx,cy):bad.append([float(x),float(y),float(h),cx,cy])
 other=O/f'{tag}_{name}_baseline.path'
 review.append(dict(case=name,version=version,sat_samples=samples,sat_hits=len(bad),first_hits=bad[:3],exact_baseline_path=bool(np.array_equal(p,np.loadtxt(other,ndmin=2)))))
src=B/'candidate_planner/source/nav2_smac_planner';old=R/'third_party/navigation2_1_3_13/nav2_smac_planner';changes=[]
for f in src.rglob('*'):
 if not f.is_file() or not f.suffix in ('.hpp','.cpp'):continue
 rel=f.relative_to(src);base=old/rel
 if not base.exists() or f.read_bytes()!=base.read_bytes():changes.append(dict(path=str(rel),sha256=hashlib.sha256(f.read_bytes()).hexdigest(),baseline_sha256=hashlib.sha256(base.read_bytes()).hexdigest() if base.exists() else None))
binary=B/'candidate_planner/native_startonly_build/planner_native';library=B/'candidate_planner/smac_startonly_install/lib/libnav2_smac_planner.so'
out=dict(check='Independent rectangle/cell SAT; 1cm and 0.01rad samples; 60m open map',footprint=[-.4,.25,-.195,.195],cases=review,changed_sources=changes,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),library_sha256=hashlib.sha256(library.read_bytes()).hexdigest(),library_resolved=str(library.resolve()))
(O/'FINAL_REVIEW.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
