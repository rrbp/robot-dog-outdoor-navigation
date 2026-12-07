import json,hashlib,difflib,os
from pathlib import Path
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nav17_validated_fix_20261117/candidate_planner'
records=[]
for f in sorted(O.glob('*_pivot_startonly.result.json')):
 a=json.loads(f.read_text());name=a['case'];prefix=O/(name+'_pivot_startonly')
 if a['outcome'].startswith('RESULT'):
  p=np.loadtxt(prefix.with_suffix('.path'));a['goal_xy_error_m']=float(np.linalg.norm(p[-1,:2]-a['goal'][:2]));a['goal_yaw_error_rad']=float(abs(np.angle(np.exp(1j*(p[-1,2]-a['goal'][2])))))
  ds=np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1);hd=np.arctan2(np.diff(p[:,1]),np.diff(p[:,0]));err=abs(np.angle(np.exp(1j*(hd-p[:-1,2]))));a['moving_heading_error_max_rad']=float(max(err[ds>1e-5],default=0.))
  assert a['goal_xy_error_m']<1e-6 and a['goal_yaw_error_rad']<1e-6
  assert a['native_collision_poses']==0 and a['dense_interpolated_collisions']==0 and a['dense_tangent_collisions']==0
  if name.startswith('second'):
   b=np.loadtxt(O/(name+'_baseline.path'));a['identical_to_baseline']=bool(np.array_equal(p,b));assert a['identical_to_baseline']
 records.append(a)
(O/'final_results.json').write_text(json.dumps(records,indent=2))
files=['include/nav2_smac_planner/node_lattice.hpp','src/node_lattice.cpp','include/nav2_smac_planner/analytic_expansion.hpp','src/analytic_expansion.cpp','include/nav2_smac_planner/types.hpp','include/nav2_smac_planner/utils.hpp','src/smac_planner_lattice.cpp']
base=R/'third_party/navigation2_1_3_13/nav2_smac_planner';candidate=O/'source/nav2_smac_planner';sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();delta=[]
manifest={'upstream':json.loads((R/'patches/smac_source.json').read_text()),'baseline_source':str(base),'candidate_source':str(candidate),'files':[],'existing_patches':[],'overlay':str(O/'smac_startonly_install')}
for f in files:
 a,b=base/f,candidate/f;delta.extend(difflib.unified_diff(a.read_text().splitlines(True),b.read_text().splitlines(True),'a/'+f,'b/'+f));manifest['files'].append({'path':f,'baseline_sha256':sha(a),'candidate_sha256':sha(b)})
for f in ['smac_source.json','smac_continuous_footprint.patch','smac_transition_validity.patch']:
 p=R/'patches'/f;manifest['existing_patches'].append({'path':str(p),'sha256':sha(p)})
manifest['libraries']=[{'path':str(p),'sha256':sha(p)}for p in (O/'smac_startonly_install/lib').glob('libnav2_smac_planner*.so')]
(O/'smac_forward_direct_delta.patch').write_text(''.join(delta));(O/'smac_forward_direct_manifest.json').write_text(json.dumps(manifest,indent=2));os.sync()
print('cases',len(records),'success',sum(x['outcome'].startswith('RESULT')for x in records),'expected_failed',sum(x['outcome'].startswith('FAILED')for x in records),'delta_lines',len(delta))
for a in records:
 if a['case'].startswith(('first','second','near')):print(a['case'],a.get('moving_heading_error_max_rad'),a.get('goal_xy_error_m'),a.get('identical_to_baseline'))
