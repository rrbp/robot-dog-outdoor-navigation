"""Package only the isolated Smac candidate; does not install into production."""
import difflib,hashlib,json
from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nav17_validated_fix_20261117/candidate_planner'
base=R/'third_party/navigation2_1_3_13/nav2_smac_planner';candidate=O/'source/nav2_smac_planner'
files=['include/nav2_smac_planner/node_lattice.hpp','src/node_lattice.cpp','include/nav2_smac_planner/analytic_expansion.hpp','src/analytic_expansion.cpp']
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
manifest={'baseline_source':str(base),'candidate_source':str(candidate),'package_version':(base/'package.xml').read_text(),'delta_files':[],'overlay_prefix':str(O/'smac_install'),'original_patch_files':[]}
patch=[]
for f in files:
 a=base/f;b=candidate/f;patch.extend(difflib.unified_diff(a.read_text().splitlines(True),b.read_text().splitlines(True),'a/'+f,'b/'+f))
 manifest['delta_files'].append({'file':f,'baseline_sha256':sha(a),'candidate_sha256':sha(b)})
for name in ['smac_source.json','smac_continuous_footprint.patch']:
 p=R/'patches'/name
 if p.exists():manifest['original_patch_files'].append({'file':str(p),'sha256':sha(p)})
manifest['libraries']=[{'file':str(p),'sha256':sha(p)}for p in (O/'smac_install/lib').glob('libnav2_smac_planner*.so')]
(O/'smac_dense_analytic_delta.patch').write_text(''.join(patch));(O/'smac_dense_analytic_manifest.json').write_text(json.dumps(manifest,indent=2))
print(json.dumps({'delta_lines':len(patch),'libraries':len(manifest['libraries'])}))
