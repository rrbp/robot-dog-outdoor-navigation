import json,shutil,hashlib,subprocess,difflib
from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114';backup=out/'baseline_smac_libraries';backup.mkdir(exist_ok=True)
records=[]
for p in (root/'install/nav2_smac_planner/lib').glob('libnav2_smac_planner*.so'):
    assert not (backup/p.name).exists()
    shutil.copy2(p,backup/p.name);records.append(dict(path=str(p),before=hashlib.sha256(p.read_bytes()).hexdigest()))
subprocess.run(['cmake','--install',str(root/'build/nav2_smac_planner')],check=True,stdout=(out/'smac_install.log').open('w'))
for r in records:r['after']=hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()
(out/'smac_deployment.json').write_text(json.dumps(records,indent=2))
p=root/'third_party/navigation2_1_3_13/nav2_smac_planner/src/node_lattice.cpp'
delta=''.join(difflib.unified_diff((out/'node_lattice.before.cpp').read_text().splitlines(keepends=True),p.read_text().splitlines(keepends=True),fromfile='a/src/node_lattice.cpp',tofile='b/src/node_lattice.cpp'))
(root/'patches/smac_transition_validity.patch').write_text(delta)
meta=root/'patches/smac_source.json';data=json.loads(meta.read_text());data['patches_in_order']=[data['patch'],'smac_transition_validity.patch'];meta.write_text(json.dumps(data,indent=2)+'\n')
for original,name in [('arcs','deployed_arcs'),('arcs_rotation1','deployed_arcs_rotation1')]:
    code=(root/f'tests/nav_ablation/full_{original}.py').read_text().replace(f"scene=out/'full_{original}'",f"scene=out/'full_{name}'")
    (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
print(json.dumps(records,indent=2))
