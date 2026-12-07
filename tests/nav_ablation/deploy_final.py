import hashlib,json
from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');work=root/'tests/nav_ablation';out=root/'runs/nav_ablation_20261114';backup=out/'before_final_config';backup.mkdir(exist_ok=True)
edits={
 'planar_geometry.py':('def __init__(self, velocity_window=0.5):','def __init__(self, velocity_window=0.0):'),
 'planar_navigation.py':("        self.projection = PlanarProjection(self.declare_parameter('velocity_window_s', .2).value)",
 "        # Use current measured velocity for correction; average feedback delayed\n        # recovery in the paired 2026-11-14 ablation. Nav2 still smooths commands.\n        self.projection = PlanarProjection(self.declare_parameter('velocity_window_s', 0.0).value)")}
records=[]
for name,(old,new) in edits.items():
    path=root/'application/outdoor_navigation'/name
    content=path.read_text();expected=(work/(name.removesuffix('.py')+'.before.py')).read_text()
    assert content==expected, f'{name} changed since review; stop before deployment'
    assert content.count(old)==1
    records.append((path,content,content.replace(old,new)))
manifest=[]
for path,old,new in records:
    (backup/path.name).write_bytes(path.read_bytes())
    before=hashlib.sha256(path.read_bytes()).hexdigest();path.write_text(new)
    manifest.append(dict(path=str(path),before_sha256=before,after_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
(out/'deployment.json').write_text(json.dumps(manifest,indent=2))
print(json.dumps(manifest,indent=2))
