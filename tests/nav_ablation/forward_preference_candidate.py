from pathlib import Path
import json,numpy as np
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
d=json.loads((out/'forward_arcs_lattice.json').read_text())
for p in d['primitives']:
    if p['arc_length']>.001 or p['trajectory_length']<1e-6:continue
    xy=np.array(p['poses'][-1][:2]);angle=d['lattice_metadata']['heading_angles'][p['start_angle_index']]
    lateral=abs(-np.sin(angle)*xy[0]+np.cos(angle)*xy[1])
    p['trajectory_length']*=1+4*lateral/np.linalg.norm(xy)
d['lattice_metadata']['lateral_cost_preference']=4.
path=out/'forward_preferred_lattice.json';path.write_text(json.dumps(d))
code=(root/'tests/nav_ablation/full_deployed_arcs.py').read_text().replace("scene=out/'full_deployed_arcs'","scene=out/'full_forward_preferred'")
code=code.replace(str(out/'forward_arcs_lattice.json'),str(path))
(root/'tests/nav_ablation/full_forward_preferred.py').write_text(code)
