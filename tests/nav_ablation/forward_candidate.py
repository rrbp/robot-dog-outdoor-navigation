"""Offline candidate: restore native forward arcs while preserving lateral primitives."""
import json,copy
from pathlib import Path
import numpy as np
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
current=json.loads((root/'application/config/lite3_omni_lattice_30cm.json').read_text())
reference=json.loads((root/'tests/nav_ablation/primitives_reference.json').read_text())
scale=.3/reference['lattice_metadata']['grid_resolution']
added=[]
for p in reference['primitives']:
    poses=np.array(p['poses']);start=reference['lattice_metadata']['heading_angles'][p['start_angle_index']]
    if p['arc_length']<.001:continue
    q=copy.deepcopy(p)
    for key in ('trajectory_radius','trajectory_length','arc_length','straight_length'):q[key]*=scale
    poses[:,:2]*=scale
    # Native sample files are spaced at a cell; interpolate body poses at 3 cm
    # for the existing swept-footprint checker, retaining the same curve/yaw.
    poses=np.vstack(([0.,0.,start],poses));poses[:,2]=np.unwrap(poses[:,2]);dense=[]
    for a,b in zip(poses[:-1],poses[1:]):
        n=max(1,int(np.ceil(np.linalg.norm(b[:2]-a[:2])/.03)),int(np.ceil(abs(b[2]-a[2])/.03)))
        dense.extend(a+(b-a)*i/n for i in range(1,n+1))
    dense=np.array(dense);dense[:,2]%=2*np.pi;q['poses']=dense.tolist();added.append(q)
current['primitives'].extend(added)
current['primitives'].sort(key=lambda p:p['start_angle_index'])
for i,p in enumerate(current['primitives']):p['trajectory_id']=i
current['lattice_metadata']['number_of_trajectories']=len(current['primitives'])
path=out/'forward_arcs_lattice.json';path.write_text(json.dumps(current))
code=(root/'tests/nav_ablation/full_final.py').read_text()
for name,penalty in [('arcs',5.),('arcs_rotation1',1.)]:
    text=code.replace("scene=out/'full_final'",f"scene=out/'full_{name}'")
    insertion="\ncfgpath=Path(profiles['robot_params_file']);cfg=yaml.safe_load(cfgpath.read_text());cfg['planner_server']['ros__parameters']['GridBased'].update(lattice_filepath="+repr(str(path))+",rotation_penalty="+str(penalty)+");cfgpath.write_text(yaml.safe_dump(cfg))\n"
    text=text.replace('rclpy.init();node=',insertion+'rclpy.init();node=')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
print('Native forward arcs added',len(added),'total',len(current['primitives']))
