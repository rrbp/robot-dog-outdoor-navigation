import json,os,subprocess
from pathlib import Path
import numpy as np,yaml
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114';scene=out/'full_arcs'
grid=np.load(scene/'costmap.npy');meta=json.loads((scene/'costmap_meta.json').read_text())
params=yaml.safe_load((scene/'nav2_lite3_field.yaml').read_text())['planner_server']['ros__parameters']
cm={'global_frame':'map','robot_base_frame':'nav_base','rolling_window':False,'plugins':['inflation_layer'],
    'footprint':'[[0.36,0.22],[0.36,-0.22],[-0.36,-0.22],[-0.36,0.22]]','footprint_padding':.05,
    'resolution':.3,'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':.6}
config=out/'arc_planner.yaml';config.write_text(yaml.safe_dump({'revision_planner':{'ros__parameters':params},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}))
binary=out/'arc_map.bin';grid.tofile(binary)
inp=f'{grid.shape[1]} {grid.shape[0]} {meta["resolution"]} {meta["origin"][0]} {meta["origin"][1]} {binary}\n3.39 6.0 0.0 8.0 6.0 0.0\n'
env=os.environ.copy()
if os.environ.get('USE_CANDIDATE_LIB'):
    env['LD_LIBRARY_PATH']=str(root/'build/nav2_smac_planner')+':'+env.get('LD_LIBRARY_PATH','')
p=subprocess.run([str(root/'runs/nav_revision_20261114/native_build/planner'),'--ros-args','--params-file',str(config)],input=inp,text=True,capture_output=True,timeout=40,env=env)
label=os.environ.get('CHECK_LABEL','baseline');(out/f'arc_planner_{label}.log').write_text(p.stdout+p.stderr)
print('\n'.join(x for x in p.stdout.splitlines() if x.startswith(('RESULT','FAILED'))))
