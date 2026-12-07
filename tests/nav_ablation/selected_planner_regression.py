import json,os,subprocess,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from outdoor_navigation.field_profile import write_field_profile
assert os.environ['ROS_DOMAIN_ID']=='119' and os.environ['ROS_LOCALHOST_ONLY']=='1'
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114/selected_planner_regression';out.mkdir(exist_ok=True);audit=root/'runs/nov14_field_audit'
write_field_profile(out)
profile=yaml.safe_load((out/'nav2_lite3_field.yaml').read_text())
params=profile['planner_server']['ros__parameters']
params['GridBased']['lattice_filepath']=str(root/'runs/nav_ablation_20261114/forward_preferred_lattice.json')
os.environ['LD_LIBRARY_PATH']=str(root/'build/nav2_smac_planner')+':'+os.environ.get('LD_LIBRARY_PATH','')
cm={'global_frame':'map','robot_base_frame':'nav_base','rolling_window':False,'plugins':['inflation_layer'],
    'footprint':'[[0.36,0.22],[0.36,-0.22],[-0.36,-0.22],[-0.36,0.22]]','footprint_padding':.05,
    'resolution':.3,'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':.6}
(out/'planner_test.yaml').write_text(yaml.safe_dump({'revision_planner':{'ros__parameters':params},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}))
report=[]
def run(name,grid,res,origin,start,goal):
    path=out/(name+'.bin');grid.astype('uint8').tofile(path)
    inp=f'{grid.shape[1]} {grid.shape[0]} {res} {origin[0]} {origin[1]} {path}\n'+ ' '.join(map(str,[*start,*goal]))+'\n'
    begin=time.monotonic()
    p=subprocess.run([str(root/'runs/nav_revision_20261114/native_build/planner'),'--ros-args','--params-file',str(out/'planner_test.yaml')],input=inp,text=True,capture_output=True,timeout=35)
    (out/(name+'.log')).write_text(p.stdout+p.stderr)
    points=[];result=None
    for line in p.stdout.splitlines():
        if line.startswith('POSE '):points.append(list(map(float,line.split()[1:])))
        if line.startswith(('RESULT','FAILED')):result=line
    item={'case':name,'result':result,'returncode':p.returncode,'wall_s':time.monotonic()-begin}
    if points:np.save(out/(name+'.npy'),points)
    report.append(item);print(item,flush=True)
    return item
# A rectangle must fit and go around a new obstacle; fully closed passage fails.
g=np.zeros((40,60),dtype=np.uint8);g[:2]=g[-2:]=254;g[:,:2]=g[:,-2:]=254
a=run('open_corridor',g,.3,[0,0],[2,6,0],[15,6,0]);assert a['result'] and a['result'].endswith(' 0'),a
g[17:23,26:29]=254
a=run('new_obstacle',g,.3,[0,0],[2,6,0],[15,6,0]);assert a['result'] and a['result'].endswith(' 0'),a
g[:,26:29]=254
a=run('fully_blocked',g,.3,[0,0],[2,6,0],[15,6,0]);assert a['result'] and a['result'].startswith('FAILED'),a
d=json.loads((audit/'3.json').read_text());arrays=np.load(audit/'3.npz');track=np.load(audit/'3_track.npy');maps=d['/global_costmap/costmap_raw']
for index,p in enumerate([p for p in d['/plan_smoothed'] if p[0]>425]):
    m=maps[max(0,np.searchsorted([m[0] for m in maps],p[0])-1)]
    row=track[max(0,np.searchsorted(track[:,0],p[0])-1)]
    start=[*row[2:4],Rotation.from_quat(row[5:9]).as_euler('xyz')[2]]
    goal=np.array(p[3][-1]);yaw=Rotation.from_quat(goal[3:]).as_euler('xyz')[2]
    item=run(f'recorded_candidate_{index+1}',arrays[m[-1]],m[3],m[4][:2],start,[*goal[:2],yaw])
    assert item['result'] and item['result'].endswith(' 0'),item
(out/'planner_checks.json').write_text(json.dumps(report,indent=2))
