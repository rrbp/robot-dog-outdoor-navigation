import json,os,math,subprocess
from pathlib import Path
import numpy as np,yaml
assert os.environ['ROS_DOMAIN_ID']=='196' and os.environ['ROS_LOCALHOST_ONLY']=='1'
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes';N=O/'native';N.mkdir(exist_ok=True)
F=json.loads((S/'frames.json').read_text());params=yaml.safe_load((R/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c/nav2_runtime_parameters.yaml').read_text())
pcfg=next(v['ros__parameters'] for k,v in params.items() if k.endswith('planner_server'));pcfg={k:v for k,v in pcfg.items() if k.startswith('GridBased.')}
goalnp=np.load(S/'03_plan.npy')[-1];goal=[*goalnp[:2],2*math.atan2(goalnp[2],goalnp[3])]
results=[]
for r in F:
 if '/global_costmap/costmap_raw' not in r['topics']:continue
 m=r['topics']['/global_costmap/costmap_raw'];g=np.load(S/m['file']);res=m['resolution'];ox,oy=m['origin'][:2];start=r['map_pose'];raw=np.where(g<254,0,g).astype(np.uint8);rawfile=N/f'{r["index"]}.raw';raw.tofile(rawfile)
 cm=dict(global_frame='map',robot_base_frame='nav_base',rolling_window=False,plugins=['inflation_layer'],footprint='[[0.20,0.145],[0.20,-0.145],[-0.35,-0.145],[-0.35,0.145]]',footprint_padding=.05,resolution=float(res),width=int(math.ceil(raw.shape[1]*res)),height=int(math.ceil(raw.shape[0]*res)))
 cm.update({'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':.1,'inflation_layer.cost_scaling_factor':3.})
 prefix=N/f'{r["index"]}_recorded';param=prefix.with_suffix('.yaml');param.write_text(yaml.safe_dump({'nav17_planner':{'ros__parameters':pcfg},'/planner_audit_costmap/planner_audit_costmap':{'ros__parameters':cm}}))
 inp=f'{raw.shape[1]} {raw.shape[0]} {res} {ox} {oy} {rawfile} {prefix}\n'+' '.join(map(str,start+goal))+'\n'
 proc=subprocess.run([str(R/'runs/nov16_current_recheck_20261117/planner/build/planner_native'),'--ros-args','--params-file',str(param)],input=inp,text=True,capture_output=True,timeout=45);prefix.with_suffix('.log').write_text(proc.stdout+proc.stderr)
 lines=[x for x in proc.stdout.splitlines() if x.startswith(('RESULT','FAILED','CHECK'))];item=dict(index=r['index'],start=start,goal=goal,outcome=lines,returncode=proc.returncode,map_receive_time=m['receive'],target_time=r['target_time']);results.append(item);print(json.dumps(item),flush=True)
 (N/'results.json').write_text(json.dumps(results,indent=2))
