import json,math,numpy as np
from pathlib import Path
p=Path('/home/zhaolab/outdoor_navigation/runs/arrival_pose_validation'); rows=[]
for i in range(4):
 d=json.loads((p/f'final_{i}.json').read_text()); xy=np.array([[v['pose']['position'][k] for k in ('x','y')] for v in d['path']['poses']]);g=d['request']['goal'];q=d['path']['poses'][-1]['pose']['orientation'];yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2));c=np.load(p/f'final_{i}_costmap.npz');m=json.loads(str(c['metadata_json']));o=m['origin']['position'];samples=np.concatenate([a+(b-a)*np.linspace(0,1,max(2,int(np.linalg.norm(b-a)/.01)+2))[:,None] for a,b in zip(xy[:-1],xy[1:])]); idx=np.floor((samples-[o['x'],o['y']])/m['resolution']).astype(int); costs=c['data'][idx[:,1],idx[:,0]]
 rows.append(dict(name=d['request']['name'],goal=g,status=d['status'],error_code=d['error_code'],end_xy_error_m=float(np.linalg.norm(xy[-1]-[g['x'],g['y']])),end_yaw_error_rad=math.atan2(math.sin(yaw-g['yaw']),math.cos(yaw-g['yaw'])),length_m=float(sum(np.linalg.norm(np.diff(xy,axis=0),axis=1))),sample_unknown=int(sum(costs==255)),sample_lethal=int(sum(costs==254)),sample_spacing_m=.01,max_cost=int(max(costs))))
(p/'final_summary.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2));print(json.dumps(rows,ensure_ascii=False))
