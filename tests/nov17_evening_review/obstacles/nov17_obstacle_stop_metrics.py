from pathlib import Path
import json,numpy as np
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';a=json.loads((O/'motion.json').read_text());states=json.loads((O/'states.json').read_text());out=[]
for lo,hi in [(1794907742,1794907745),(1794908056.6,1794908064.58),(1794908064.58,1794908072)]:
 item=dict(start=lo,end=hi)
 for tp in ['/navigation/odom','/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel']:
  rows=sorted([x for x in a if x['topic']==tp and lo<=x['t']<hi],key=lambda x:x['t'])
  if not rows:continue
  if tp.endswith('odom'):
   p=np.array([[r['value']['pose']['pose']['position'][k]for k in ['x','y']]for r in rows]);item[tp]={'net_m':float(np.linalg.norm(p[-1]-p[0])),'walked_m':float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())}
  else:
   v=[]
   for r in rows:
    z=r['value'].get('twist',r['value']);v.append([z['linear']['x'],z['linear']['y'],z['angular']['z']])
   v=np.array(v);item[tp]={'n':len(v),'mean':v.mean(0).tolist(),'min':v.min(0).tolist(),'max':v.max(0).tolist(),'zero_count':int((np.abs(v).max(1)<.005).sum())}
 out.append(item)
(O/'stop_metrics.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
