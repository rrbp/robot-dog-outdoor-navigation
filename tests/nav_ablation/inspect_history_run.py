import json,numpy as np
from pathlib import Path
r=Path('/home/zhaolab/outdoor_navigation/runs/nov14_field_audit')
for i in (1,3,4,5):
 d=json.loads((r/f'{i}.json').read_text());a=np.load(r/f'{i}_motion.npy')
 print(i,'epoch',d['epoch'],'plans',[(round(p[0],2),p[3][0][:2],p[3][-1][:2]) for p in d['/plan_smoothed']][:3], 'track',a[[0,-1]][:,[0,5,6]].tolist())
 print('events',d.get('/nav_executive/events',[])[:4]);print('obstacles',len(d.get('/navigation/obstacles',[])))
