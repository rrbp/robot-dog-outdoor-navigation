import json,numpy as np
from pathlib import Path
p=Path('/home/zhaolab/outdoor_navigation/runs/nov14_field_audit')
for i in (1,3,4,5):
 d=json.loads((p/f'{i}.json').read_text())
 print(i,[(round(x[0],2),len(x[3])) for x in d['/plan_smoothed']][:20],flush=True)
 print('tf',next(x for x in d['/tf'] if x[2:4]==['map','odom']),flush=True)
