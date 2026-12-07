import json
from pathlib import Path
import numpy as np
root=Path('/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114')
r=json.loads((root/'results.json').read_text())
print('completed',len(r),'errors',[(a['name'],a['errors']) for a in r if a['errors']])
keys=['mean_error_m','p95_error_m','post_push_peak_m','recovery_to_10cm_s','command_accel_rms','command_yaw_accel_rms','body_jerk_rms','curvature_rms','progress_m']
for score,filter_on in ((False,False),(False,True),(True,False),(True,True)):
    a=[x for x in r if not x['scene'].startswith('coordinate') and x['score']==score and x['filter']==filter_on]
    if a:print('score',score,'filter',filter_on,'n',len(a),{k:round(float(np.mean([x[k] for x in a if x[k] is not None])),4) for k in keys},'not_recovered',sum(x['recovery_to_10cm_s'] is None for x in a))
for scene in ['history_1','history_3','straight','smooth_curve']:
    for c in ['fast_clean','nominal_noisy','slow_noisy']:
        a=[x for x in r if x['scene']==scene and x['condition']['name']==c]
        if len(a)==4:print(scene,c,[(int(x['score']),int(x['filter']),round(x['mean_error_m'],3),x['recovery_to_10cm_s'],round(x['body_jerk_rms'],3)) for x in a])
for x in r:
    if x['scene'].startswith('coordinate'):print(x['name'],'shift',x['coordinate_shift_m'],'actual/ref',round(x['mean_error_m'],3),round(x['controller_reference_mean_m'],3))
