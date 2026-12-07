import json
from pathlib import Path
import numpy as np
root=Path('/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114')
r=json.loads((root/'results.json').read_text());main=[x for x in r if not x['scene'].startswith('coordinate')]
groups={(s,f):{(x['scene'],x['condition']['name']):x for x in main if x['score']==s and x['filter']==f} for s in (False,True) for f in (False,True)}
common=set.intersection(*[set(g) for g in groups.values()]);success={key for key in common if all(not g[key]['errors'] and g[key]['samples']==480 for g in groups.values())}
metrics=['mean_error_m','p95_error_m','post_push_peak_m','recovery_to_10cm_s','command_accel_rms','command_yaw_accel_rms','body_jerk_rms','curvature_rms','progress_m']
summary={}
for (s,f),g in groups.items():
    group=f's{int(s)}f{int(f)}';summary[group]={'n':len(g),'failed':[x['name'] for x in g.values() if x['errors']],
        'matched_success_count':len(success),'metrics':{m:float(np.mean([g[k][m] for k in success if g[k][m] is not None])) for m in metrics}}
    summary[group]['steady_mean_error_m']=float(np.mean([np.abs(np.load(root/g[k]['name']/'trajectory.npy')[60:160,10]).mean() for k in success]))
comparisons={}
for label,a,b in [('score_alone',(False,False),(True,False)),('filter_alone',(False,False),(False,True)),('remove_filter_from_old_default',(True,True),(True,False))]:
    common_pair=set(groups[a])&set(groups[b]);okay=[k for k in common_pair if not groups[a][k]['errors'] and not groups[b][k]['errors']]
    comparisons[label]={'n_success_pairs':len(okay),'improved_mean_error_pairs':sum(groups[b][k]['mean_error_m']<groups[a][k]['mean_error_m'] for k in okay),
        'per_metric_mean_change':{m:float(np.mean([groups[b][k][m]-groups[a][k][m] for k in okay if groups[b][k][m] is not None and groups[a][k][m] is not None])) for m in metrics}}
result={'completed':len(r),'groups':summary,'paired_comparisons':comparisons,'coordinates':[x for x in r if x['scene'].startswith('coordinate')]}
if (root/'channel_results.json').exists():
    c=json.loads((root/'channel_results.json').read_text());result['channel_groups']={}
    for key in set((x['filter_channels'],x['filter_window_s']) for x in c):
        data=[x for x in c if (x['filter_channels'],x['filter_window_s'])==key]
        base=[groups[(True,False)][(x['scene'],x['condition']['name'])] for x in data]
        pairs=[(a,b) for a,b in zip(base,data) if not a['errors'] and not b['errors']]
        result['channel_groups'][str(key)]={'n':len(data),'failed':[x['name'] for x in data if x['errors']],
            'metrics':{m:float(np.mean([b[m] for a,b in pairs if b[m] is not None])) for m in metrics},
            'change_vs_no_filter':{m:float(np.mean([b[m]-a[m] for a,b in pairs if b[m] is not None and a[m] is not None])) for m in metrics}}
(root/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
