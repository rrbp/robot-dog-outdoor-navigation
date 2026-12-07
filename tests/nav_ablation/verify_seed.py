import copy,json
import numpy as np
import run_ablation as a
base=np.load(a.OUT/'history_1__fast_clean__c1s0f0/trajectory.npy')
records=[]
for seed in (11,12):
    scene=copy.deepcopy(a.scenes[0]);scene['name']=f'seed_probe_{seed}'
    cond=copy.deepcopy(a.CONDITIONS[0]);cond['seed']=seed
    result=a.run(scene,cond,False,False)
    values=np.load(a.OUT/result['name']/'trajectory.npy')
    records.append(dict(seed=seed,max_abs_difference=float(np.max(abs(values-base))),identical=bool(np.array_equal(values,base))))
assert records[0]['identical'] and not records[1]['identical'],records
(a.OUT/'seed_verification.json').write_text(json.dumps(records,indent=2))
print(records)
