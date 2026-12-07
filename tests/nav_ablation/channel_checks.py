import json
import run_ablation as a
results=[]
for scene in a.scenes[:4]:
    for condition in a.CONDITIONS[1:]:
        for channels,window in [('linear',.2),('angular',.2),('angular',.1)]:
            results.append(a.run(scene,condition,True,True,channels=channels,window=window))
            (a.OUT/'channel_results.json').write_text(json.dumps(results,indent=2))
