import json
from pathlib import Path
import numpy as np
from run_ablation import closest, OUT

results=[]
for file in sorted(OUT.glob('*/result.json')):
    r=json.loads(file.read_text()); a=np.load(file.parent/'trajectory.npy'); p=np.load(file.parent/'original_path.npy')
    if len(a)<30:continue
    tangent=[]
    for row in a:
        i,*_=closest(row[1:3],p);d=p[i+1,:2]-p[i,:2];tangent.append(np.arctan2(d[1],d[0]))
    angle=np.arctan2(np.sin(a[:,3]-tangent),np.cos(a[:,3]-tangent))
    mask=(a[:,0]>=3)&(a[:,0]<8)
    after=a[:,0]>=16
    def measures(m):
        v=a[m];e=angle[m];err=v[:,10]
        if not len(v):return {}
        # Count actual reversals only after crossing +/- 2 cm, avoiding numerical chatter.
        state=0;swings=0
        for x in err:
            new=1 if x>.02 else -1 if x<-.02 else state
            if state and new!=state:swings+=1
            state=new
        return dict(heading_mean_deg=float(np.degrees(abs(e)).mean()),heading_p95_deg=float(np.degrees(np.quantile(abs(e),.95))),
                    lateral_speed_mean=float(abs(v[:,5]).mean()),heading_residual_std_deg=float(np.degrees(e).std()),
                    cross_error_mean=float(abs(err).mean()),cross_error_span=float(np.ptp(err)),side_crossings_2cm=swings,
                    yaw_rate_rms=float(np.sqrt(np.mean(v[:,6]**2))))
    results.append(dict(name=r['name'],scene=r['scene'],condition=r['condition']['name'],score=r['score'],filter=r['filter'],
                        channels=r.get('filter_channels','all'),window=r.get('filter_window_s',.2),errors=r['errors'],
                        steady=measures(mask),after=measures(after)))
(OUT/'heading_analysis.json').write_text(json.dumps(results,indent=2))
for score in (False,True):
    for filt in (False,True):
        rows=[r for r in results if not r['scene'].startswith('coordinate') and r['channels']=='all' and r['score']==score and r['filter']==filt]
        print(score,filt,len(rows),{k:round(float(np.mean([r['steady'][k] for r in rows])),4) for k in rows[0]['steady']})
