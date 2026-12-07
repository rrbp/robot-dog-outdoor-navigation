
import json,subprocess,time
from pathlib import Path
import numpy as np
root=Path('runs/south_gate_audit')
d=json.loads((root/'first.json').read_text())
raw=[r for r in d['/plan'] if r[0]>=-.0071]
row=next(z for z in d['map_meta'] if z[:2]==[0,'global_costmap'])
res,nx,ny,frame=row[3]; origin=np.array(row[2][:2])
grid=np.load(root/'first.npz')['0_global_costmap']
first=np.array(raw[0][2])[:,:2]; goal=first[-1]; start=first[0]
frozen=json.loads((root/'navfn_frozen_results.json').read_text())
proc=subprocess.Popen([str(root/'navfn_direction_probe'),str(nx),str(ny),str(root/'navfn_frozen_grid.bin')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
def plan(s,mode):
    ss=(s-origin)/res if 'continuous' in mode else np.floor((s-origin)/res+.5).astype(int)
    gg=np.floor((goal-origin)/res+.5).astype(int)
    proc.stdin.write(f'probe {mode} {ss[0]} {ss[1]} {gg[0]} {gg[1]}\n'); proc.stdin.flush()
    line=proc.stdout.readline().split()
    assert len(line)==4,line
    n=int(line[2])
    pp=np.array([list(map(float,proc.stdout.readline().split())) for _ in range(n)])
    if not n:return None
    pp=pp*res+origin
    pp[-1]=goal
    return pp
def cut(p,y):
    js=np.where((p[:-1,1]>=y)&(p[1:,1]<y))[0]
    if not len(js):return None
    a,b=p[js[0]:js[0]+2]
    return float(a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1]))
def length(p):return float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
modes=['recorded','recorded_full','recorded_astar','recorded_goal_seed','open','open_full','open_astar','open_goal_seed','exact','exact_continuous']
previous=json.loads((root/'navfn_direction_results.json').read_text()) if (root/'navfn_direction_results.json').exists() else {}
out={'potential_samples':previous.get('potential_samples',[]),'units':'metres; synthetic ideal path tracking; no controller, no robot commands','comparison':{},'rollouts':{}}
for idx in [0,8,33]:
    s=np.array(frozen[f'field_{idx}']['path'])[0]
    for mode in modes:
        p=plan(s,mode)
        v={'path':p.tolist(),'length':length(p),'right_next_2m':float(p[0,0]-cut(p,p[0,1]-2))}
        base=np.array(frozen[f'field_{idx}']['path'])
        v['max_difference_recorded']=float(np.max(np.abs(p-base))) if p.shape==base.shape else None
        out['comparison'][f'{idx}_{mode}']=v
        print(idx,mode,'length',round(v['length'],3),'right2m',round(v['right_next_2m'],4),'same_native',v['max_difference_recorded'],flush=True)
def advance(p,s,step):
    p=p.copy();p[0]=s
    edges=np.linalg.norm(np.diff(p,axis=0),axis=1);cum=np.r_[0,edges.cumsum()]
    if cum[-1]<=step:return p[-1]
    i=np.searchsorted(cum,step,side='right')-1
    return p[i]+(p[i+1]-p[i])*(step-cum[i])/edges[i]
for mode in ['recorded','recorded_goal_seed','open','open_goal_seed','exact','exact_continuous']:
    for step in ([.3,.55,1.1,2.2] if mode=='recorded' else [.55]):
        s=start.copy(); track=[s.copy()]; why='limit'
        t=time.monotonic()
        for k in range(int(170/step)):
            p=plan(s,mode)
            if p is None:why='no_path';break
            s=advance(p,s,step);track.append(s.copy())
            if np.linalg.norm(s-goal)<.25:why='arrived';break
        tr=np.array(track)
        key=f'{mode}_{step}'
        out['rollouts'][key]={'step_per_replan_m':step,'result':why,'steps':len(tr)-1,'travelled_m':length(tr),'remaining_m':float(np.linalg.norm(s-goal)),'track':tr.tolist(),'x_at_y_-33.488':cut(tr,-33.488)}
        print('ROLLOUT',key,why,'steps',len(tr)-1,'length',round(length(tr),3),'remain',round(np.linalg.norm(s-goal),3),'x_at_y_-33.488',cut(tr,-33.488),'wall',round(time.monotonic()-t,1),flush=True)
proc.stdin.close();proc.wait()
(root/'navfn_direction_results.json').write_text(json.dumps(out))
