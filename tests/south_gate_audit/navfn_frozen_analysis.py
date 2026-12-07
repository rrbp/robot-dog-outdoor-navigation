
import json, subprocess, hashlib
from pathlib import Path
import numpy as np

root=Path('runs/south_gate_audit')
d=json.loads((root/'first.json').read_text())
raw=[r for r in d['/plan'] if r[0]>=-.0071]
rawmap=np.load(root/'first.npz')['0_global_costmap']
row=next(z for z in d['map_meta'] if z[:2]==[0,'global_costmap'])
res,nx,ny,frame=row[3]; origin=np.asarray(row[2][:2])
assert rawmap.shape==(ny,nx) and frame=='map'
frozen=root/'navfn_frozen_grid.bin'
rawmap.tofile(frozen)
q0=np.asarray(raw[0][2])[:,:2]
goal=q0[-1]
def snapped(xy):
 return np.rint((xy-origin)/res).astype(int)
def cut(p,y):
 j=np.where((p[:-1,1]>=y)&(p[1:,1]<y))[0]
 if not len(j): return np.nan
 i=j[0];a,b=p[i:i+2]
 return a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1])

ids=list(range(35))
scenarios={}
for i in ids:
 q=np.asarray(raw[i][2])[:,:2]
 s=q[0]
 scenarios[f'field_{i}']={'mode':'recorded','start':s.tolist(),'i':i}
 if i>0:
  scenarios[f'on_first_{i}']={'mode':'recorded','start':[cut(q0,s[1]),s[1]],'i':i}
for i in [0,2,8,14,33]:
 s=np.asarray(raw[i][2])[0,:2].tolist()
 scenarios[f'open_{i}']={'mode':'uniform','start':s,'i':i}
 scenarios[f'exact_{i}']={'mode':'exact_potential','start':s,'i':i}
for name in ['field_0','field_33','open_0','open_33']:
 q=np.array(scenarios[name]['start'])
 for j in [-1,1]:
  scenarios[f'{name}_x{j}']={'mode':scenarios[name]['mode'],'start':(q+[j*res,0]).tolist(),'i':scenarios[name]['i']}
inp=''.join(f"{name} {s['mode']} {' '.join(map(str,snapped(s['start'])))} {' '.join(map(str,snapped(goal)))}\n" for name,s in scenarios.items())
run=subprocess.run([str(root/'navfn_offline'),str(nx),str(ny),str(frozen)],input=inp,text=True,capture_output=True,check=True)
lines=iter(run.stdout.splitlines())
report={}
for name,s in scenarios.items():
 tag,found,size,cost=next(lines).split(); assert tag==name and found=='1' and int(size)>2
 cells=np.array([list(map(float,next(lines).split())) for _ in range(int(size))])
 pos=cells*res+origin
 if np.sum((pos[-2]-goal)**2)>np.sum((pos[-1]-goal)**2) or np.sum((pos[-1]-goal)**2)<1e-6:pos[-1]=goal
 else:pos=np.vstack([pos,goal])
 obs=np.asarray(raw[s['i']][2])[:,:2]
 drift=[float(pos[0,0]-cut(pos,pos[0,1]-m)) for m in (1,2,3,5,10,20,40)]
 sect=float(pos[0,1]-2)
 approx=pos[0,0]-((pos[0,0]-goal[0])/(pos[0,1]-goal[1]))*2
 report[name]={**s,'start_grid':snapped(s['start']).tolist(),'live_time_s':raw[s['i']][0],
                'path':pos.tolist(),'count':len(pos),'live_count':len(obs),
                'max_abs_diff_m':float(np.max(np.abs(pos-obs))) if len(pos)==len(obs) else None,
                'right_m_from_start_at_distances':drift,'distances_m':[1,2,3,5,10,20,40],
                'delta_left_vs_first_at_2m':float(cut(pos,sect)-cut(q0,sect)),
                'right_m_exact_straight_at_2m':float(pos[0,0]-approx),
                'potential_cost':float(cost)}
print('frozen map',hashlib.sha256(rawmap.tobytes()).hexdigest())
for key,v in report.items():
 if key not in ('field_0','field_2','field_8','on_first_8','field_33','on_first_33','open_0','exact_0'):continue
 print(key,round(v['live_time_s'],3),v['start_grid'],v['count'],'err',round(v['max_abs_diff_m'],8) if v['max_abs_diff_m'] is not None else None,'near right',np.round(v['right_m_from_start_at_distances'],3),'vs first at2',round(v['delta_left_vs_first_at_2m'],3),'ideal right2',round(v['right_m_exact_straight_at_2m'],3))
(root/'navfn_frozen_results.json').write_text(json.dumps(report))

errs=[report[f'field_{i}']['max_abs_diff_m'] for i in range(35)]
assert all(e is not None and e < .000002 for e in errs)
print('35/35 raw live paths matched on frozen map; max coordinate difference',max(errs))
for i in [0,2,8,14,33]:
 v=report[f'field_{i}'];a=np.array(v['path']); b=np.array(report.get(f'on_first_{i}',v)['path'])
 y=a[0,1];old_start=cut(q0,y);old_end=cut(q0,y-2)
 print('case',i,'start_y',round(y,4),'first line same y x',round(old_start,5),'first line next2m right',round(old_start-old_end,5),'actual new start x',round(a[0,0],5),'new start along old line x',round(b[0,0],5),'old-line-start new path next2m right',round(b[0,0]-cut(b,y-2),5))
