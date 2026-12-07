"""Independent rectangle-vs-injected-barrier validation of saved synthetic runs."""
from pathlib import Path
import numpy as np,json
root=Path('/home/zhaolab/outdoor_navigation/runs/nav_revision_20261114')
reports=[]
for name in ('simulation_pass_1','simulation_pass_2','simulation_pass_3','simulation'):
    directory=root/name;result=json.loads((directory/'result.json').read_text())
    a=np.load(directory/'trajectory.npy');a=a[a[:,1]>2.8]
    obstacle=np.array([[4.6,y] for y in np.arange(5.4,6.6,.03)])
    d=obstacle[None,:,:]-a[:,None,1:3]
    c=np.cos(a[:,3])[:,None];s=np.sin(a[:,3])[:,None]
    x=c*d[:,:,0]+s*d[:,:,1];y=-s*d[:,:,0]+c*d[:,:,1]
    hits=int(np.any((np.abs(x)<=.41)&(np.abs(y)<=.27),axis=1).sum())
    assert hits==0 and result['status']==4 and result['goal_distance']<.3
    assert np.linalg.norm(result['last_command'])==0
    reports.append(dict(result,run=name,body_contact_samples=hits))
(root/'simulation_validation.json').write_text(json.dumps(reports,indent=2));print(json.dumps(reports,indent=2))
