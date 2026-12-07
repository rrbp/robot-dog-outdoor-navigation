import json
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path('runs/field_navigation_fix');A=Path('runs/south_gate_audit')
old1=json.load(open(A/'first.json'));old2=json.load(open(A/'second.json'))
clear=json.load(open(R/'clear/result.json'))
first=json.load(open(R/'first_obstacle/result.json'));second=json.load(open(R/'second_obstacle/result.json'))
mp=Path('maps/lite3_480s_stride4/nav_grid.yaml');meta=yaml.safe_load(mp.read_text())
im=np.array(Image.open(mp.parent/meta['image']))
res=meta['resolution'];ox,oy,_=meta['origin'];h,w=im.shape
fig,axes=plt.subplots(1,3,figsize=(15,9))
for ax in axes:
 ax.imshow(im,cmap='gray',vmin=0,vmax=255,origin='upper',extent=[ox,ox+w*res,oy,oy+h*res],alpha=.65)
 ax.set_xlabel('Map X (m)');ax.set_ylabel('Map Y (m)');ax.grid(alpha=.2);ax.set_aspect('equal')
ax=axes[0]
tr=np.array(old1['track']);new=np.array(clear['trace']);plan=np.array(clear['plans'][0][1])
ax.plot(plan[:,0],plan[:,1],'--',c='#d88b08',lw=2,label='Retained reference')
ax.plot(tr[:,1],tr[:,2],c='#a54343',lw=1.8,label='Historical recorded motion')
ax.plot(new[:,1],new[:,2],c='#087f68',lw=1.8,label='Modified: simulated motion')
ax.set_xlim(44,53.5);ax.set_ylim(-51,-14);ax.set_title('A. Continuous route following')
for ax,data,old,key,title,limits in [(axes[1],first,old1,'69.74','B. First historical stop',(44.5,50.5,-54,-44.5)),(axes[2],second,old2,'48.6','C. Second historical stop',(38.5,44.5,-79,-69.5))]:
 stem='first' if old is old1 else 'second'
 m=next(c for c in old['cloud_meta'] if str(c[0])==key)
 pts=Rotation.from_quat(m[6:10]).apply(np.load(A/(stem+'.npz'))['cloud_'+key])+np.array(m[3:6])
 tr=np.array(old['track']);new=np.array(data['trace']);plan=np.array(data['plans'][0][1])
 ax.scatter(pts[:,0],pts[:,1],s=2,c='#8858a5',alpha=.5,label='Recorded obstacle points')
 ax.plot(plan[:,0],plan[:,1],'--',c='#d88b08',lw=2,label='New planned route')
 ax.plot(tr[:,1],tr[:,2],c='#a54343',lw=1.8,label='Historical recorded motion')
 ax.plot(new[:,1],new[:,2],c='#087f68',lw=1.8,label='Modified: simulated motion')
 ax.set_xlim(*limits[:2]);ax.set_ylim(*limits[2:]);ax.set_title(title)
for ax in axes:ax.legend(fontsize=8,loc='lower left',framealpha=.95)
fig.suptitle('Recorded outdoor map and obstacles / Native Nav2 closed-loop offline verification',fontsize=15)
fig.text(.5,.02,'Green trajectories are simulations driven by final Nav2 output; red trajectories are historical recordings. No physical robot was commanded.',ha='center',fontsize=10)
fig.tight_layout(rect=[0,.04,1,.94])
fig.savefig(R/'route_comparison.png',dpi=150)
print(R/'route_comparison.png')
