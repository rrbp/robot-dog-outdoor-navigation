import numpy as np,json,math
from pathlib import Path
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial import cKDTree
O=Path('/home/zhaolab/outdoor_navigation/tests/output/grid_navigation/standing_fixed');d=np.load(O/'costmaps.npz');r=json.loads((O/'result.json').read_text());pts=np.load(O/'lidar_front_roi.npy');path=np.array(json.loads((O/'path.json').read_text()));px,py,yaw=r['analysis']['lidar_front_roi']['body_pose_same_stamp'];f=(pts[:,0]-px)*math.cos(yaw)+(pts[:,1]-py)*math.sin(yaw);l=-(pts[:,0]-px)*math.sin(yaw)+(pts[:,1]-py)*math.cos(yaw);candidate=(f>=.7)&(f<=1.8)&(abs(l)<=.4)
def stats(mask):
 p=pts[mask];z=p[:,2];return dict(count=len(p),z_hist_edges=[-.5,0,.05,.1,.15,.3,.6,1.2,2,3],z_hist=np.histogram(z,[-.5,0,.05,.1,.15,.3,.6,1.2,2,3])[0].tolist(),z_quantiles=np.quantile(z,[0,.1,.5,.9,1]).tolist() if len(z) else [],xy_bounds=[p[:,:2].min(axis=0).tolist(),p[:,:2].max(axis=0).tolist()] if len(p) else [])
distance=np.full(len(pts),np.inf)
for a,b in zip(path,path[1:]):
 v=b-a;t=np.clip((pts[:,:2]-a)@v/(v@v),0,1) if v@v>0 else np.zeros(len(pts));distance=np.minimum(distance,np.linalg.norm(pts[:,:2]-(a+t[:,None]*v),axis=1))
swept=distance<=.27;out=dict(candidate_roi=stats(candidate),candidate_below015=stats(candidate&(pts[:,2]<.15)),candidate_heightpass=stats(candidate&(pts[:,2]>=.15)&(pts[:,2]<=1.2)),path_corridor=stats(swept),path_corridor_below015=stats(swept&(pts[:,2]<.15)),path_corridor_heightpass=stats(swept&(pts[:,2]>=.15)&(pts[:,2]<=1.2)))
a=d['global_costmap'];res=float(d['resolution']);ox,oy=d['origin'];yy,xx=np.indices(a.shape);xy=np.column_stack([ox+(xx.ravel()+.5)*res,oy+(yy.ravel()+.5)*res]);covered=np.zeros(len(xy),bool)
for i,p in enumerate(path):
 v=path[min(i+1,len(path)-1)]-path[max(0,i-1)];theta=math.atan2(v[1],v[0]);delta=xy-p;front=delta[:,0]*math.cos(theta)+delta[:,1]*math.sin(theta);lat=-delta[:,0]*math.sin(theta)+delta[:,1]*math.cos(theta);covered|=(abs(front)<=.41)&(abs(lat)<=.27)
# Exclude cells within initial padded footprint to report newly encountered cost separately.
p=path[0];delta=xy-p;start=(abs(delta[:,0]*math.cos(yaw)+delta[:,1]*math.sin(yaw))<=.41)&(abs(-delta[:,0]*math.sin(yaw)+delta[:,1]*math.cos(yaw))<=.27)
for name,mask in [('padded_rect_sweep_all',covered),('padded_rect_sweep_excluding_initial',covered&~start)]:out[name]={str(k):int(np.sum(a.ravel()[mask]==k)) for k in [0,253,254,255]};out[name]['total_cells']=int(mask.sum())
fig,axes=plt.subplots(1,2,figsize=(12,5))
for ax,mask,title in [(axes[0],pts[:,2]<.15,'Below min height (<0.15 m odom)'),(axes[1],(pts[:,2]>=.15)&(pts[:,2]<=1.2),'Height pass (0.15–1.2 m odom)')]:
 ax.scatter(f[mask],l[mask],s=2,c=pts[mask,2],cmap='viridis');pf=(path[:,0]-px)*math.cos(yaw)+(path[:,1]-py)*math.sin(yaw);pl=-(path[:,0]-px)*math.sin(yaw)+(path[:,1]-py)*math.cos(yaw);ax.plot(pf,pl,'r-',label='planned center');ax.fill_between(pf,pl-.27,pl+.27,color='red',alpha=.12,label='±0.27 m illustration');ax.set_xlim(0,2.2);ax.set_ylim(-1,1);ax.set_aspect('equal');ax.set_title(title);ax.set_xlabel('Body forward (m)');ax.set_ylabel('Body left (m)');ax.legend(fontsize=8)
fig.tight_layout();fig.savefig(O/'height_filter_diagnostic.png',dpi=150);(O/'offline_height_diagnostic.json').write_text(json.dumps(out,indent=2));print(json.dumps(out))
