
import json,numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
root=Path('runs/south_gate_audit');d=json.loads((root/'first.json').read_text());ref=np.array(d['/plan_smoothed'][8][2])[:,:2]
track=np.array(d['track']);start=track[np.argmin(abs(track[:,0]-d['/plan_smoothed'][8][0])),1:3]
def cross(points,y):
 ids=np.where((points[:-1,1]>=y)&(points[1:,1]<y))[0]
 if not len(ids):return None
 a,b=points[ids[0]:ids[0]+2];return float(a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1]))
def dist(q,p):
 a=p[:-1];v=np.diff(p,axis=0);u=np.clip(((q-a)*v).sum(axis=1)/np.maximum((v*v).sum(axis=1),1e-12),0,1)
 return float(np.linalg.norm(q-a-u[:,None]*v,axis=1).min())
report={'reference_recorded_s':d['/plan_smoothed'][8][0],'comparison_y':-33.274,'reference_x':cross(ref,-33.274),'start':start.tolist(),'experiments':{}}
plt.rcParams.update({'font.family':next(f.name for f in font_manager.fontManager.ttflist if 'Noto Sans CJK' in f.name),'axes.unicode_minus':False,'font.size':11})
fig,ax=plt.subplots(figsize=(10.8,6))
ax.plot(start[1]-ref[:,1],start[0]-ref[:,0],color='#39424c',ls='--',lw=2.8,label='第 8.38 s 的录包路径')
for key,col,label in [('fixed_path_speed055','#16836a','保持该路径：原生 MPPI 模拟'),('recorded_updates_speed055','#df7c1d','按现场顺序替换路径：原生 MPPI 模拟')]:
 v=json.loads((root/'following_counterfactual'/key/'result.json').read_text());tr=np.array(v['trace']);pts=tr[:,1:3]
 errs=np.array([dist(q,ref) for q in pts])
 report['experiments'][key]={'x_at_comparison':cross(pts,-33.274),'max_error_to_fixed_reference_m':float(errs.max()),'mean_error_to_fixed_reference_m':float(errs.mean()),'updates':len(v['sent_paths']),'endpoint':v['endpoint'],'local_path_length_median':float(np.median([np.linalg.norm(np.diff(np.array(p),axis=0),axis=1).sum() for _,p in v['controller_local_paths']]))}
 ax.plot(start[1]-pts[:,1],start[0]-pts[:,0],color=col,lw=2,label=label)
tr=track[(track[:,0]>=8.4)&(track[:,0]<=38.4)]
ax.plot(start[1]-tr[:,2],start[0]-tr[:,1],color='#787878',lw=1.6,ls=':',label='现场定位轨迹（参考）')
x=start[1]+33.274
ax.axvline(x,color='#aeb3b8',lw=1,ls=':')
ax.set_xlim(0,16);ax.set_ylim(-.3,3)
ax.set_xlabel('从共同起点向前的距离 / m（地图负 Y 方向）');ax.set_ylabel('从共同起点向右的位移 / m（地图负 X 方向）')
ax.set_title('同一条路线能否被执行：固定路径与持续替换的原生 MPPI 对照',fontsize=15,pad=15)
ax.grid(alpha=.22);ax.legend(loc='upper left',fontsize=10)
fig.text(.5,.025,'离线合成底盘；两组统一将前进速度上限设为 0.55 m/s。输入为真实录包路径，未控制机器狗。',ha='center',fontsize=10)
fig.subplots_adjust(bottom=.17,top=.88)
fig.savefig(root/'native_mppi_fixed_vs_updates.png',dpi=180)
(root/'native_mppi_counterfactual_summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
