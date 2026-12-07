
import json,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import ListedColormap,BoundaryNorm
from datetime import datetime,timedelta
from zoneinfo import ZoneInfo
root=Path('runs/south_gate_audit')
d=json.loads((root/'first.json').read_text())
raw=[r for r in d['/plan'] if r[0]>=-.0071]
chosen=[min(raw,key=lambda r:abs(r[0]-t)) for t in [8.38,14.64,34.5]]
initial=np.array(raw[0][2])[:,:2]
track=np.array(d['track'])
row=next(z for z in d['map_meta'] if z[:2]==[0,'global_costmap'])
res,nx,ny,_=row[3];o=np.array(row[2][:2])
grid=np.load(root/'first.npz')['0_global_costmap']
font=next((f.name for f in font_manager.fontManager.ttflist if 'Noto Sans CJK' in f.name),'DejaVu Sans')
plt.rcParams.update({'font.family':font,'axes.unicode_minus':False,'font.size':11})
t0=datetime(2026,11,12,11,37,7,196000,tzinfo=ZoneInfo('Asia/Shanghai'))
def clock(t):return (t0+timedelta(seconds=t)).strftime('%H:%M:%S.%f')[:-3]
# Distinguish occupancy, unknown and traversable cost; no guessed aerial imagery.
img=np.ones((*grid.shape,3))
img[grid==255]=[.76,.78,.80]
img[(grid>=253)&(grid<255)]=[.28,.30,.32]
m=(grid>0)&(grid<253)
img[m]=np.stack([1-grid[m]/500,1-grid[m]/700,1-grid[m]/1800],axis=-1)
def base(ax):
 ax.imshow(img,origin='lower',extent=[o[0],o[0]+nx*res,o[1],o[1]+ny*res])
 ax.grid(alpha=.18);ax.set_aspect('equal')
 ax.set_xlabel('地图 X / m');ax.set_ylabel('地图 Y / m')
def lines(ax,r):
 p=np.array(r[2])[:,:2];t=r[0]
 tr=track[(track[:,0]>=0)&(track[:,0]<=t)]
 robot=track[np.argmin(abs(track[:,0]-t))]
 ax.plot(initial[:,0],initial[:,1],ls='--',color='#2475b8',lw=2,label='首次原始规划')
 ax.plot(p[:,0],p[:,1],color='#e47817',lw=2.3,label='此时重规划 /plan')
 ax.plot(tr[:,1],tr[:,2],color='#252525',lw=1.7,label='此前定位轨迹')
 ax.scatter(robot[1],robot[2],s=60,color='#c42c43',zorder=7,label='此时定位位置')
 ax.scatter(p[0,0],p[0,1],s=100,facecolors='none',edgecolors='#e47817',marker='s',lw=1.5,zorder=8,label='规划栅格起点')
 ax.set_title(f'接单后 {t:.2f} 秒\n{clock(t)}',fontsize=12,pad=10)
 return p,robot
fig,axs=plt.subplots(1,3,figsize=(12.5,8.5))
for ax,r in zip(axs,chosen):
 base(ax);lines(ax,r);ax.set_xlim(43.5,54);ax.set_ylim(-41,-13)
fig.suptitle('现场录包中的三次 Dijkstra 重规划 · 前段放大',fontsize=17,y=.98)
h,l=axs[0].get_legend_handles_labels()
fig.legend(h,l,loc='upper center',bbox_to_anchor=(.5,.935),ncol=3,fontsize=10)
fig.text(.5,.04,'行进方向大致向下 ↓；狗的左侧在图中右边 →。灰底为首次代价地图，目标在放大范围之外。',ha='center',fontsize=10)
fig.subplots_adjust(left=.05,right=.98,top=.78,bottom=.13,wspace=.32)
fig.savefig(root/'south_gate_recorded_replans_zoom.png',dpi=180)
plt.close(fig)
fig,axs=plt.subplots(1,3,figsize=(12.5,9.5))
for ax,r in zip(axs,chosen):
 base(ax);lines(ax,r);ax.set_xlim(23,58);ax.set_ylim(-128,-11)
 ax.scatter(initial[-1,0],initial[-1,1],marker='*',s=120,color='#b12b85',zorder=7)
 ax.annotate('同一目标',initial[-1],xytext=(8,6),textcoords='offset points',fontsize=10,color='#8f1c69')
fig.suptitle('现场录包中的三次 Dijkstra 重规划 · 完整路径',fontsize=17,y=.98)
fig.legend(h,l,loc='upper center',bbox_to_anchor=(.5,.935),ncol=3,fontsize=10)
fig.text(.5,.035,'2026-11-12 上海时间；直接绘制原始 /plan，未经路径平滑。黑线来自录包定位轨迹。',ha='center',fontsize=10)
fig.subplots_adjust(left=.05,right=.98,top=.79,bottom=.11,wspace=.23)
fig.savefig(root/'south_gate_recorded_replans_full.png',dpi=180)
plt.close(fig)
with (root/'south_gate_selected_replans.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['seconds_after_accept','time_shanghai','point_index','x','y'])
 for r in [raw[0]]+chosen:
  for i,p in enumerate(r[2]):w.writerow([r[0],clock(r[0]),i,p[0],p[1]])
for r in chosen:
 p=np.array(r[2]);j=np.argmin(abs(track[:,0]-r[0]))
 print({'t':r[0],'time':clock(r[0]),'points':len(p),'path_start':p[0,:2].tolist(),'robot':track[j,:3].tolist(),'goal':p[-1,:2].tolist()})
