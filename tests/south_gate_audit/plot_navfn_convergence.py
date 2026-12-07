
import json,numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from pathlib import Path
plt.rcParams.update({'font.family':next((f.name for f in font_manager.fontManager.ttflist if 'Noto Sans CJK' in f.name),'DejaVu Sans'),'axes.unicode_minus':False,'font.size':11})
root=Path('runs/south_gate_audit');out=json.loads((root/'navfn_direction_results.json').read_text());d=json.loads((root/'first.json').read_text());row=next(z for z in d['map_meta'] if z[:2]==[0,'global_costmap'])
res,nx,ny,_=row[3];o=np.array(row[2][:2]);grid=np.load(root/'first.npz')['0_global_costmap']
p=np.array(out['comparison']['0_recorded']['path']);t=np.array(out['rollouts']['recorded_0.55']['track'])
fig,axs=plt.subplots(1,2,figsize=(13,8))
for ax in axs:
 ax.imshow(grid,origin='lower',extent=[o[0],o[0]+nx*res,o[1],o[1]+ny*res],cmap='gray_r',vmin=0,vmax=255,alpha=.35)
 ax.plot(p[:,0],p[:,1],color='#2368b4',lw=2,label='首次完整规划')
 ax.plot(t[:,0],t[:,1],color='#d66a13',lw=2,label='每前进 0.55 m 重规划的理想跟随')
 ax.set_xlabel('地图 X / m（本段正向为行进左侧）');ax.set_ylabel('地图 Y / m');ax.set_aspect('equal');ax.grid(alpha=.2)
axs[0].scatter(*p[0],s=50,color='green',zorder=4);axs[0].scatter(*p[-1],s=90,marker='*',color='red',zorder=4)
axs[0].annotate('起点',p[0],xytext=(6,5),textcoords='offset points');axs[0].annotate('到达目标',p[-1],xytext=(8,8),textcoords='offset points')
axs[0].set_xlim(20,60);axs[0].set_ylim(-128,-10);axs[0].set_title('冻结现场地图：最终仍到达目标')
axs[1].set_xlim(44,54);axs[1].set_ylim(-38,-14);axs[1].axhline(-33.488,color='#666',ls=':',lw=1)
axs[1].annotate('首条路线 x≈48.78 m',xy=(48.78,-33.488),xytext=(44.4,-31.5),arrowprops={'arrowstyle':'->'})
axs[1].annotate('重复规划轨迹 x≈51.14 m',xy=(51.14,-33.488),xytext=(44.4,-36),arrowprops={'arrowstyle':'->'})
axs[1].set_title('前段放大：右移不足，落在首条线左侧')
fig.suptitle('NavFn 连续重规划的几何算例',fontsize=16,y=.985)
fig.legend(*axs[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.95),ncol=2,fontsize=10)
fig.text(.5,.025,'离线算例：精确沿新路径前进约 0.55 m，再重新规划。未模拟 MPPI、机身动力学或新增障碍。',ha='center',fontsize=10)
fig.subplots_adjust(top=.85,bottom=.15,wspace=.25)
fig.savefig(root/'south_gate_navfn_convergence.png',dpi=160)
