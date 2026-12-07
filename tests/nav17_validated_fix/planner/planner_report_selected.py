import os,sys,json
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
from matplotlib import pyplot as plt,font_manager
from matplotlib.colors import ListedColormap,BoundaryNorm
script=Path('/home/zhaolab/outdoor_navigation/tests/nav17_validated_fix/planner/planner_ablation.py')
ns={};exec(script.read_text().split('results=[]')[0],ns)
OUT=ns['OUT'];cases=ns['cases'];profiles=ns['profiles'];records=[]
font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';font_manager.fontManager.addfont(font);plt.rcParams['font.family']=font_manager.FontProperties(fname=font).get_name();plt.rcParams['axes.unicode_minus']=False
fig=plt.figure(figsize=(16,9),layout='constrained');gs=fig.add_gridspec(2,3,width_ratios=[1.35,1,1]);axes=[fig.add_subplot(gs[:,0]),fig.add_subplot(gs[0,1]),fig.add_subplot(gs[0,2]),fig.add_subplot(gs[1,1]),fig.add_subplot(gs[1,2])]
cmap=ListedColormap(['white','#abc9e8','#343a40','#c7c9cc']);norm=BoundaryNorm([-.5,.5,253.5,254.5,255.5],4)
views=[('first00',None,'完整地图与第一任务'),('first00',[-7,1,-16,2],'首次起步：原地对准后直行'),('first02',[-6,1,-16,-2],'RGBD路沿加入后的重新规划'),('second08',[-6,4,-96,-76],'第二任务起点'),('second08',[-5,55,-5,14],'第二任务后段转弯')]
for ax,(case,limits,title) in zip(axes,views):
 raw,meta,_,_,original=cases[case];r=meta['resolution'];ox,oy=meta['origin'][:2];extent=[ox,ox+raw.shape[1]*r,oy,oy+raw.shape[0]*r]
 ax.imshow(original,origin='lower',extent=extent,cmap=cmap,norm=norm,interpolation='nearest')
 for profile,label,color,style in [('baseline','基线规划','#c67b00','--'),('pivot_startonly','候选规划','#16866b','-')]:
  p=np.loadtxt((OUT/(case+'_'+profile)).with_suffix('.path'));ax.plot(p[:,0],p[:,1],style,color=color,lw=1.7,label=label)
 if limits:ax.set_xlim(limits[:2]);ax.set_ylim(limits[2:])
 ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_xlabel('地图 X / 米');ax.set_ylabel('地图 Y / 米');ax.set_title(title);ax.legend(fontsize=9)
fig.suptitle('相同真实障碍和身体大小：原生 Smac 规划对照（不是实际机器狗行走轨迹）',fontsize=16)
fig.savefig(OUT/'planner_comparison_selected.png',dpi=160)

