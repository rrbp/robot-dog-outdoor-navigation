from pathlib import Path
import json,math,numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon,Rectangle
from matplotlib.font_manager import FontProperties
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes';F=json.loads((S/'frames.json').read_text());fine=json.loads((O/'layer_fine/results.json').read_text());old=json.loads((O/'layer_baseline/results.json').read_text())
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');plt.rcParams['font.family']=font.get_name();plt.rcParams['axes.unicode_minus']=False
fig,axs=plt.subplots(2,3,figsize=(17,10));cmap=ListedColormap(['#ffffff','#c9d9ec','#3a4045','#c9cdd0'])
def show(ax,g,m):
 a=np.where(g==255,3,np.where(g>=254,2,np.where(g>0,1,0)));ox,oy=m['origin'];r=m['resolution'];ax.imshow(a,cmap=cmap,vmin=0,vmax=3,origin='lower',extent=[ox,ox+g.shape[1]*r,oy,oy+g.shape[0]*r],interpolation='nearest');ax.set_aspect('equal');ax.set_xlabel('地图 X / 米');ax.set_ylabel('地图 Y / 米')
def body(ax,p):
 c,s=np.cos(p[2]),np.sin(p[2]);a=np.array([[.25,.195],[.25,-.195],[-.4,-.195],[-.4,.195]]);a=a@np.array([[c,s],[-s,c]])+p[:2];ax.add_patch(Polygon(a,facecolor='#ffccbe',edgecolor='#b42819',linewidth=1.5,zorder=6));ax.arrow(p[0],p[1],.65*c,.65*s,width=.018,head_width=.12,color='#b42819',zorder=7)
for row,i in enumerate([2,7]):
 r=F[i];p=r['map_pose'];n=next(x for x in fine if x['index']==i);b=next(x for x in old if x['index']==i);fg=np.load(O/f'layer_fine/{i}_grid.npy');bg=np.load(O/f'layer_baseline/{i}_grid.npy');path=np.load(O/f'layer_fine/{i}_path.npy')
 for col in [0,1,2]:
  ax=axs[row,col];show(ax,fg if col!=1 else bg,n['map'] if col!=1 else b['map']);body(ax,p)
  if col!=1:ax.plot(path[:,0],path[:,1],color='#0672c4',linewidth=1.6,zorder=5)
  if col==0:
   ax.scatter([p[0]],[p[1]],s=40,c='#b42819',zorder=8);ax.add_patch(Rectangle((p[0]-2,p[1]-1.5),4,4.5,fill=False,edgecolor='#e58017',linewidth=2));ax.set_title(('17:29:06 近人拦停'if i==2 else'17:34:24 转角路沿')+'\n完整地图与重算路线')
  else:
   ax.set_xlim(p[0]-2,p[0]+2);ax.set_ylim(p[1]-1.5,p[1]+3);ax.grid(alpha=.2);ax.set_title('原 30 厘米动态格：规划失败'if col==1 else'改 10 厘米动态格：规划成功')
fig.suptitle('同一现场障碍点和机身尺寸：提高全局动态障碍精度后，可以规划绕行',fontsize=21)
fig.text(.5,.025,'深灰＝障碍格，浅蓝＝障碍代价区，红色＝同一机身轮廓及头向，蓝色＝离线原生规划路线。\n静态图占据范围保留；人体、路沿点仍参与碰撞检查。图中没有模拟或真实行走轨迹。',ha='center',fontsize=12)
fig.subplots_adjust(top=.88,bottom=.13,hspace=.36,wspace=.28);fig.savefig(O/'resolution_comparison.png',dpi=150);print(O/'resolution_comparison.png')
