
import json,numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
root=Path('runs/south_gate_audit')
d=json.loads((root/'tracking_active_path_results.json').read_text())['first']
assert [r[1] for r in d['receipts']]==list(range(86))
plt.rcParams.update({'font.family':next(f.name for f in font_manager.fontManager.ttflist if 'Noto Sans CJK' in f.name),'font.size':11,'axes.unicode_minus':False})
fig=plt.figure(figsize=(12,9.8));gs=fig.add_gridspec(2,3,height_ratios=[1,1.5],hspace=.55,wspace=.38)
ax=fig.add_subplot(gs[0,:]);s=np.array(d['samples']);m=(s[:,0]>=0)&(s[:,0]<=60);s=s[m]
ax.plot(s[:,0],s[:,4],color='#2475b8',lw=2,label='距首次路径')
ax.plot(s[:,0],s[:,2],color='#e47817',lw=1.5,label='距当时正在执行的路径')
ax.axvline(35,color='gray',ls=':',lw=1)
ax.set_xlabel('接单后时间 / s');ax.set_ylabel('到路径最近线段的距离 / m');ax.grid(alpha=.25);ax.legend(loc='upper left')
ax.set_title('按控制器实际接收时间逐条切换参考路径，前 35 s：跟踪距离均值 0.080 m，最大 0.152 m',fontsize=12)
for col,i in enumerate([8,14,33]):
 ax=fig.add_subplot(gs[1,col]);p=next(p for p in d['periods'] if p['path_id']==i)
 tr=np.array(p['track']);path=np.array(p['path']);o=tr[0,1:3];a=path[:,:2]-o;b=tr[:,1:3]-o
 ax.plot(a[:,0],a[:,1],color='#e47817',lw=2.5,label='此时执行的平滑路径')
 ax.plot(b[:,0],b[:,1],color='#252525',lw=2,marker='.',ms=5,label='该有效时段的定位轨迹')
 ax.scatter(*b[0],s=50,color='#c42c43',zorder=5,label='时段开始')
 ax.annotate('',xy=b[-1],xytext=b[-3],arrowprops={'arrowstyle':'->','color':'#252525','lw':1.8})
 ax.set_xlim(-.22,.22);ax.set_ylim(-.72,.13);ax.set_aspect('equal');ax.grid(alpha=.25)
 ax.set_xlabel('相对地图 X / m');ax.set_ylabel('相对地图 Y / m')
 ax.set_title(f'路径有效 {p["receive"]:.2f}–{p["end"]:.2f} s\n定位采样 {tr[0,0]:.1f}–{tr[-1,0]:.1f} s',fontsize=11)
 if col==0: ax.legend(loc='lower center',bbox_to_anchor=(1.65,-.30),ncol=3,fontsize=10)
fig.suptitle('到底有没有跟上当时的路径？——按执行时间核对',fontsize=17,y=.98)
fig.text(.5,.025,'下方每图只包含一条路径被替换前的运动，坐标平移到该段轨迹起点；向下前进，图中左边为狗的右侧。',ha='center',fontsize=10)
fig.subplots_adjust(top=.89,bottom=.15,left=.08,right=.97)
fig.savefig(root/'south_gate_tracking_effective_windows.png',dpi=170)
