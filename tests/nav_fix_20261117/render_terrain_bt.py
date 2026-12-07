from pathlib import Path
import json,argparse
import numpy as np
import yaml
from PIL import Image
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei'];plt.rcParams['axes.unicode_minus']=False
parser=argparse.ArgumentParser();parser.add_argument('--data-directory',default='outputs/nav_fix_20261117/terrain/terrain_bt_closedloop');parser.add_argument('--output-file',default='outputs/nav_fix_20261117/terrain/rgbd_bt_reroute_final.png');args=parser.parse_args()
p=Path(args.data_directory)
plans=json.load(open(p/'plans.json'));old=np.asarray(plans[0]['points']);new=np.asarray(plans[-1]['points'])
trajectory=np.asarray(json.load(open(p/'trajectory.json')));curb=np.load(p/'curb_map.npy')
report=json.load(open(p/'report.json'));injection=trajectory[np.argmin(abs(trajectory[:,0]-report['terrain_enabled_time']))]
delay=report['automatic_path_blocked_events'][0]['t']-report['terrain_enabled_time']
clearance=json.load(open(p/'body_clearance.json'))['simulated_trajectory']['minimum_body_to_rgbd_curb_m']
meta=yaml.safe_load((p/'static_map.yaml').read_text());image=np.asarray(Image.open(p/'static_map.pgm'))
occupancy=np.where(image<90,2,np.where(image>230,0,1));occupancy=np.flipud(occupancy)
ox,oy,_=meta['origin'];res=meta['resolution'];extent=[ox,ox+image.shape[1]*res,oy,oy+image.shape[0]*res]
fig,axes=plt.subplots(1,2,figsize=(15,9),gridspec_kw={'width_ratios':[1.12,1]})
for ax in axes:
 ax.imshow(occupancy,origin='lower',extent=extent,cmap=ListedColormap(['white','#c6c9cc','#364047']),vmin=0,vmax=2,interpolation='nearest')
 ax.plot(old[:,0],old[:,1],ls=(0,(5,3)),c='#2676ba',lw=2,label='本次仿真初始规划（路沿尚未加入）')
 ax.plot(new[:,0],new[:,1],ls=(0,(8,3)),c='#ec8a17',lw=3.5,label='RGBD加入后，BT自动重规划')
 ax.plot(trajectory[:,1],trajectory[:,2],c='#00846d',lw=1.8,label='合成底盘实际执行的轨迹')
 ax.plot(curb[:,0],curb[:,1],c='#da3038',lw=3,label='录包RGBD确认的真实路沿')
 ax.scatter(trajectory[0,1],trajectory[0,2],s=55,c='#00846d',edgecolors='white',zorder=5,label='仿真起点')
 ax.scatter(trajectory[-1,1],trajectory[-1,2],s=65,c='#00846d',marker='s',edgecolors='white',zorder=5,label='越过路沿后结束验证')
 ax.set_aspect('equal');ax.set_xlabel('地图 X / 米');ax.set_ylabel('地图 Y / 米');ax.grid(alpha=.15)
axes[0].set_title('完整静态全局地图');axes[0].add_patch(Rectangle((-5.,-9.),11.,14.,fill=False,edgecolor='#ec8a17',lw=2))
axes[0].scatter(old[-1,0],old[-1,1],marker='*',c='#ab238b',s=130);axes[0].text(old[-1,0]+2,old[-1,1]+1,'原导航目标',color='#ab238b')
axes[1].set_xlim(-5.,6.);axes[1].set_ylim(-9.,5.);axes[1].set_title('同一全局坐标下放大：新路线与执行轨迹绕开路沿')
axes[1].scatter(injection[1],injection[2],s=90,c='#8a40a0',marker='D',zorder=6)
axes[1].annotate(f'此处注入录包RGBD路沿\n{delay:.2f} 秒后BT判定旧路被堵',xy=(injection[1],injection[2]),xytext=(.35,-7.9),fontsize=10,arrowprops=dict(arrowstyle='->',color='#8a40a0'),color='#6d2681',bbox=dict(facecolor='white',alpha=.95,edgecolor='none',pad=4))
axes[1].annotate('沿新路线越过路沿\n此处主动取消测试任务',xy=trajectory[-1,1:3],xytext=(-4.7,2.8),fontsize=10,arrowprops=dict(arrowstyle='->',color='#00846d'),color='#006d59')
handles,labels=axes[1].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=3,bbox_to_anchor=(.5,.09),fontsize=10,frameon=True)
fig.suptitle('真实RGBD补齐路沿 → 原生Nav2自动重规划 → 合成底盘绕行',fontsize=18)
fig.text(.5,.022,f'底图为现场预加载静态地图；红线为录包RGBD路沿，蓝/橙线为本次原生BT产生的规划。\n绿线由Nav2速度指令驱动合成底盘得到，与橙线接近重合；完整身体至路沿最小净距{clearance:.3f}米。\n验证越过路沿后主动取消，未跑完整远目标；没有控制真实机器狗。',ha='center',fontsize=11)
fig.tight_layout(rect=[0,.20,1,.95]);fig.savefig(args.output_file,dpi=160)
