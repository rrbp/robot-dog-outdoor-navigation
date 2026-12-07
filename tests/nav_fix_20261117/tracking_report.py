import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import fontManager,FontProperties
fontfile='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
fontManager.addfont(fontfile)
plt.rcParams['font.family']=FontProperties(fname=fontfile).get_name()
plt.rcParams['axes.unicode_minus']=False
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_fix_20261117'
wrap=lambda a:np.arctan2(np.sin(a),np.cos(a))
motion=json.loads(Path('/tmp/recheck_motion.json').read_text())
odom=np.array([[t,*v] for t,v in motion['/navigation/odom']])
commands=json.loads((out/'tracking_recorded/commands.json').read_text())
metrics={'recorded_pose_replay':{},'closed_loop':{},'scenarios':{}}
for name in ['mppi','rpp']:
 a=np.array(commands[name]);e=1.578019596581446-a[:,1];h=wrap(a[:,3]-np.pi/2)
 m=(a[:,2]>-37.1)&(a[:,2]<-12.1)&(abs(e)<.10)&(abs(h)>.15)
 metrics['recorded_pose_replay'][name]={
  'tested':int(sum(m)),'turning_toward_path_heading':int(sum(a[m,-1]*h[m]<0)),
  'angular_change_toward_path_heading':int(sum((a[m,-1]-a[m,6])*h[m]<0)),
  'heading_correction_or_braking':int(sum((a[m,-1]*h[m]<0)|((a[m,-1]-a[m,6])*h[m]<0))),
 }
for cap in ['05','10']:
 data=json.loads((out/f'tracking_final_{cap}/results.json').read_text())
 data['rpp_final']=json.loads((out/f'tracking_rpp_final_{cap}/results.json').read_text())['rpp']
 metrics['closed_loop'][cap]=data
scenarios=json.loads((out/'tracking_scenarios/results.json').read_text())
for name,result in scenarios.items():
 a=np.load(out/f'tracking_scenarios/{name}.npy')
 result=result.copy()
 if name.startswith('disturbance'):
  e=a[:,2];h=wrap(a[:,3]);m=(abs(e)<.05)&(abs(h)<.05)
  remaining=np.logical_and.accumulate(m[::-1])[::-1]
  result['settles_inside_5cm_2p86deg_s']=float(a[np.flatnonzero(remaining)[0],0]) if remaining.any() else None
  sign=1 if name.endswith('_1') else -1
  result['opposite_side_overshoot_m']=float(max(0,np.max(-sign*e)))
  result['after_5s_max_error_m']=float(abs(e[a[:,0]>5]).max())
 if name.startswith('pivot_90'):
  m=(a[:,1]>1.85)&(abs(a[:,2])<.12)&(abs(a[:,3])>.08)&(abs(a[:,3])<1.49)
  result['pivot_translation_max_m_s']=float(np.hypot(a[m,4],a[m,5]).max()) if m.any() else None
 metrics['scenarios'][name]=result
(out/'tracking_summary.json').write_text(json.dumps(metrics,indent=2))

fig,axs=plt.subplots(2,2,figsize=(13,9),constrained_layout=True)
observed=(odom[:,0]>=1794835595)&(odom[:,0]<=1794835654)&(odom[:,2]>=-37.1)&(odom[:,2]<=-12.2)
a=odom[observed];axs[0,0].plot(a[:,2]+37.1,1.578019596581446-a[:,1],color='.35',label='11月16日实机录包轨迹')
axs[1,0].plot(a[:,2]+37.1,np.degrees(wrap(a[:,4]-np.pi/2)),color='.35')
for cap,c in [('05','#157f71'),('10','#d47b12')]:
 a=np.load(out/f'tracking_rpp_final_{cap}/rpp.npy');m=(a[:,2]>=-37.1)&(a[:,2]<=-12.2)
 axs[0,0].plot(a[m,2]+37.1,a[m,10],c=c,label=f'新 RPP 闭环仿真，上限 {float(cap)/10:g} m/s')
 axs[1,0].plot(a[m,2]+37.1,np.degrees(a[m,11]),c=c)
for ax in axs[:,0]:ax.axhline(0,color='k',lw=.7,ls='--');ax.grid(alpha=.25);ax.set_xlabel('沿录包直线路段前进距离（米）')
axs[0,0].set_ylabel('与规划线的横向距离（米）');axs[0,0].legend(fontsize=8)
axs[1,0].set_ylabel('机身朝向与路线夹角（度）')
axs[0,0].set_title('现场旧轨迹与新策略仿真（区分实测和仿真）')
for cap,c in [('.5','#157f71'),('1.0','#d47b12')]:
 name=f'disturbance_{float(cap)}_1';a=np.load(out/f'tracking_scenarios/{name}.npy')
 axs[0,1].plot(a[:,1],a[:,2],color=c,label=f'{float(cap):g} m/s cap')
axs[0,1].axhline(0,color='k',ls='--',lw=.8,label='规划路线');axs[0,1].set_xlabel('前进位置（米）');axs[0,1].set_ylabel('横向位置（米）');axs[0,1].set_title('从横向偏离 0.45 米、朝向偏离 25.8° 恢复');axs[0,1].legend();axs[0,1].grid(alpha=.25)
for sign,c in [(-1,'#157f71'),(1,'#d47b12')]:
 a=np.load(out/f'tracking_scenarios/pivot_90_{sign}.npy');axs[1,1].plot(a[:,1],a[:,2],color=c,label=f'{sign*90:+d}° 原地转向')
axs[1,1].plot([0,2,2],[0,0,2],'k--',lw=.7);axs[1,1].plot([0,2,2],[0,0,-2],'k--',lw=.7)
axs[1,1].set_aspect('equal');axs[1,1].grid(alpha=.25);axs[1,1].legend();axs[1,1].set_xlabel('X (m)');axs[1,1].set_ylabel('Y (m)');axs[1,1].set_title('规划要求原地转向：先停前进，再转向、继续走')
fig.suptitle('前向跟踪与原地转向：录包及离线仿真验证',fontsize=16)
fig.text(.5,-.018,'绿色、橙色均为运行原生控制器得到的仿真轨迹；本轮没有向真实机器狗发送运动命令。',ha='center',fontsize=10)
fig.savefig(out/'tracking_comparison.png',dpi=160,bbox_inches='tight')
print(json.dumps(metrics['recorded_pose_replay'],indent=2))
for name,v in metrics['scenarios'].items():
 if name.startswith('disturbance'):print(name,v['settles_inside_5cm_2p86deg_s'],v['opposite_side_overshoot_m'])
