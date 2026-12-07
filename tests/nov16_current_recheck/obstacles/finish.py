from pathlib import Path
import json,hashlib,os,tarfile
from datetime import datetime,timezone,timedelta
import numpy as np,yaml
from PIL import Image
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nov16_current_recheck_20261117/obstacles'
helpers=(R/'tests/nav_fix_20261117/body_clearance.py').read_text();helpers=helpers[helpers.index('lo=np.array'):helpers.index('report={}')] 
exec(helpers)
data={}
for name in ('current_bt','current_lidar_only'):
 p=A/name;curb=np.load(p/'curb_map.npy')[:,:2]
 plans=json.loads((p/'plans.json').read_text());trajectory=np.asarray(json.loads((p/'trajectory.json').read_text()))
 report=json.loads((p/'report.json').read_text());clearance={}
 for label,path in [('initial_path',np.asarray(plans[0]['points'])),('last_path',np.asarray(plans[-1]['points'])),('executed',trajectory[:,1:4])]:
  ds=[]
  for x,y,yaw in path:
   c,s=np.cos(yaw),np.sin(yaw);body=(curb-[x,y])@np.array([[c,-s],[s,c]]);ds.append(distance(body))
  clearance[label]={'minimum_clearance_m':min(ds),'body_intersection_samples':sum(d==0 for d in ds),'samples':len(ds)}
 (p/'curb_body_audit.json').write_text(json.dumps(clearance,indent=2))
 data[name]={'report':report,'clearance':clearance,'plans':plans,'trajectory':trajectory,'curb':curb}
assert data['current_bt']['clearance']['executed']['body_intersection_samples']==0
assert data['current_lidar_only']['clearance']['executed']['body_intersection_samples']>0
fresh=json.loads((A/'rgbd_replay/report.json').read_text());prior=json.loads((R/'runs/nav_fix_20261117/rgbd_replay/report.json').read_text())
same=np.array_equal(np.load(A/'rgbd_replay/final_terrain.npy'),np.load(R/'runs/nav_fix_20261117/rgbd_replay/final_terrain.npy'))
assert same and fresh['events']==908 and fresh['final_curb_cells']==102 and fresh['baseline_final_curb_cells']==0
f=data['current_bt']['report'];delay=f['automatic_path_blocked_events'][0]['t']-f['terrain_enabled_time']
summary={'source_window_local':['2026-11-16 21:27:10+08:00','2026-11-16 21:27:46.4+08:00'],'fresh_replay':fresh,
 'first_detection_local':datetime.fromtimestamp(fresh['first_curb_time'],timezone(timedelta(hours=8))).isoformat(),
 'before_logged_disarm_seconds':1794835666.482121472-fresh['first_curb_time'],'old_verified_fused_points_array_identical':same,
 'auto_replan_delay_s':delay,'current_body_clearance':data['current_bt']['clearance'],
 'lidar_only_body_clearance':data['current_lidar_only']['clearance'],
 'current_two_maps_point_hits':f['map_terrain_hits'],'current_replans':f['plans_after_terrain'],
 'lidar_only_replans':data['current_lidar_only']['report']['plans_after_terrain'],
 'actual_hardware_motion':False,'synthetic_body':'ideal final-command integration, current native Nav2/controller/smoother/collision-monitor; local curb segment only',
 'unit_regressions':{'command':'python3 tests/nav_fix_20261117/test_terrain_fusion.py','exit_code':0,'result':'6 terrain fusion tests passed'}}
(A/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
plt.rcParams['font.sans-serif']=['Noto Sans CJK JP'];plt.rcParams['axes.unicode_minus']=False
meta=yaml.safe_load((R/'maps/1511新图_454df17a1f50/nav_grid.yaml').read_text());im=np.asarray(Image.open(R/'maps/1511新图_454df17a1f50'/meta['image']))
occ=np.flipud(np.where(im<90,2,np.where(im>230,0,1)));ox,oy,_=meta['origin'];res=meta['resolution'];extent=[ox,ox+im.shape[1]*res,oy,oy+im.shape[0]*res]
fig,axes=plt.subplots(1,3,figsize=(17,8),gridspec_kw={'width_ratios':[1.25,1,1]})
for ax in axes:
 ax.imshow(occ,origin='lower',extent=extent,cmap=ListedColormap(['white','#c7cacc','#364047']),vmin=0,vmax=2,interpolation='nearest')
 ax.set_aspect('equal');ax.set_xlabel('地图 X / 米');ax.set_ylabel('地图 Y / 米');ax.grid(alpha=.15)
curb=data['current_bt']['curb'];plans=data['current_bt']['plans'];old=np.array(plans[0]['points']);new=np.array(plans[-1]['points'])
axes[0].plot(old[:,0],old[:,1],'--',c='#2676ba',lw=1.7,label='初始规划')
axes[0].plot(new[:,0],new[:,1],c='#00846d',lw=1.7,label='RGBD 加入后的规划')
axes[0].add_patch(Rectangle((-5,-9),11,14,fill=False,lw=2,color='#d3711c'))
axes[0].scatter(old[-1,0],old[-1,1],marker='*',s=90,c='#a22082');axes[0].set_title('录包使用的完整静态地图');axes[0].legend(loc='lower right',fontsize=9)
for ax,name in zip(axes[1:],['current_lidar_only','current_bt']):
 d=data[name];p=np.array(d['plans'][-1]['points']);t=d['trajectory'];c='#ae563f' if name.endswith('only') else '#00846d'
 ax.plot(p[:,0],p[:,1],'--',color='#e18a1b',lw=3,label='此轮最终规划')
 ax.plot(t[:,1],t[:,2],color=c,lw=2,label='合成底盘执行轨迹')
 ax.plot(curb[:,0],curb[:,1],color='#cf232d',lw=3,label='RGBD 图中确认的路沿')
 ax.scatter(t[0,1],t[0,2],color=c,s=50,edgecolors='white',zorder=5)
 ax.scatter(t[-1,1],t[-1,2],color=c,marker='s',s=45,edgecolors='white',zorder=5)
 ax.set_xlim(-5,6);ax.set_ylim(-9,5);ax.legend(loc='upper left',fontsize=8)
axes[1].set_title('同一当前链路：只提供雷达地形\n未重规划；身体轨迹与路沿相交')
axes[2].set_title(f'当前雷达 + RGBD\n{delay:.2f} 秒后自动重规划，绕过路沿')
fig.suptitle('11.16 真实路沿数据 × 当前 Nav2：RGBD 是否改变了绕行结果',fontsize=19)
fig.text(.5,.035,'两组使用同一地图、起终点、当前规划器和控制器，仅地形输入是否包含 RGBD 不同。\n红线对应真实 RGBD 路沿；执行轨迹由原生 Nav2 指令驱动合成底盘产生。越过局部路沿后主动取消，未执行远端目标。',ha='center',fontsize=11)
fig.tight_layout(rect=[0,.12,1,.92]);fig.savefig(A/'rgbd_current_ablation.png',dpi=160);plt.close(fig)
text=f'''# 11.16 台阶数据对当前方法的验证

结论：当前 RGBD 融合能够补齐这次雷达遗漏的路沿，触发全局、局部地图更新和行为树自动绕行。关闭 RGBD 的同链对照仍沿原路线穿过选定路沿。

数据来自 `runs/web_console/8fe50d74ff4843e5b1e85a616811abc4/field_c59447c65f6c4c718a65fd40315f0ff0/bag`，窗口为北京时间 2026-11-16 21:27:10–21:27:46.4。重新解码 7 个 mcap，当前已安装融合模块处理 908 条真实雷达、深度事件，使用原始深度单位、内参、完整三维 TF 和时间戳。测试期间没有真实底盘桥接或运动命令。

## 真实数据识别

- 仅雷达：所选路沿 0 格；当前雷达 + RGBD：102 格。
- 首次识别：{summary['first_detection_local']}；比现场日志 `field.log:392` 的控制解除（OVERSPEED，21:27:46.482）早 {summary['before_logged_disarm_seconds']:.4f} 秒。这个间隔以日志中的控制中断为终点。
- 102 格的统计范围为：到 RGBD 选定路沿折线的水平距离和高度差均小于 0.2 米的地形格。
- 本轮融合输出数组与上次已验证 RGBD 修复版本逐项相同；当前 source / install 的 terrain_detection、terrain_fusion、terrain_obstacles SHA 相同，也与本地保留的上次验证源码相同。当前 6 类融合回归重跑通过，覆盖平地重新观察清除、无数据保留、另一传感器不能误删、负绝对高度和雷达上方 0.30 米排除。

## 当前完整链闭环对照

两组均使用当前生产 profile：Smac Lattice、analytic 120 米/start_only、ForwardSegmentController + RPP、原生速度平滑和 CollisionMonitor，ROS domain 194 / localhost，最终速度仅推进合成底盘。两组地图、起终点和参数相同，唯一区别是注入的真实地形是否包含 RGBD。当前路线先走一小段，然后注入历史地形快照，用于检查自动更新和绕行。

| 指标 | 仅雷达地形 | 当前雷达 + RGBD |
|---|---:|---:|
| 自动重规划次数 | 0 | 1 |
| 新障碍进入后触发 path_blocked | 无 | {delay:.3f} 秒 |
| 最终路线与路沿相交的身体采样 | {data['current_lidar_only']['clearance']['last_path']['body_intersection_samples']} | 0 |
| 执行轨迹与路沿相交的身体采样 | {data['current_lidar_only']['clearance']['executed']['body_intersection_samples']} | 0 |
| 执行身体至该路沿最小距离 | 0 米 | {data['current_bt']['clearance']['executed']['minimum_clearance_m']:.4f} 米 |

当前融合分支的初始路线有 108 个身体采样与路沿相交，自动替换后的路线为 0 个，最小净距 {data['current_bt']['clearance']['last_path']['minimum_clearance_m']:.4f} 米。全局/局部地图对注入点的占据查询分别命中 {f['map_terrain_hits']['global']}/{f['map_terrain_hits']['local']} 次（多个点可落在同一格）。两组侧向速度指令均为 0、没有倒退。融合分支越过局部路沿到地图 ({f['final_map_pose'][0]:.3f}, {f['final_map_pose'][1]:.3f}) 后由测试程序主动取消，未跑完整远端目标。

这组闭环对照用于隔离 RGBD 的作用；“仅雷达”分支仍运行当前规划与控制器，不能作为 11.16 旧 MPPI 控制器整机轨迹的回放。真实旧现场没有收到这些 RGBD 路沿格，是历史漏检依据；本次重新计算并验证了补齐后的因果链。

![全局地图与同链对照](rgbd_current_ablation.png)

## 证据

- `summary.json`、`current_source_manifest.json`、`profile_manifest.json`
- `rgbd_replay/report.json`、`events.json`、`snapshots.json`、`final_terrain.npy`
- `current_bt/report.json`、`plans.json`、`trajectory.json`、`curb_body_audit.json`、两张 costmap
- `current_lidar_only/` 同名文件
- 脚本：`tests/nov16_current_recheck/obstacles/`。旧输出保留在 `runs/nav_fix_20261117/`。
'''
(A/'REPORT.zh.md').write_text(text)
with tarfile.open(A/'obstacles_review.tar.gz','w:gz') as archive:
 for name in ['REPORT.zh.md','summary.json','current_source_manifest.json','profile_manifest.json','rgbd_current_ablation.png','rgbd_replay/report.json','current_bt/report.json','current_bt/curb_body_audit.json','current_lidar_only/report.json','current_lidar_only/curb_body_audit.json']:
  archive.add(A/name,arcname=name)
os.sync();print(json.dumps(summary,ensure_ascii=False,indent=2))
