from pathlib import Path
import json,os,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import fontManager,FontProperties
from PIL import Image
import yaml
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nov16_current_recheck_20261117/tracking';B=R/'runs/nav_fix_20261117'
d=json.loads((R/'runs/nov16_current_recheck_20261117/inputs/recheck_motion.json').read_text())
commands=json.loads((A/'recorded/commands.json').read_text());wrap=lambda x:np.arctan2(np.sin(x),np.cos(x))
metrics={'recorded_input':{},'closed_loop':{},'current_vs_previous_rpp':{},'library_evidence':{}}
for name,rows in commands.items():
 a=np.array(rows);assert a.shape==(1280,10),(name,a.shape)
 e=1.578019596581446-a[:,1];h=wrap(a[:,3]-np.pi/2)
 m=(a[:,2]>-37.1)&(a[:,2]<-12.1)&(abs(e)<.1)&(abs(h)>.15)
 metrics['recorded_input'][name]={'calls':len(a),'tested':int(sum(m)),'turning_toward_path_heading':int(sum(a[m,-1]*h[m]<0)),'angular_change_toward_path_heading':int(sum((a[m,-1]-a[m,6])*h[m]<0)),'heading_correction_or_braking':int(sum((a[m,-1]*h[m]<0)|((a[m,-1]-a[m,6])*h[m]<0))),'max_lateral_command':float(abs(a[:,8]).max()),'min_forward_command':float(a[:,7].min())}
 if name=='mppi':
  actual=np.array([[t,*v] for t,v in d['/cmd_vel_nav']]);ix=np.searchsorted(actual[:,0],a[:,0]);ix=np.clip(ix,1,len(actual)-1);ix-=abs(actual[ix-1,0]-a[:,0])<abs(actual[ix,0]-a[:,0]);m=(a[:,0]>=1794835590)&(a[:,0]<=1794835654)
  metrics['recorded_input'][name]['logged_angular_correlation_nearest_receipt']=float(np.corrcoef(a[m,-1],actual[ix[m],-1])[0,1])
  metrics['recorded_input'][name]['nearest_timestamp_max_s']=float(abs(actual[ix[m],0]-a[m,0]).max())
mt=np.array([r[2:] for t,rs in d['/tf'] if 1794835590<=t<=1794835654 for r in rs if r[:2]==['map','nav_odom']])
metrics['map_tf']={'count':len(mt),'all_component_range':np.ptp(mt,axis=0).tolist(),'transform':mt[0].tolist(),'latest_map_correction_branch_triggered':False,'reason':'recorded map-to-navigation-odometry transform is constant, represented by exact translation of recorded path'}
for cap in ['05','10']:
 metrics['closed_loop'][cap]=json.loads((A/f'loop_{cap}/results.json').read_text())
 for variant in ['baseline','cm_fix','rpp']:
  a=np.load(A/f'loop_{cap}/{variant}.npy');old=np.load(B/(f'tracking_rpp_final_{cap}' if variant=='rpp' else f'tracking_final_{cap}')/f'{variant}.npy')
  metrics['current_vs_previous_rpp'][f'{cap}_{variant}']={'shape':list(a.shape),'same_shape':a.shape==old.shape,'max_abs_difference':float(abs(a-old).max()) if a.shape==old.shape else None}
  metrics['closed_loop'][cap][variant]['lateral_command_max']=float(abs(a[:,8]).max());metrics['closed_loop'][cap][variant]['minimum_forward_command']=float(a[:,7].min())
  lib=(A/f'loop_{cap}/{variant}_loaded_libraries.txt').read_text();metrics['library_evidence'][f'{cap}_{variant}']=sorted(set(l.split()[-1] for l in lib.splitlines()))
  if variant=='rpp':assert any(str(R/'build/outdoor_nav2_field_plugins/libforward_segment_controller.so')==l for l in metrics['library_evidence'][f'{cap}_{variant}'])
fontfile='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';fontManager.addfont(fontfile);plt.rcParams['font.family']=FontProperties(fname=fontfile).get_name();plt.rcParams['axes.unicode_minus']=False
fig,ax=plt.subplots(2,2,figsize=(14,11),layout='constrained')
my=next((R/'maps').glob('1511*_454df17a1f50/nav_grid.yaml'));md=yaml.safe_load(my.read_text());img=np.array(Image.open(my.parent/md['image']));ext=[md['origin'][0],md['origin'][0]+img.shape[1]*md['resolution'],md['origin'][1],md['origin'][1]+img.shape[0]*md['resolution']]
path=np.array(d['/plan_smoothed'][-1][1]['points']);tr=mt[0,:2];data={name:np.load(A/f'loop_10/{name}.npy') for name in ['baseline','rpp']};colors={'baseline':'#df8f2d','rpp':'#128c79'};labels={'baseline':'11.16 旧方法：本次重跑模拟','rpp':'当前方法：本次模拟'}
for axes in [ax[0,0]]:
 axes.imshow(np.flipud(img),origin='lower',extent=ext,cmap='gray',vmin=0,vmax=255);axes.plot(path[:,0],path[:,1],color='#4267a1',ls='--',lw=1.3,label='11.16 录包规划路线')
 for n,a in data.items():axes.plot(a[:,1]+tr[0],a[:,2]+tr[1],color=colors[n],lw=1.8,label=labels[n])
 axes.set_xlabel('地图 X（米）');axes.set_ylabel('地图 Y（米）');axes.set_aspect('equal');axes.grid(alpha=.18)
ax[0,0].set_xlim(ext[0],ext[1]);ax[0,0].set_ylim(ext[2],ext[3]);ax[0,0].set_title('真实全局地图：橙框为本次直线路段');
from matplotlib.patches import Rectangle
ax[0,0].add_patch(Rectangle((-4,-42),4,34,fill=False,color='#e9801d',lw=2))
for n,a in data.items():
 mask=(a[:,2]>-37.1)&(a[:,2]<-12.1)
 ax[0,1].plot(a[mask,10]*100,a[mask,2]+37.1,color=colors[n],lw=1.5,label=labels[n])
ax[0,1].axvline(0,color='#4267a1',ls='--',label='11.16 录包规划线');ax[0,1].set_title('直线路段轨迹展开：横向比例放大');ax[0,1].legend(fontsize=8)
ax[0,1].set_xlabel('偏离规划线（厘米，行进左侧为正）');ax[0,1].set_ylabel('沿该直线路段前进距离（米）');ax[0,1].grid(alpha=.25)
for n,a in data.items():
 mask=(a[:,2]>-37.1)&(a[:,2]<-12.1)
 ax[1,0].plot(a[mask,0],np.degrees(a[mask,11]),color=colors[n],lw=1.25,label=labels[n])
 ax[1,1].plot(a[mask,0],a[mask,9],color=colors[n],lw=1.1,label=labels[n])
ax[1,0].set_title('机身朝向与路线方向的偏差');ax[1,0].set_ylabel('朝向误差（度）')
ax[1,1].set_title('发送给合成底盘的转向指令');ax[1,1].set_ylabel('角速度（弧度/秒）')
for axes in ax[1]:axes.set_xlabel('本次仿真开始后时间（秒）');axes.grid(alpha=.25);axes.axhline(0,color='.3',lw=.6,ls='--');axes.legend(fontsize=8)
fig.suptitle('11月16日21点第二任务直线路段：相同历史路径与底盘模型，速度上限 1.0 m/s',fontsize=16)
fig.text(.5,-.015,'旧方法与当前方法均为本次运行原生控制器所得；背景和蓝色路线取自历史数据。到达指截取路段终点。',ha='center',fontsize=10)
fig.savefig(A/'tracking_comparison.png',dpi=150,bbox_inches='tight');plt.close(fig)
metrics['experiment']={'recorded_window_epoch':[1794835590,1794835654],'timezone':'Asia/Shanghai','history_run':'8fe50d74ff4843e5b1e85a616811abc4','closed_loop_original_goal_truncated':True,'end_nav_odom_y':-12.2,'closed_loop_initial_epoch':1794835595,'native_plugins':True,'synthetic_plant':True,'hardware_bridge':False,'gain':[1.,1.3,.98],'tau_s':[.2,.22,.1],'plant_delay_s':.09,'pose_delay_s':.036,'legacy_monitor_delay_s':.125,'new_monitor_delay_s':.0015,'monitor_is_delay_model':True,'recorded_maps_selected_by_nearest_robot_position':True}
(A/'summary.json').write_text(json.dumps(metrics,indent=2))
rows=[]
for cap in ['05','10']:
 for n,label in [('baseline','旧MPPI＋旧监控时延'),('cm_fix','旧MPPI＋修复监控时延'),('rpp','当前RPP＋修复监控时延')]:
  v=metrics['closed_loop'][cap][n];rows.append(f"|{float(cap)/10:.1f}|{label}|{v['yaw_reversals_gt_08']}|{v['angular_peak']:.4f}|{v['heading_max_deg']:.2f}|{v['rms']*100:.2f}|{v['arrival_s']:.2f}|")
text='''# 11.16 晚间数据：当前生产控制器重新回放验证

本次重新运行原生控制器，正式生产库为 `build/outdoor_nav2_field_plugins/libforward_segment_controller.so`，源码 SHA 为 `27da05ea881d7b2fa52b502f912cc835e384ac62a493e80dd7cd8ab878f53759`。生产代码未修改；ROS_DOMAIN_ID=195，未启动底盘桥接。原生 MPPI 使用当时保存的全部参数，当前 RPP 参数通过正式安装的 `write_field_profile` 生成。每组输入及加载库证据保存在目录内。

## 真实状态逐帧输入

取 11.16 21点第二任务的录包路线、实际位置、实际速度与当时局部代价地图，分别调用旧 MPPI 和当前控制器1280次。两组均无控制器异常。旧 MPPI 与实际录包角速度指令的相关系数（按最近接收时间对齐）为 CORR。

其中148帧已靠近路线（横向误差不足10厘米），头仍偏着（朝向误差超过0.15弧度）：

|回正判据|旧MPPI|当前RPP|
|---|---:|---:|
|输出转向已经指向回正方向|76/148|126/148|
|相对实测角速度的变化指向回正|131/148|148/148|
|已回正转向，或在刹掉错误方向的转动|142/148|148/148|

当前控制器剩余22次未立即反向的输出逐步减小原转向，符合原生角加速度限制。横向速度指令恒为0。这项直接检验“面对当时同一位置、同一速度，新控制器会发什么指令”。

## 同一合成底盘闭环

两组使用同一路线、同一初态、录包拟合的响应及实际速度残差，位姿10Hz并延迟36ms，控制20Hz，串联相同Python OPEN_LOOP平滑模型；原监控时延125ms/10Hz，修复后1.5ms/20Hz。局部地图按历史机器人位置做空间选择。这里的Collision Monitor用传输时延模型表示；原生节点的时延复测另由主任务完成。

截取的是第二任务约29米直线路段，终点设在nav_odom Y=-12.2米。表中“到达”是该截取路段终点，不是完成原曹东楼整个导航任务。

|上限m/s|方案|显著转向换向次数|角速度峰rad/s|头向误差峰°|横向RMS厘米|路段到达秒|
|---|---|---:|---:|---:|---:|---:|
ROWS

显著换向先剔除绝对值≤0.08rad/s的命令，再计正负号变化。1.0m/s时主要改善是反复转向减少、身体方向更稳定、行进更连续；横向RMS由0.779cm变成0.802cm，基本同量级，并未降低。0.5m/s旧方案在模型中还出现转圈，当前方案没有这一行为。

这套底盘模型没有完整复现现场约±0.5米的S弯幅度。实机现象的指令响应证据来自上面的1280帧真实状态输入，闭环表格用于同模型方案比较，不把仿真厘米数当成实机误差预测。

## 今天刚合入修改的增量

本段638帧 map→nav_odom 变换完全相同，所选路径为连续前行直线，没有途经原地转向。今天新增的定位校正接回和途经转向逻辑在此段无触发。当前版六组闭环数组与之前11.17早上保存的相同实验逐元素一致，确认当前部署仍保留已验证改善。此处改善来源主要是从11.16的MPPI改成前向几何跟踪，以及降低监控链时延，不能再归因于今天未触发的分支。

![当前代码重新运行结果](tracking_comparison.png)

完整数值与实验条件见 [summary.json](summary.json)，源/输入SHA见 [input_source_hashes.json](input_source_hashes.json)。
'''.replace('CORR',f"{metrics['recorded_input']['mppi']['logged_angular_correlation_nearest_receipt']:.4f}").replace('ROWS','\n'.join(rows))
for name,n1,n2,n3 in [('mppi',76,131,142),('rpp',126,148,148)]:
 q=metrics['recorded_input'][name];assert [q['tested'],q['turning_toward_path_heading'],q['angular_change_toward_path_heading'],q['heading_correction_or_braking']]==[148,n1,n2,n3],q
(A/'REPORT.zh.md').write_text(text);os.sync();print(json.dumps(metrics['recorded_input'],indent=2));print(metrics['current_vs_previous_rpp'])
