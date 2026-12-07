from pathlib import Path
import numpy as np,json,math,collections,datetime
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.text import Text
O=Path('/home/zhaolab/outdoor_navigation/runs/nav_review_20261117_11/stalls');D=json.loads((O/'small_topics.json').read_text());W=json.loads((O/'pivot_windows.json').read_text());T=json.loads((O/'transition_audit.json').read_text())
def wall(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]
def at(rows,t):return rows[max(0,np.searchsorted([r[0] for r in rows],t,side='right')-1)]
def series(topic,key,a,b):
 out=[];last=None
 for t,v in D[topic]:
  if not a<=t<=b:continue
  if last is not None and t-last>.2:out.append([float('nan'),float('nan')])
  out.append([t-a,v[key]]);last=t
 return np.array(out)
a=1794885491.395;end=next(t for t,v in D['/grid_nav/cmd_vel'] if t>a and v['vx']>.05)
od0=at(D['/navigation/odom'],a)[1];od1=at(D['/navigation/odom'],end)[1]
posdelta=np.array([od1['x']-od0['x'],od1['y']-od0['y']]);th=od0['yaw'];body_delta=posdelta@np.array([[math.cos(th),-math.sin(th)],[math.sin(th),math.cos(th)]])
summary={'second_task_first_forward_command':wall(end),'elapsed_before_forward_s':end-a,'net_displacement_m':float(np.linalg.norm(posdelta)),'displacement_in_initial_body_xy':body_delta.tolist()}
for w in W:
 rows=[v for t,v in D['/dog/base_state'] if w['a']<=t<=w['b']];nav=[v for t,v in D['/navigation/odom'] if w['a']<=t<=w['b']]
 w['base_feedback_vx_min_m_s']=min(v['vx'] for v in rows);w['base_feedback_vx_median_m_s']=float(np.median([v['vx'] for v in rows]));w['nav_vx_min_m_s']=min(v['vx'] for v in nav)
print(json.dumps(summary,indent=2));(O/'summary_extra.json').write_text(json.dumps(summary,indent=2))
plt.rcParams['font.sans-serif']=['Noto Sans CJK SC','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
fig,axes=plt.subplots(4,1,figsize=(13,11),sharex=True,layout='constrained');b=1794885515
x=series('/dog/base_state','cmd_vx',a,b);axes[0].plot(*x.T,label='底盘桥记录的已发前进速度',color='#2467b2',lw=1.5);axes[0].set_ylabel('前进速度 / m/s')
for topic,label,color in [('/cmd_vel_nav','控制器要求的转速','#cb7a00'),('/grid_nav/cmd_vel','最终发出的转速','#2467b2')]:
 x=series(topic,'wz',a,b);axes[1].plot(*x.T,label=label,color=color,lw=1.1)
x=np.array([[t-a,v['wz']] for t,v in D['/dog/base_state'] if a<=t<=b]);axes[1].plot(*x.T,label='底盘反馈的转速',color='#777',lw=1,alpha=.7)
for topic,label,color in [('/navigation/odom','导航里程计平移速度','#2467b2'),('/dog/base_state','底盘反馈平移速度','#777')]:
 x=np.array([[t-a,math.hypot(v['vx'],v['vy'])] for t,v in D[topic] if a<=t<=b]);axes[2].plot(*x.T,label=label,color=color,lw=1)
axes[2].axhline(.04,color='#d63937',ls='--',label='转向时：超过 0.04 m/s 就再次停转')
diag=[(t,v) for t,v in D['/navigation/controller_diagnostics'] if a<=t<=b]
for k,(lo,hi) in enumerate([(a,1794885494.096),(1794885496.241,1794885500.212),(1794885502.361,1794885507.134),(1794885509.260,1794885513)]):
 x=np.array([[t-a,v['distance_to_stage_end']] for t,v in diag if lo<=t<=hi and v['mode']!='track']);axes[3].plot(*x.T,color='#2467b2',label='距本次转向起点的距离' if k==0 else None)
axes[3].axhline(.14,color='#d63937',ls='--',label='超过 14 cm 就取消这条路线并重试')
for lo,hi in [(1794885494.107,1794885496.127),(1794885500.227,1794885502.247),(1794885507.147,1794885509.167)]:
 for ax in axes:ax.axvspan(lo-a,hi-a,color='#d3d3d3',alpha=.55)
axes[1].set_ylabel('角速度 / rad/s');axes[2].set_ylabel('平移速度 / m/s');axes[3].set_ylabel('位置距离 / m');axes[3].set_xlabel('11:18:11.395 之后 / s')
for ax in axes:ax.grid(alpha=.2);ax.legend(loc='upper right',fontsize=10)
axes[3].set_ylim(0,.17);fig.suptitle('第二个任务起步：反复停转 → 离开固定转向点 → 等待 2 秒重试',fontsize=17)
axes[0].text(.01,.75,'灰色区：任务恢复等待 2 秒；第 21.69 秒才重新发出前进命令',transform=axes[0].transAxes,fontsize=11)
for text in fig.findobj(match=Text):
 prop=text.get_fontproperties();prop.set_file('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');text.set_fontproperties(prop)
fig.savefig(O/'pivot_stop_retry_timeline.png',dpi=150)
report='''# 2026-11-17 11点运行：原地踏步与重试审计

分析输入：web_console/4d79c41720934ab69bc6c1ec75eb04ec 的 MCAP、controller log、运行参数快照。只读分析；没有向机器人发指令。

## 已确认的原因

1. 原地转向的控制器每 50 ms 检查一次瞬时平移速度。超过 0.04 m/s 时，输出的线速度和角速度一起清零。转向中的机身移动、刹停和速度波动，使它不断进入 braking_for_pivot。程序位置：application/nav2_field_plugins/forward_segment_controller.cpp:121-125。
2. 同一转向段固定使用规划时的转向位置；离开该点 0.14 m 就 InvalidPath。其后行为树等待 2 秒，重新规划。这次 9 次抛出该错误。
3. 运动中重新规划仍继续执行原路径；新路径以规划开始时的位置为转向起点。规划耗时和刹停距离使新路径刚交给控制器就已无法满足 14 cm 限制。11:15:33 的实例：规划开始和转向点一致；1.237 秒后交接时已前进 70.8 cm，命令仍 1 m/s，立刻失败。11:18:46、53 与 11:19:29 三次交接已分别离点 6.2、5.7、10.9 cm，随后刹停又超过限制。

## 第二任务开头的重复转向

|真实时间|模式切换数|转向期间位置漂移|结果|
|---|---:|---:|---|
|11:18:11.395–14.096|9|约 13.8 cm|越出转向点范围，等待重试|
|11:18:16.261–20.212|13|约 14.0 cm|再次越出，等待重试|
|11:18:22.382–27.134|24|约 13.3 cm|再次越出，等待重试|
|11:18:29.280–33左右|19|约 11.3 cm|终于完成转向，开始前进|

以上位移是导航里程计位置变化。位置阈值判据使用到转向点的距离，不等于相邻端点的净位移。pivot_windows.json 提供逐帧数据。

## 与真实障碍、人工接管的区分

11:16:23.441 collision_monitor 进入 FootprintApproach，23.992 退出；11:16:23.762–24.010 控制器身体碰撞检查报错，24.010 patience exceeded。父任务提取的同刻 RGB 显示持电脑的人走到狗前方，应列为真实动态行人触发的避障/停车，再叠加控制恢复问题。

父任务的 11:15:33/39 图中也有近距离行人，11:18:43 图中有车。重规划的障碍触发与交接后失败是两件需要分别记录的事件。

两任务共有 2910 个底盘状态样本，fault 全为空、connected/armed/ready 均 True，control_mode 全是 normal。in_control False 存在于连续零指令后的释放控制；无底盘故障或状态模式切换证据。

## 旋转参考点检查

对六段 vx=0 的转向离线拟合“固定身体旋转中心偏置”。所有段的机身初始坐标均出现向后约 10–14 cm 位移，包含相反转向方向。分别拟合需要从 -0.76 m 到 +1.11 m 的横向偏置，无法由一个固定参考点解释；底盘原始状态的 body_velocity 同时有负 vx。应修正控制器的转向状态机，并按实际旋转中心验证坐标/速度模型，不能仅靠一个固定杠杆臂解释所有停转。数据见 pivot_geometry.json。

## 建议修改，尚未实施

1. 建立明确的刹停、稳定、连续转向、完成状态；进入原地转向前刹停一次，转向过程中避免用单帧 4 cm/s 值把角速度反复置零。使用反馈窗口、迟滞及真正平移异常判断，保留身体碰撞检查。
2. 新计划若以原地转向开头，先停止旧路线并等刹停，再从当前姿态规划；或者交接时重建当前位置到新路线的可碰撞验证连接。绝不能用规划开始的旧转向点直接要求还在运动的机器人执行。
3. 转向中位置有小幅变化时，在实时身体扫掠检查通过的前提下重新验证/更新旋转中心与后续连接。不能简单删 14 cm 限制或任意调大。
4. 保留真实行人/车辆碰撞停车。修复恢复状态与路线交接，减少由软件自相矛盾造成的 2 秒重试。
5. 仿真回放分别覆盖：静止开始转向、运动中新计划首段转向、两种转向方向的真实漂移和反馈速度、行人短暂挡路、转弯中车/台阶出现。验收统计停转次数、速度跳变、离线全身体碰撞和最终任务成功。

## 分析文件

small_topics.json；phase_segments.json；low_progress.json；error_windows.json；pivot_windows.json；pivot_geometry.json；transition_audit.json；summary_extra.json；pivot_stop_retry_timeline.png。
'''
(O/'REPORT.md').write_text(report)
