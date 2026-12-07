from pathlib import Path
import json,hashlib,tarfile,os
from datetime import datetime,timezone,timedelta
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nov16_current_recheck_20261117'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
initial=json.loads((A/'current_source_manifest.json').read_text())
assert all(sha(R/p)==v for p,v in initial.items()),'production source changed'
assert (A/'planner/REPORT.zh.md').is_file()
tr=json.loads((A/'tracking/summary.json').read_text());ob=json.loads((A/'obstacles/summary.json').read_text());cm=json.loads((A/'collision_monitor/result.json').read_text())
hist=json.loads((A/'agent_state_history.json').read_text());state=json.loads((A/'agent_state_integration.json').read_text())
assert cm['passed'] and state['concurrent_resume_sends_one_goal']
assert hist['samples']==9050 and hist['legacy_vs_new_mismatches']==0
assert tr['recorded_input']['rpp']['calls']==1280
assert ob['current_body_clearance']['executed']['body_intersection_samples']==0
assert ob['lidar_only_body_clearance']['executed']['body_intersection_samples']>0
manifest={'completed_at':datetime.now(timezone(timedelta(hours=8))).isoformat(),'production_unchanged':True,'production_source_sha256':initial,'inputs':{str(p.relative_to(A)):sha(p) for p in (A/'inputs').glob('*.json')},'ros_domains':{'operations_and_monitor':193,'rgbd_closed_loop':194,'controller':195,'planner':196},'motion_sent_to_real_robot':False,'synthetic_domains_only':True}
(A/'validation_manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
# The source alias was retained in the old fixture's reporting field. Preserve
# its original report, and record the exact input actually read by this run.
(A/'input_provenance.json').write_text(json.dumps({'agent_state_history_input':str(A/'inputs/recheck_ops.json'),'legacy_report_source_alias':hist['source_extraction'],'input_sha256':sha(A/'inputs/recheck_ops.json')},indent=2))
b=tr['closed_loop']['10']['baseline'];n=tr['closed_loop']['10']['rpp']
s=f'''# 用 11 月 16 日历史数据验证当前导航方法

本次已重新运行当前生产代码，对照 11 月 16 日上午、13 点、17 点和 21 点的代表性问题窗口。结论是：起步选路、头朝前跟踪、指令延迟和 RGB-D 路沿绕行有明确改善；上午起点与障碍格相交的问题仍存在。生产代码未修改，没有让真实机器狗运动。

本次实验分为三类：对同一历史地图重新规划；给原生控制器输入当时相同的位姿、速度和地图；由当前 Nav2 指令驱动合成底盘，比较运行轨迹。每项结果按实际实验类别列出。

**1．下午 17 点起步先偏向一侧：规划明显改善**

使用同一当时全局代价地图、起点和目标：旧路线前 10 米横向变化 4.088 米，当前为 0.631 米；全程规划长度 87.471→85.050 米。当前路线通过完整身体及连续采样检查。关闭新增完整直连功能后，原生规划器重算恢复旧路线对应指标，确认这项变化来自新的选路处理。

13 点初始路线原本前段就直行；当前路线全长约 64.369→62.967 米，主要减少后段绕曲。没有把它算作起步横移改善。

[各会话与规划验证](planner/REPORT.zh.md) · [实际规划输出](planner/native_results.json) · [会话索引](planner/session_inventory.json)

**2．21 点第二任务的 S 摆直线路段：头向和转向更稳定**

原生控制器使用当天同一段约 29 米路线、同一初态和同一个合成底盘模型；速度上限均为 1.0 m/s：

|指标|11.16 旧方法|当前方法|
|---|---:|---:|
|显著左右转向换向次数|{b['yaw_reversals_gt_08']}|{n['yaw_reversals_gt_08']}|
|最大头向误差|{b['heading_max_deg']:.2f}°|{n['heading_max_deg']:.2f}°|
|最大角速度指令|{b['angular_peak']:.4f} rad/s|{n['angular_peak']:.4f} rad/s|
|横向误差 RMS|{b['rms']*100:.3f} cm|{n['rms']*100:.3f} cm|
|走完截取路段|{b['arrival_s']:.2f} s|{n['arrival_s']:.2f} s|

明显改善的是反复转向减少、头向稳定及前进连续性；1 m/s 的横向 RMS 基本保持同量级。显著换向按剔除绝对值不超过 0.08 rad/s 的命令后统计符号变化。表中终点是截取路段终点。

另外，把当时实际位置、实际速度、局部地图直接输入两种原生控制器，各运行 1280 帧。在 148 帧“已靠近路线但头仍偏着”的样本中，输出已朝回正方向的次数从 76→126；正在回正或刹掉错误方向转动的次数从 142→148。当前横移指令始终为 0。

闭环模型没有完整复现当天实机约半米的 S 摆幅度，因此这里的厘米误差属于同模型对照结果。真实状态逐帧输入用来直接检查当时条件下的纠偏指令。

这段定位变换固定、没有原地转向段，本次结果与此前 RPP 验收数组逐项一致。改善主要来自前向几何跟踪及降低指令链延迟；最新的定位接回、途经转向修改在该段没有触发。

![历史路线上的控制对照](tracking/tracking_comparison.png)

[控制对照报告](tracking/REPORT.zh.md) · [全部数值](tracking/summary.json)

**3．21 点台阶片段：RGB-D 改变了绕行结果**

重新解码 7 个原始 mcap，当前融合模块处理 908 条雷达／深度事件。纯雷达对所选路沿识别 0 格，加入 RGB-D 后为 102 格；首次识别在北京时间 21:27:37.414，比日志中控制解除的 21:27:46.482 早 9.07 秒。

随后运行当前完整 Nav2，两组地图、起终点、规划与控制设置相同，只改变是否提供 RGB-D 地形：

|结果|只提供雷达地形|提供雷达＋RGB-D 地形|
|---|---:|---:|
|自动重规划|0 次|1 次|
|加入地形后发现原路被堵|无|{ob['auto_replan_delay_s']:.3f} 秒|
|执行轨迹与该路沿相交的身体采样|160|0|
|执行机身到该路沿最小净距|0|{ob['current_body_clearance']['executed']['minimum_clearance_m']:.3f} 米|

全局和局部地图均收到路沿障碍。当前新路线的机身最小净距为 0.712 米，模拟执行为 0.625 米，侧向指令为零、没有倒退。测试越过局部路沿后主动取消。纯雷达组也使用当前控制器，用来单独验证 RGB-D 对绕行的作用。

![RGB-D 是否改变绕行结果](obstacles/rgbd_current_ablation.png)

[真实数据重算与闭环报告](obstacles/REPORT.zh.md) · [逐项结果](obstacles/summary.json)

**4．指令链和人工接管后的交互**

重建当天 20 Hz 速度输入、10 Hz 且滞后 36 ms 的定位 TF 节奏，运行两组原生 CollisionMonitor。保持相同障碍和身体输入，只比较原来的坐标等待设置与当前设置：

- 输出频率：{cm['before']['hz']:.2f}→{cm['after']['hz']:.2f} Hz。
- 输入到输出延迟中位数：{cm['before']['latency_ms_p50_p95_max'][0]:.2f}→{cm['after']['latency_ms_p50_p95_max'][0]:.2f} ms；P95：{cm['before']['latency_ms_p50_p95_max'][1]:.2f}→{cm['after']['latency_ms_p50_p95_max'][1]:.2f} ms。
- 两组遇障减速、身体重叠停车、障碍移走恢复均通过。

当前真实执行器配合模拟 Nav2／底盘服务验证通过：暂停后查询不自动恢复；明确恢复从新位置规划；明确新目的地替换已暂停任务；新请求被拒时保留原暂停目标；取消发生在接单前时，迟到的目标也被取消。

对当天 9050 条底盘状态重新计算，原有实测超限判定没有改变；降低指令速度也不改变实测异常阈值。21:27:46 的超限仍会触发保护，这项没有通过关闭保护来改善导航。

[原生指令链结果](collision_monitor/result.json) · [执行器交互结果](agent_state_integration.json) · [9050 条状态复核](agent_state_history.json) · [实际输入来源](input_provenance.json)

**5．没有改善的片段与范围**

上午 11:21 没有保存规划路径及原始导航目标，本次完成了实际起点的身体检查。旧机身和当前机身都与当时全局地图中的同一个占据格相交，所以尺寸调整和新的选路策略没有消除这个起点问题。相关诊断探针不计入有效路线或任务成功率，具体起点检查及规划取整现象见规划报告。

本次验证覆盖代表性故障窗口，没有把它表述为重走整天所有导航任务。测试脚本和证据保存在 `tests/nov16_current_recheck/`、`runs/nov16_current_recheck_20261117/`。[生产代码未变与输入哈希](validation_manifest.json)。
'''
(A/'REPORT.zh.md').write_text(s)
with tarfile.open(A/'review_artifacts.tar.gz','w:gz') as t:
 for p in A.rglob('*'):
  if not p.is_file() or p.name=='review_artifacts.tar.gz' or 'inputs' in p.relative_to(A).parts:continue
  if p.suffix in ('.md','.png','.json') and p.stat().st_size<2_000_000 and p.name not in ('extracted.json','commands.json','samples.json','events.json','trajectory.json','plans.json'):
   t.add(p,arcname=str(p.relative_to(A)))
os.sync();print(json.dumps({'report':str(A/'REPORT.zh.md'),'archive_bytes':(A/'review_artifacts.tar.gz').stat().st_size,'source_unchanged':True},ensure_ascii=False))
