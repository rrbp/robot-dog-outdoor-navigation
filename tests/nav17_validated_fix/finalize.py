from pathlib import Path
import json,hashlib,os,difflib,tarfile
from datetime import datetime,timezone,timedelta
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nav17_validated_fix_20261117'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
applied=json.loads((A/'applied_manifest.json').read_text())
assert all(digest(R/p)==v['after_sha256'] for p,v in applied.items())
probe=json.loads((A/'installed_runtime_probe.json').read_text());assert probe['all_applied_source_hashes_match']
assert 'PASS:' in (A/'installed_profile_check.log').read_text()
smoke=json.loads((A/'integration/installed_first_gain056/report.json').read_text())
assert smoke['prefix_complete'] and not smoke['timed_out'] and smoke['action_status']==5
assert max(abs(v) for v in smoke['final_command'])<1e-6
assert json.loads((A/'integration/installed_first_gain056/independent_body_check.json').read_text())['static_body_collision_samples']==0
agent=json.loads((A/'candidate_agent/source_hashes.json').read_text())
agent_files=['navigation_agent/src/dog_nav_agent/dog_nav_agent/'+s for s in ('agent.py','guard.py','prompt.py')]
agent_expected=['a2989296f67241a0f434f0ba28ed05c95a16606f5506cecd3121ba075e396cd3','7c833c607ef9df72b370d49b30e03c7ba42234a159db4ae68707194249528327','2bc622a22520037c8d8b63162ead4bf1755af5987d1736a939b6d351d43ec3e0']
for rel,sha in zip(agent_files,agent_expected):
 assert digest(R/rel)==sha
 installed=R/'navigation_agent/install/dog_nav_agent/lib/python3.12/site-packages/dog_nav_agent'/Path(rel).name
 assert digest(installed)==sha
installed_files=list(probe['installed_hashes'])+['install/outdoor_navigation/lib/python3.12/site-packages/outdoor_navigation/field_profile.py','install/outdoor_navigation/share/outdoor_navigation/scripts/outdoor_field_session.py']
deployment={'completed_at':datetime.now(timezone(timedelta(hours=8))).isoformat(),'source_files':applied,'installed_files':{p:digest(R/p) for p in installed_files},'profile_check':'passed','installed_prefix_smoke':smoke,'hardware_motion_commands_sent':False,'agent_source_and_install_hash_match':True,'unresolved_pressure_case':'tight_curve_cm/comparison.json'}
(A/'deployment_verified.json').write_text(json.dumps(deployment,indent=2,ensure_ascii=False))
parts=[]
for rel in list(applied)+agent_files:
 b=A/'baseline'/rel
 before=b.read_text().splitlines(True) if b.exists() else []
 after=(R/rel).read_text().splitlines(True)
 parts.extend(difflib.unified_diff(before,after,fromfile='a/'+rel,tofile='b/'+rel))
(A/'applied_changes.patch').write_text(''.join(parts))
report=A/'REPORT.zh.md';s=report.read_text();start=s.index('**部署状态');end=s.index('**1．')
s=s[:start]+'''**部署与安装验证：已完成**

- 已合入 Planner、Controller、Agent 及两入口的诊断录制主题；冻结源码哈希逐项核对后修改，备份和最终差异均保留。见 [部署记录](deployment_verified.json)、[源码差异](applied_changes.patch)。
- `nav2_smac_planner`、`outdoor_nav2_field_plugins`、`outdoor_navigation` 三个包构建完成；Agent 已单独构建并再次通过 84 项测试。
- 网页与终端入口生成的配置逐字节相同，源文件和安装文件相同；禁止自动授权、禁止自动下达目标和两个新增记录主题的检查均通过。[入口检查日志](installed_profile_check.log)。
- 从运行进程实际加载的共享库确认，使用生产安装的新版规划器和控制器。[运行时库检查](installed_runtime_probe.json)。
- 安装后另跑相同地图、0.56 合成响应增益的前 15 米闭环：一条路线、横移及倒退指令为零、身体与静态占据格相交为零。主动取消后按现有减速配置约 1.21 秒输出归零。[安装后验证](integration/installed_first_gain056/report.json)。
- 启动方式保持不变：`bash /home/zhaolab/outdoor_navigation/application/web_console/run.sh`。下次启动网页会加载新版本。本轮没有启动真实底盘桥接或发送运动命令。

下文“候选”是对照测试阶段的命名；其中最终候选已经安装。紧弯压力场景仍按未通过单列。

'''+s[end:]
s=s.replace('全局和局部地图都检测到对应障碍，计数各为 1512。','全局和局部地图均确认对应障碍已经进入。')
s=s.replace('该场景暴露的是两版普通路线跟踪、平滑后运动响应和碰撞判定之间仍存在的问题；本轮没有调整 Collision Monitor 参数。','同一紧弯再用固定步长逐帧对照，两版全部位姿、速度和指令的最大差仅为 1.11×10⁻¹⁶，确认本轮控制逻辑没有改变这项行为。完整 ROS 链中取样相差 50 毫秒；毫米级格角部侵入仍列为两版共有的压力场景问题。本轮没有调整 Collision Monitor 参数。')
s=s.replace('最终运行结果由主任务安装后补入部署状态。','最终检查已通过，结果见本文开头的部署状态。')
report.write_text(s)
keep=[report,A/'deployment_verified.json',A/'applied_manifest.json',A/'applied_changes.patch',A/'production_build.log',A/'installed_profile_check.log',A/'installed_runtime_probe.json',A/'agent_applied.json',A/'agent_installed_tests.xml']
for folder,patterns in {
 'candidate_planner':['REPORT.zh.md','final_results.json','smac_forward_direct_manifest.json','smac_forward_direct_delta.patch','candidate_profile_overlay.yaml','planner_comparison_selected.png'],
 'candidate_controller':['REPORT.md','TRANSITION_REPORT.md','verification.json','transition_verification.json','transition_independent_review.json'],
 'planner_review':['FINAL_REVIEW.json','pivot_final_wide_results.json','pivot_final_swept_fixture.json'],
 'candidate_agent':['REPORT.zh.md','source_hashes.json','agent.patch'],
 'candidate_agent/results':['summary.json','baseline_real_model.json','candidate_real_model.json','baseline_existing.xml','candidate_existing.xml','baseline_new.xml','candidate_new.xml'],
 'tight_curve_cm':['REPORT.zh.md','comparison.json','deterministic_comparison.json'],
 'tight_curve_cm/baseline':['report.json'], 'tight_curve_cm/candidate':['report.json']
}.items():
 keep += [A/folder/p for p in patterns]
for folder in ['final_first','final_second','baseline_second','controller_second','baseline_first_gain056','installed_first_gain056','installed_runtime_probe']:
 keep += [p for p in (A/'integration'/folder).glob('*.json') if p.name in ['report.json','independent_body_check.json']]
archive=A/'review_artifacts.tar.gz'
with tarfile.open(archive,'w:gz') as t:
 for p in keep:
  if p.exists():t.add(p,arcname=str(p.relative_to(A)))
 t.add(R/'tests/field_logging/verify_shared_field_profile.py',arcname='tests/field_logging/verify_shared_field_profile.py')
os.sync()
print(json.dumps({'completed_at':deployment['completed_at'],'artifact_archive':str(archive),'artifact_bytes':archive.stat().st_size,'applied_source_files':len(applied)+len(agent_files)},ensure_ascii=False,indent=2))
