from pathlib import Path
import json, hashlib
root=Path('/home/zhaolab/outdoor_navigation')
out=root/'runs/no_repeat_confirm_20261116'
src=root/'navigation_agent/src/dog_nav_agent/dog_nav_agent'
installed=root/'navigation_agent/install/dog_nav_agent/lib/python3.12/site-packages/dog_nav_agent'
checks={name:(src/name).read_bytes()==(installed/name).read_bytes() for name in ['agent.py','guard.py','prompt.py','tools.py']}
checks['agent_params.yaml']=(root/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml').read_bytes()==(root/'navigation_agent/install/dog_nav_bringup/share/dog_nav_bringup/config/agent_params.yaml').read_bytes()
assert all(checks.values()),checks
(out/'installed_files.json').write_text(json.dumps(checks,indent=2))
first=json.loads((out/'real_model.json').read_text())
additional=json.loads((out/'real_model_additional.json').read_text())
smoke=json.loads((out/'installed_smoke.json').read_text())
cases=[r for r in first['cases'] if r['name']!='ambiguous']+additional['cases']
assert len(cases)==10 and all(r['passed'] for r in cases)
assert smoke['passed']==smoke['total']==1
rows='\n'.join(f"| {r['text']} | {' → '.join(c['name'] for c in r['output']['calls'] if not c['blocked'])} | 通过 |" for r in cases)
report='''# 明确导航指令不再重复确认 — 2026-11-16

已修改并编译安装 dog_nav_agent、dog_nav_bringup。当前本地模型 Qwen3.5-4B。

## 交互行为

- 明确说“带我去东门”等导航指令：查询地点、成功预览路线后，同一轮直接提交导航。长距离也不再次询问是否出发。
- 明确改目的地：先预览新路线，成功后取消旧任务并提交新目标，同一轮完成。新目标不明确或预览失败时保留旧任务。
- 仅询问距离、时间、地点信息，不提交导航。查询结果存在多个歧义候选时，仍需选择具体地点。
- 定位、底盘授权、路线可达性检查保留；工具拒绝时向用户解释实际原因。
- 旧 confirm_distance_m 参数为兼容而保留，已不参与判断。

## 修改位置

navigation_agent/src/dog_nav_agent/dog_nav_agent/{prompt.py,guard.py,tools.py,agent.py}：统一提示词、工具描述和代码门控。同步更新配置注释、DECISIONS.md、单元测试及评测用例。逐文件备份、路径及校验值见 deployment.json。

## 验证

- Agent 回归测试：68 项通过。
- 编译安装：2 个包成功。4 个安装后的 Python 文件和配置与源码一致，见 installed_files.json。
- 真实 4B 模型 + 生产 AgentCore + 模拟工具后端：10 个有效场景通过，表格如下。
- 另用安装目录中的程序调用真实 4B：“带我去东门”完成 find_place → preview_route → start_navigation；回复“导航目标已接受，正在规划”。见 installed_smoke.json。
- 测试未连接真实导航执行后端，未向真实 Nav2 或底盘发送目标/运动指令。

| 输入 | 实际工具链 | 结果 |
|---|---|---|
'''+rows+'''

其中长距离场景通过模拟工具返回 600 米路线；定位 LOST 场景调用 start_navigation 后由模拟后端拒绝，未接受任务。改目的地和活动任务查询使用模拟的已有任务。

首次“带我去门口”用例原计划测试歧义，但模拟地点查询实际只返回一个不歧义的模糊候选（图书馆，分数 0.72），因此它不能验证多候选选择。该原始记录保留于 real_model.json。改用确实返回三个歧义候选的“带我去门”后，模型询问用户选择，未启动导航；见 real_model_additional.json。此次未修改模糊地点检索算法。

## 使用

启动命令不变。新启动的 Agent 进程使用新规则；已存在的 Agent 进程需退出并重新启动才能载入。4B 模型服务无需重启。以上验证覆盖本报告中的输入，工具选择仍由模型生成。

## 回退

按 deployment.json 将 before_* 备份恢复至对应源码文件，随后重新构建 dog_nav_agent 和 dog_nav_bringup。不要覆盖其他独立修改。
'''
(out/'REPORT.md').write_text(report)
print(json.dumps({'installed_files':checks,'real_model_cases':len(cases),'installed_smoke':smoke['passed']},ensure_ascii=False))
