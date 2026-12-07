from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
p=root/'application/web_console/README.md';s=p.read_text();marker='## 网页启动模型与现场 Agent\n'
assert marker in s
s=s.replace(marker,marker+'\n当前共享本地模型为 **Qwen3.5-4B**（2026-11-16 切换），权重位于 `/home/zhaolab/models/Qwen3.5-4B`；网页与双终端入口一致，启动方式不变。原 30B 权重与停止的容器保留。工具调用与已知额外确认行为见[切换记录](../../runs/qwen4b_switch_20261116/REPORT.md)。\n',1);p.write_text(s)
p=root/'AGENTS.md';s=p.read_text();marker='## Current entry points\n';assert marker in s
s=s.replace(marker,marker+'\n- **Shared local model (2026-11-16):** workbench, field-session scripts and installed user-service defaults select the existing `Qwen3.5-4B`, text-only, qwen3_coder tools, 16k context, GPU budget 0.30. Service is running on localhost 8000; old 30B weights and stopped container `dognav-vllm-30b-before-20261116` are preserved. Six lifecycle checks and three real-map list-place queries pass. Real-model/mock-backend single-turn tools pass 6/7: direct navigation asks an extra confirmation; the confirmed second turn starts the mock task. Voice text streaming works, with unsupported weather/news capability claims still observed. No hardware motion or audio ran. [Switch and evidence](runs/qwen4b_switch_20261116/REPORT.md).\n',1);p.write_text(s)
