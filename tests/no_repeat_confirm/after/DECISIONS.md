# 导航 Agent：当前技术决定

更新：2026-11-11。操作入口见 [README](README.md)，接口定义见 [shared_interfaces](docs/shared_interfaces.md)。[交接手册](../docs/机器狗语言导航%20Agent：开发交接手册.md)保留初始设计和阶段背景。

## 执行链与地图

- Agent 通过十个语义工具查询地点、请求预览与管理任务；执行器是 Nav2 action 的单一调用方。ROS 后端与评测模拟后端共用工具契约。任务状态取自实际 action、定位与底盘反馈；只读答复可以按工具字段直接生成。
- **栅格**：`grid_nav.launch.py` / `grid_stack.launch.py` 读显式 `map_meta.yaml`，以引用的标注和 `approach_pose` 定义命名目标。直接用 NavFn/MPPI，速度话题默认隔离、底盘桥可选；固定地图不热切换，路段管理工具返回不可用。独立 grid 默认 B；户外 runner 明确选 stride4 的六地点包。多边形表示地点范围，停靠姿态是单独字段。见 [grid_navigation](docs/grid_navigation.md)。
- **路网**：保留样例、仿真和旧入口。地图包校验版本、uint16 ID、边端点和 Free 格停靠姿态。禁行类别（如楼梯）在副本里移除，避免“重开路段”恢复禁行边；仅经禁行边可达时给出 `ROUTE_ONLY_VIA_FORBIDDEN_EDGES`。路网地图切换或关路需要重算时重发同目标，保留 task_id 并用代次隔离旧回调。
- Jazzy 路网行为树取自 Kilted，适配记录在 `src/dog_nav_bringup/behavior_trees/navigate_on_route_graph_w_recovery.xml`。使用 ComputeRoute；整数百分比 `speed_limit` 与 DistanceScorer 的小数读取分开。路网默认组件模式，栅格默认独立进程。仿真 `map→odom` 使用 Gazebo 真值，组件容器同时接收配置以覆盖内部 costmap。

## 定位与现场控制

- 以[定位与地图对齐契约](docs/localization_health.md)为准：每帧 native_info 和导航对齐状态分开，单帧未匹配不清空锚点。FAST 提供连续 odom；现场会话和 workbench 按各自配置指定唯一 `map→odom` 发布者。
- 底盘桥转接 Lite3 的 UDP 速度和反馈，启动时不授权；执行器另外检查底盘是否 armed/ready，故障走 `BASE_FAULT`。见 [lite3_base_bridge](docs/lite3_base_bridge.md)。户外 profile 的普通 Omni 上限为 vx 1.0 m/s、vy ±0.5 m/s、wz 0.4 rad/s，控制器、smoother 和桥共用配置；工作台高速模式证据单列。
- 按 [two_terminal_start](docs/two_terminal_start.md) 启动和收尾。`/arm` 单独授权；`/stop` 先 disarm 再 cancel，不经过模型。普通中文走 Agent/Guard。站立障碍使用 RTAB 分类点标记、原始雷达射线清除并保留 FrontStop，现场软件停车与遥控急停分开。
- 用户级 systemd 中 `dognav-nav` 等 Nav2 与执行器就绪，默认 90 s；`dognav-agent` 等模型，`dognav-llm` 不是执行任务的硬依赖。服务操作及日志见 [README](README.md#作为服务运行systemd-用户级不需要-sudo)。

## 模型与约束

- 默认 Qwen3.5-4B / qwen3_coder（2026-11-16），关闭 thinking，16k 上下文；原 30B 权重与停止容器保留。USB-C 旧供电实测在约 86 W 断电，电池评测峰值约 102 W；现场先验证整条供电链。
- 用户明确要求导航或更换目的地时，目标唯一且预览成功后同轮提交，不再按距离或新目标重复确认。更换目标先成功预览，再取消旧任务并提交新任务。仅查询不改变任务，歧义仍由用户选择。Guard 校验本次会话已取得的 ID、成功预览及歧义；任务动作宣称必须由当轮成功工具支持。显式停车走独立操作入口，避免依赖模型选工具。
- 历史在预算内只追加以保持 vLLM 前缀缓存；超过默认 4000 估算 token / 30 轮时压至约半预算。保留最近原文，逐级精简旧工具结果，并用代码生成会话备忘。证据见 [模型评测](eval/results/) 和 [长对话对照](eval/results/long_dialogue/)。

## 保留证据

| 主题 | 入口 |
|---|---|
| 软件接线、合成输入、静态停靠点 | [栅格验证](docs/grid_navigation.md)、`runs/software_session_flow/`、`runs/arrival_pose_validation/`、`runs/stride4_arrivals/` |
| 两终端、同步与无授权静止联测 | [两终端验证](docs/two_terminal_start.md)、[现场静止联测](../runs/field_readiness_live/REPORT.md) |
| 侧向与速度证据 | [Omni 软件验证](../runs/omni_navigation/REPORT.md)、[Web 速度验证](../runs/web_speed/REPORT.md)、[高速直行](../runs/high_speed_navigation/REPORT.md)、[高速航向与停车](../runs/high_speed_heading/REPORT.md) |
| 现场中部石柱任务 | [现场复盘](../runs/stone_arrival/REPORT.md)：该任务 208 中止，使用保存静态图的 NavFn 复核 9/9 成功；动态层失败现场输入未录全。 |
