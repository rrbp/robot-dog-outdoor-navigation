# navigation_agent：机器狗语言导航

语言指令 Agent 与 Nav2 执行器支持栅格和路网。户外操作优先读[两终端入口](docs/two_terminal_start.md)、[现场配置与日志](docs/outdoor_field_start.md)和[定位与地图对齐](docs/localization_health.md)；下方通用命令保留给样例、仿真与原路网入口。当前取舍见 [DECISIONS](DECISIONS.md)，共享契约见 [shared_interfaces](docs/shared_interfaces.md)，初始设计见[交接手册](../docs/机器狗语言导航%20Agent：开发交接手册.md)。

## 目录

```text
navigation_agent/
  DECISIONS.md                 技术决定、理由、核实和验收结果
  docs/shared_interfaces.md    与建图模块共用的接口说明
  docs/lite3_base_bridge.md    真机（Lite3）只读检查结果和底盘桥接设计草案
  src/dog_nav_interfaces/      自定义消息和服务
  src/dog_nav_map/             地图包加载与校验（validate_map）；routable_graph：去掉楼梯等禁行边后给 Route Server 的路网
  src/dog_nav_nodes/
    place_registry.py          地名查询服务
    nav_executive.py           前置检查、发目标、状态记录与事件、关路、地图切换
    fake_localization.py       模拟 /localization/status
    sim_ground_truth.py        仅仿真：Gazebo 真值 → map->odom
    textmatch / roads / geometry / tasks.py   不依赖 ROS 的逻辑（有单元测试）
    test/test_logic.py         单元测试
  src/dog_nav_bringup/
    config/nav2_params.yaml    Nav2 参数（机器人相关值暂为仿真 TurtleBot4 的）
    config/agent_params.yaml   手册 6.2 的可调参数（ROS 参数文件）
    behavior_trees/            路网行为树（Nav2 kilted 版适配 Jazzy，5 处修改）
    urdf/                      仿真用 TurtleBot4 + 真值位姿插件
    launch/nav2.launch.py      Nav2（无 AMCL；默认所有服务器在一个进程里）
    launch/executive.launch.py place_registry + nav_executive
    launch/robot.launch.py     真机：Nav2（叠加 nav2_params_lite3.yaml）+ 底盘桥接 + place_registry + nav_executive
    config/lite3_base.yaml     底盘桥接参数（地址、限速、看门狗）
    config/nav2_params_lite3.yaml  Lite3 的 Nav2 覆盖层（外形、速度、雷达点云）
    launch/sim_nav.launch.py   无界面 Gazebo 仿真 + Nav2 + 模拟定位 + 我们的节点
  src/dog_nav_base/            真机底盘桥接（Lite3）：/cmd_vel ↔ jy_exe UDP，/odom、/dog/base_state；fake_lite3 假机器狗
  src/dog_nav_agent/           agent_core：大模型 + 工具调用
    tools.py / prompt.py       10 个工具的 JSON Schema、系统提示词
    guard.py / agent.py        代码里的硬性约束、工具循环（含“说了没做”拦截）
    history.py                 对话历史压缩（只追加，超预算时一次性压缩 / 丢弃并生成备忘）
    llm.py                     本地 vLLM 客户端（OpenAI 兼容接口）
    backend_ros.py             调用真实 ROS 服务
    mock_backend.py            评测用模拟后端
    agent_node.py              ROS 节点：/agent/user_text → /agent/reply
    evaluate.py                评测脚本
  eval/testset.yaml            评测集（63 个用例 68 轮）
  eval/longset.yaml            长对话评测（一次 28 轮的会话，测历史压缩）
  eval/results/                评测报告
  scripts/install_docker.sh    安装 Docker + NVIDIA 运行时（需 sudo，已执行过）
  scripts/serve_vllm.sh        启动 vLLM 容器 dognav-vllm（127.0.0.1:8000）
  scripts/run_nav.sh           dognav-nav 服务的启动脚本（等 Nav2 active，超时自动重启）
  scripts/install_services.sh  安装 systemd 用户级服务
  systemd/                     dognav-llm / dognav-nav / dognav-agent 服务和设置模板 dognav.env
  tools/make_sample_map.py     生成样例地图包
  maps/sample/                 样例地图包，current -> sample-v2（v2 加了只能走台阶到的“看台”，用来测楼梯禁行）
  build/ install/ log/         colcon 生成，不进 Git
```

## 构建

```bash
cd ~/outdoor_navigation/navigation_agent
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## 常用命令

```bash
# 重新生成并校验样例地图包
python3 tools/make_sample_map.py
ros2 run dog_nav_map validate_map maps/sample/current

# 启动仿真 + Nav2 + 我们的节点（无界面；约 20 s 后出现 "Managed nodes are active"）
ros2 launch dog_nav_bringup sim_nav.launch.py

# 另开终端：通过 nav_executive 去东门
ros2 service call /place_registry/find_place dog_nav_interfaces/srv/FindPlace "{query: 东门}"
ros2 service call /nav_executive/preview_route dog_nav_interfaces/srv/PreviewRoute "{place_id: east_gate}"
ros2 service call /nav_executive/start_navigation dog_nav_interfaces/srv/StartNavigation "{place_id: east_gate}"
ros2 service call /nav_executive/get_nav_status dog_nav_interfaces/srv/GetNavStatus "{task_id: ''}"
ros2 topic echo /nav_executive/events

# 关路 / 开路（edge_ids 先用 find_road 查）
ros2 service call /nav_executive/find_road dog_nav_interfaces/srv/FindRoad "{query: 中央大道}"
ros2 service call /nav_executive/close_road dog_nav_interfaces/srv/CloseRoad "{edge_ids: [104,105,106,107], reason: 施工, ttl_min: 0}"
ros2 service call /nav_executive/reopen_road dog_nav_interfaces/srv/ReopenRoad "{edge_ids: [104,105,106,107]}"

# 模拟定位状态
ros2 param set /fake_localization state LOST

# 大模型服务（约 2.5 分钟就绪；停止：docker rm -f dognav-vllm）
scripts/serve_vllm.sh Qwen3-30B-A3B-Instruct-2507-FP8
curl -s 127.0.0.1:8000/v1/models

# 评测（模拟后端，不需要仿真）；--set 可临时改参数，例如 --set history_token_budget=2000
ros2 run dog_nav_agent evaluate --testset eval/testset.yaml --out eval/results/<名字>.md
ros2 run dog_nav_agent evaluate --testset eval/longset.yaml --out eval/results/<名字>_long.md

# 文字对话（需要 executive 在运行；也可以直接在终端输入）
ros2 run dog_nav_agent agent_node --ros-args --params-file src/dog_nav_bringup/config/agent_params.yaml
ros2 topic pub --once /agent/user_text std_msgs/msg/String "{data: 带我去东门}"

# 单元测试
python3 -m pytest src/dog_nav_nodes/test src/dog_nav_agent/test   # test_history.py: 历史压缩
```

## 作为服务运行（systemd 用户级，不需要 sudo）

```bash
scripts/install_services.sh                       # 安装 / 更新服务文件；设置在 ~/.config/dognav/dognav.env
systemctl --user start dognav-llm dognav-nav dognav-agent
systemctl --user status 'dognav-*'
tail -f ~/.local/state/dognav/nav.log             # 日志：llm.log / nav.log / agent.log
systemctl --user stop dognav-agent dognav-nav dognav-llm
```

- 启动顺序：`dognav-nav` 在 Nav2 active、nav_executive 上线后才算就绪，90 s 内没就绪会自动重启；`dognav-agent` 在它之后启动，并自己等大模型就绪；`dognav-llm` 独立，停掉它导航不受影响。
- 仿真里用服务：把 `dognav.env` 里的 `DOGNAV_LAUNCH` 改成 `sim_nav.launch.py`。
- 开机自启：`scripts/install_services.sh --enable`，并且需要一次 `sudo loginctl enable-linger zhaolab`（否则没人登录时用户级服务不运行）。目前**没有**启用。
- `dognav.env` 里的 `ROS_DOMAIN_ID` 要和建图模块、机器狗底盘一致。

## 原路网真机入口（Lite3）

```bash
ros2 launch dog_nav_bringup robot.launch.py              # 底盘桥接启动时不授权，不发任何报文
ros2 service call /lite3_base_bridge/arm std_srvs/srv/Trigger     # 现场确认安全后授权
ros2 service call /lite3_base_bridge/disarm std_srvs/srv/Trigger  # 取消授权（零速 + 交还手动）
ros2 topic echo /dog/base_state
```

没有授权或机器狗没就绪时，nav_executive 拒绝出发（BASE_NOT_READY）；导航中底盘出故障会取消任务（BASE_FAULT）。真机前提（小脑 network.toml 要把状态发给算力盒）、协议、安全规则和没有真机时用假机器狗测试的方法见 [docs/lite3_base_bridge.md](docs/lite3_base_bridge.md)。软件停车不是急停，真机测试必须有人拿遥控器。

**供电**：跑大模型时整机峰值约 100 W。用 USB-C 电源时曾在约 86 W 整机断电，改电池供电后正常，见 DECISIONS.md。

仿真第一次运行前，Gazebo 需要 depot 模型缓存（`~/.gz/fuel/.../depot/6/`，已装好）。Nav2 偶尔会卡在启动（Fast DDS 丢失 lifecycle 应答）：现在默认组件模式运行以减少这种情况；手动运行时如果约 30 s 还没出现 "Managed nodes are active"，停掉重启即可，作为服务运行时会自动重启。见 DECISIONS.md。

## 原路网仿真里程碑

| 阶段 | 状态 |
| --- | --- |
| 0. 环境核查 | 完成 |
| 1. 接口包 | 完成 |
| 2. 假地图包 + Nav2 仿真 | 完成 |
| 3. place_registry + nav_executive | 完成 |
| 4. 大模型 + agent_core | 完成（推荐 Qwen3-30B-A3B-Instruct-2507-FP8 + hermes，评测见 eval/results/） |
| 5. 端到端 | 仿真中完成；systemd 服务已写好并测试，未设开机自启；真机待接入 |

## 栅格模式（2026-11-09）

独立栅格导航与Agent执行器入口、上游YAML协议及非运动验证见 [docs/grid_navigation.md](docs/grid_navigation.md)。新入口grid_nav.launch.py/grid_stack.launch.py，旧路网入口和服务默认保持原配置。
