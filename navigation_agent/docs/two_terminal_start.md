# 两终端户外导航（2026-11-10）

两个终端均先SSH进入黑盒，再执行下面命令。当前地图为 `/home/zhaolab/outdoor_navigation/maps/lite3_480s_stride4/map_meta.yaml`，六地点停靠点已配置。前进上限1.0m/s，左右侧移各0.5m/s，转向0.4rad/s，各轴上限独立。

## 终端一：启动整个系统

```bash
cd /home/zhaolab/outdoor_navigation
bash application/scripts/run_outdoor_field_test.sh
```

该命令自动配置ROS环境、启动或复用本地Qwen3-30B模型、等待模型接口及已配置开机自启的时间同步服务就绪，再启动实时传感器、定位、Nav2、Agent、未授权底盘桥与MCAP日志。模型初次加载可能需要数分钟，设备离线时会显示等待时间同步。已有模型服务就绪时直接复用，不重复加载。

不会自动arm或发目标。定位程序会尝试自动匹配保存地图，成功与否需在现场检查；新图真实未知位置重定位仍未现场验收。

## 终端二：中文对话窗口

```bash
cd /home/zhaolab/outdoor_navigation
bash application/scripts/chat_with_agent.sh
```

示例交互（其中授权和目的地由你在现场确认后输入）：

```text
你 › /status
你 › /places
你 › 我们现在在哪里
Agent：……
你 › /arm
授权结果：……
你 › 带我去中部石柱
Agent：……
你 › 还有多远
Agent：……
你 › /stop
停止结果：……
```

模型回复直接显示，输入中的文字会保留。普通中文原样发送给既有Agent；十个工具、prompt和执行规则不变。

| 命令 | 作用 |
|---|---|
| `/status` | 显示模型、时间同步、定位/地图坐标、底盘连接/就绪/授权、地图和Nav2节点状态 |
| `/places` | 列出当前六地点及停靠点配置状态 |
| `/arm` | 明确调用底盘授权；单独授权不会自动出发 |
| `/stop` | 直接解除控制，再取消导航，不经过模型 |
| `/disarm` | 同样解除控制并取消导航 |
| `/logs` | 显示本次日志目录 |
| `/help` | 显示帮助 |
| `/quit` | 请求解除控制/取消导航，然后退出对话窗口 |

对话窗口按Ctrl-C或Ctrl-D也会请求解除控制、取消导航并退出。终端一仍保持运行，可以重新打开对话窗口。文字“停下”通过Agent处理，有模型延迟；斜杠停止命令直接调用服务。软件停止受网络/服务可用性影响，现场立即接管仍用遥控器。

## 开始导航前

机器狗放在地图覆盖、建图实际经过且镜头能看到熟悉场景的位置，启动初始化时保持静止。`/status`应显示定位OK且有正确坐标、时间同步就绪、地图active、Nav2 7/7 active、底盘connected/ready为true且无fault。一次OK不能替代核对现场位置与朝向。

确认这些与现场一致后才输入`/arm`及目的地。当前地点：曹东楼入口、曹东楼东部停车场入口、向南门、中部石柱、小路入口1、小路入口2。初次选附近目标，距离停靠点不足1米会返回ALREADY_THERE。

## 结束和日志

终端一按Ctrl-C会请求disarm、关闭本次ROS会话、刷新录包，并停止本次启动的模型容器；启动前已经运行并被复用的模型保持运行。等待`Saved logs: ...`后再断电。

每次日志保存在：

```text
/home/zhaolab/outdoor_navigation/runs/outdoor_field/时间_PID/
```

`/logs`可查看路径。目录包含terminal.log、session.log、ros_logs、bag、manifest.json、本次参数和地图快照、模型启动/运行日志、时间同步状态、传感器统计和shutdown.log。MCAP记录中文输入/回复、完整工具参数和结果、对话窗口操作事件、定位/TF、路径/代价地图、三轴速度、底盘反馈，以及原始雷达/IMU/RGB-D输入。原始图像和点云会占较多磁盘。

本次封装未改变定位断流停止策略（按用户决定暂不实现）；既有碰撞停车、底盘故障/命令超时保护保留。不要在实体桥已授权时直接回放含速度指令的bag。

## 验证范围

domain89+localhost的假Agent/假服务配合真实PTY测试通过：中文收发、异步回复保留输入、只读status/places、显式arm、stop、quit和Ctrl-C停止。启动端9项隔离测试验证模型复用/启动/错误退出、等待时钟及自有资源清理；Docker/ROS进程调用在这些测试中被模拟。参数解析和dry-run通过。未启动真实传感器/运动，未进行本次双终端整套现场联合运行。

界面依赖prompt_toolkit3.0.52/wcwidth0.2.14已离线安装到 `.venv_cli`，无需手动安装。固定wheel及SHA校验来源为PyPI，Windows缓存保留在项目下载缓存runtime_cli目录。

## 相机环境修复（2026-11-10）

相机使用独立.venv_camera；启动脚本已指定解释器，不需要手动激活环境。ROS接口来自既有ROS overlay，系统Python与原采集环境不变。环境已部署；新部署时执行bash application/scripts/setup_camera_env.sh，使用assets/runtime_camera固定离线包。

真实设备独立运行30秒通过：RGB/depth/camera_info约15Hz，RGBDSync输出403帧，时间戳无倒退，两个进程正常退出。仅验证相机链路，不代表雷达里程计、地图服务或完整导航已经修复。证据runs/camera_runtime_check/verification.json。
