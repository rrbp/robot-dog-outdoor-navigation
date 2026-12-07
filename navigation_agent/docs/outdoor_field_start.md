当前推荐两终端方式见[two_terminal_start.md](two_terminal_start.md)：主脚本现已自动启动/复用模型，聊天窗口统一输入中文及现场控制命令。下文保留分步ROS接口说明；不必再单独启动模型。

# 户外实时导航启动与日志（2026-11-10）

2026-11-10侧移更新：下述启动命令不变。当前field preset为Omni：前进1.0米/秒、左右侧移各0.5米/秒、转向0.4弧度/秒。各轴上限独立，最大组合斜向速度约1.118米/秒；导航按需要选择侧移，不强制横着走。原有停车/故障保护保留；侧向反馈超速阈值由0.35更新为0.7米/秒。日志BaseState增加cmd_vy，vy为测得侧速。退出信号由父launch统一转发，已验证12个子进程正常退出。118项单测、虚拟侧向导航/侧障碍保护、回环假底盘侧移/停车通过；真机侧移未执行。


已准备一键会话：`/home/zhaolab/outdoor_navigation/application/scripts/run_outdoor_field_test.sh`。当前使用最新地图 `/home/zhaolab/outdoor_navigation/maps/lite3_480s_stride4/map_meta.yaml`，读取实时传感器，不回放录像。新图六个标注的approach_pose现已配置并通过静态规划，可按后续步骤做现场定位和命名导航测试。

本次会话将Nav2控制器、速度平滑器、底盘桥的前进软件上限统一为1.0米/秒；转向上限保留现有0.4弧度/秒（约23度/秒）。这些是上限，Nav2仍会因路径、障碍及到达目标调速。实际机器狗是否能达到1米/秒、控制方向和停车响应仍待实机验证，未确认jy_exe固件的实际速度限制。原有加减速、碰撞停车、机身占用、底盘故障保护保留；未新增路网标注余量。定位断流自动取消功能按用户决定暂不实现。

## 1. 接线和模型

在这张地图对应场地，接好机器狗/雷达网线和相机USB。原时间同步服务开机自动运行。可查看其当前状态：

```bash
cat /run/dognav-time-sync/status.json
```

应看到`ready: true`和雷达`locked`。终端一启动模型，等待模型列表可读取后再开始对话（加载可能需要数分钟）：

```bash
cd /home/zhaolab/outdoor_navigation/navigation_agent
bash scripts/serve_vllm.sh Qwen3-30B-A3B-Instruct-2507-FP8
curl -s http://127.0.0.1:8000/v1/models
```

## 2. 启动实时导航与记录

不要同时运行之前的回放脚本、另一套ROS导航会话或旧dognav-nav服务。终端二执行：

```bash
cd /home/zhaolab/outdoor_navigation
bash application/scripts/run_outdoor_field_test.sh
```

终端打印`RUN_DIR=...`。会启动实时相机/雷达/IMU、定位、Nav2、Agent、底盘桥，以及MCAP记录。底盘桥启动为DISARMED，不自动授权，也不自动发送导航目标。

## 3. 检查状态并发指令

终端三执行：

```bash
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
ros2 topic echo /dog/base_state --once
ros2 topic echo /localization/status --once
ros2 topic pub --once /agent/user_text std_msgs/msg/String '{data: "我们现在在哪里"}'
```

回复会显示在终端二并保存。底盘应`connected: true`、`ready: true`、`fault`为空。定位需要出现OK，并核对地图位置、朝向与实际摆放一致；一次OK消息不能代替对现场匹配的确认。Nav2就绪会打印`Nav2 startup succeeded after native localization became available`。若没有定位成功，先不发导航任务。

现场确认可以开始后，手动授权：

```bash
ros2 service call /lite3_base_bridge/arm std_srvs/srv/Trigger '{}'
ros2 topic echo /dog/base_state --once
```

除`armed: true`外也要确认connected/ready为true。然后用Agent指令开始一个目标导航。例如下面命令会请求真实行走，请按现场实际选择地点：

```bash
ros2 topic pub --once /agent/user_text std_msgs/msg/String '{data: "带我去向南门"}'
```

当前地点：曹东楼入口、曹东楼东部停车场入口、向南门、中部石柱、小路入口1、小路入口2；六个均已补approach_pose并通过静态检查。首次可把机器狗放在所选目标附近几米的开阔处做短路线；距目标不足1米时当前执行器会返回ALREADY_THERE。所选地点的现场地形和障碍仍需确认。遥控器由现场人员持有。

需要取消任务时：

```bash
ros2 service call /nav_executive/cancel_navigation dog_nav_interfaces/srv/CancelNavigation '{}'
ros2 service call /lite3_base_bridge/disarm std_srvs/srv/Trigger '{}'
```

这两条是软件取消/解除授权；现场紧急接管用遥控器。

## 4. 结束与找日志

在终端二按Ctrl-C。脚本先请求disarm，再关闭本次Nav2/地图生命周期及会话，最后关闭记录器刷新文件；等`Saved logs: ...`后再断电。模型容器单独启动，脚本不停止它；不用时可`docker stop dognav-vllm`。

每次独立目录：

```text
/home/zhaolab/outdoor_navigation/runs/outdoor_field/YYYYMMDD_HHMMSS_PID/
  terminal.log              启停及会话/录制器合并输出
  session.log               ROS会话输出、Agent答复、节点错误
  ros_logs/                 ROS节点原生日志
  bag/                      MCAP原始输入和导航关键话题（每1GiB分卷）
  bag_info.txt              正常结束后统计的话题和消息数量
  manifest.json             地图/速度/运行命令/开始结束时间/源码哈希
  nav2_lite3_field.yaml      本次实际控制器参数
  base_field.yaml            本次实际底盘桥参数
  map_snapshot/              本次地图入口、标注、PGM及定位小配置快照
  time_sync_start/end.json   能读取时保存的时间同步状态
  sensor_status/             会话结束时传感器统计
  model.log                 本次时段可读取的vLLM容器日志
  shutdown.log              解除授权及生命周期关闭结果
```

查最近一次目录及末尾报错：

```bash
RUN_DIR=$(cat /home/zhaolab/outdoor_navigation/runs/outdoor_field/latest_run.txt)
echo "$RUN_DIR"
tail -n 100 "$RUN_DIR/session.log"
ros2 bag info "$RUN_DIR/bag"
```

记录内容包括用户文字/答复、每轮工具参数与结果（/agent/tool_trace）、导航事件、路径、动作状态/反馈、地图和代价地图、定位/TF、速度指令、底盘实际状态，以及雷达/IMU/RGB/深度/相机参数。原始RGB-D可能占用较大磁盘，本次不启用压缩，优先避免在线压缩CPU开销。MCAP分卷不会自动删除旧文件，总大小随测试时长增长。底盘cmd_vx/cmd_wz是软件桥记录的发送值，不能当成UDP已到达的确认；反馈实测速度用于另行核对。

若出问题，可直接提供RUN_DIR；保留整个目录。不要在接通并授权的底盘桥旁直接回放包含速度指令的bag，后续回放应隔离ROS域并关闭实体桥。

## 已完成的软件检查

应用/bringup/Agent构建通过，Agent现有57项测试通过；启动参数离线解析确认三层1.0米/秒、转向0.4，保留故障检查且桥不发布LIO的TF。隔离domain93真实MCAP写入/读取验证通过：tool trace/reply/零速Twist各8条，启动前发布的transient-local TF也成功记录；没有启动模型、传感器、底盘或真实目标。尚未执行本脚本的现场联合运行和实体行走。

MPPI可用路径长度按2.8秒预测时域与组合速度上限同步到约3.13米，参考Nav2官方Jazzy文档：https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/ 。此调整用于支持新的速度配置，不代表已经实测达到该速度。
