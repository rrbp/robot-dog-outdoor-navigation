# Lite3 底盘桥接（dog_nav_base）


2026-11-17更新：正常导航及模式切换不再以机身横滚/俯仰触发TILT。网页入口在明确导航请求时自动arm；查询不arm，终端入口仍保留手动授权。状态失联、厂商底盘未就绪、独立实测速度超限和指令过期处理保留。下文早期真机采集与部署记录保留为历史。

2026-11-06。Nav2 通过它控制真机。已实现并用假机器狗（`fake_lite3`）在算力盒上跑通全链路；**还没有在真机上发过任何报文**。
标“【待确认】”的内容来自团队整理的接口资料和调试工具，不是厂家正式文档，真机测试时要逐条核对。

## 1. 架构（导航方案不变：agent → nav_executive → Nav2 路网导航）

```text
agent_node → nav_executive → Nav2（Route Server 路网规划 + MPPI + collision_monitor）
                                   │ /cmd_vel (Twist)
                                   ▼
                          lite3_base_bridge ──UDP 43893──► jy_exe（小脑 192.168.1.120）
                                   ▲                              │
                                   └──────UDP 43897（0x0901 状态）─┘
lite3_base_bridge ──► /odom、odom→base_link（腿式里程计）、/dog/base_state、/dog/battery
nav_executive ◄── /dog/base_state：底盘没授权或没就绪时拒绝出发（BASE_NOT_READY），导航中出故障就取消任务（BASE_FAULT）
```

- **jy_exe** 是小脑上的原厂运动程序（root 运行）：经 CAN 控制 12 个关节、跑步态控制器；外部只告诉它“前进多快、转多快”。
- 参考来源：A6000 上团队整理的 `tmp/api.md`（第 2、3、5、13 节）、`lite3_avoidance_v1/MOTION_CONTROL.md`、小脑上的 `lite3_avoidance_motion_probe.py`。只参考了“怎么控制机器狗”这部分，A6000 的 A* / 避障 / 物体停靠都没有用。
- 小脑上的 `Lite3_MotionSDK` 是**关节级** SDK（直接下发关节位置 / 力矩，发送期间步态控制器让出控制权），导航不用它。

## 2. 协议（`dog_nav_base/lite3_protocol.py`）

| 方向 | 格式 | 说明 |
| --- | --- | --- |
| 心跳 | `<III` (0x21040001, 0, 0) | ≥ 2 Hz，本桥 4 Hz |
| 接管 | `<III` 0x21010C03（自主控制来源）、0x21010D06（移动模式） | 首次要动时发送 |
| 交还 | `<III` 0x21010C02（手动） | 明确交回、故障或退出时连发 3 次 |
| 速度 | `<IIId` (code, 8, 1, value)，三个独立包 | `0x0140` = vx，`0x0145` = vy（固定 0），`0x0141` = **−wz**（原厂 ROS 桥同样取负）；20 Hz |
| 状态 | `0x0901`，220 字节 | `basic_state`（6 = 可运动），roll/pitch/yaw（度），偏航角速度（rad/s，逆时针为正），世界坐标 x/y，机身速度，电量（%） |

字节偏移见源码注释和单元测试（与团队工具的读取位置一致）。原厂资料写明：250 ms 自动停止只针对摇杆轴命令，**不适用于这些速度包**，所以本桥自己做看门狗。

## 3. 安全规则（`dog_nav_base/bridge_core.py`，全部有单元测试）

| 状态 | 行为 |
| --- | --- |
| DISARMED（启动时） | 什么都不发 |
| ARMED（操作员 `~/arm` 后） | 仍不发；收到新的非零 `/cmd_vel` 且机器狗就绪时，发零速 + 心跳 + 接管报文，进入 CONTROL |
| CONTROL | 20 Hz 发速度（限速后），4 Hz 心跳；`/cmd_vel` 超过 0.15 s 没更新就发零速；网页实机配置设 `idle_release_s=0.0`，正常停车、到达及等路时保持零速和心跳，明确交回、退出或故障时释放。通用配置仍可指定正数超时后交回 |
| 故障 → DISARMED | 状态包超过 0.2 s 没更新、`basic_state ≠ 6`、实测速度超过独立配置的测量阈值：零速 + 手动，记下故障原因，网页新导航请求自动恢复接入；终端可重新 `~/arm` |
| `~/disarm`、节点退出 | 在控制中则零速 + 手动 |

限速（`config/lite3_base.yaml`）：前进 0.3 m/s、后退 0.1 m/s、转向 0.4 rad/s，不发侧向速度。**软件停车不是急停**：网线断了零速包就送不到，真机测试必须有人拿遥控器随时急停。

## 4. 使用

```bash
# 真机（dognav-nav 服务用的就是它）：Nav2 + 底盘桥接 + place_registry + nav_executive，桥接启动时 DISARMED
ros2 launch dog_nav_bringup robot.launch.py
# 现场确认安全后由操作员授权；不授权时 nav_executive 拒绝出发（BASE_NOT_READY）
ros2 service call /lite3_base_bridge/arm std_srvs/srv/Trigger
ros2 service call /lite3_base_bridge/disarm std_srvs/srv/Trigger
ros2 topic echo /dog/base_state
```

**真机前提（未做，需用户同意）**：jy_exe 现在只把状态发给 127.0.0.1 和 A6000（`~/jy_exe/conf/network.toml`：`ips = ['10.214.194.234']`）。要在小脑上把算力盒加进去（`ips` 加 `'192.168.1.210'`，`ports` 加 `43897`）并重启 jy_exe（机器狗需处于安全姿态）。不加的话桥接收不到状态，一直不就绪，也就不会发指令。
另外小脑上的 `track`（跟人）程序也向 43893 发指令，导航时要确认它不在发，否则两个控制者会冲突。

**没有真机时测试**（假机器狗在本机 43993 收指令，状态发到 43997）：

```bash
ros2 run dog_nav_base fake_lite3 --listen-port 43993 --state-to 127.0.0.1:43997
ros2 launch dog_nav_bringup robot.launch.py robot_ip:=127.0.0.1 command_port:=43993 state_listen_port:=43997
# 另需 map→odom 和 /localization/status（建图模块的替身）：
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom
ros2 run dog_nav_nodes fake_localization
```

## 5. Nav2 的 Lite3 配置（`config/nav2_params_lite3.yaml`，叠加在 nav2_params.yaml 之上）
外形 0.72 m × 0.44 m 矩形【待确认】；MPPI DiffDrive，vx −0.1…0.3、wz ±0.4；障碍来源改为 JT128 点云 `/sensors/lidar/points`（建图模块的驱动发布，`base_link → 雷达` 的坐标变换也由建图模块提供）；进度检查放宽到 20 s。仿真不加载它。

## 6. 已验证 / 未验证

| 项 | 结果 |
| --- | --- |
| 单元测试 | 协议字节与资料示例一致、状态包往返、DISARMED 不发、接管时序、限速、租约、心跳频率、各种故障、到达后释放、disarm：21 项通过 |
| 假机器狗全链路（robot.launch.py） | 13/13：未授权拒绝出发且机器狗不动；授权后经 Nav2 路网导航到食堂（终点 (3.00, −6.27)，目标 (3.0, −6.5)）；到达后自动交还控制；导航中 disarm → 任务 FAILED / BASE_FAULT、速度归零 |
| 真机 | **未做**。需要：改 network.toml、确认 `track`、核对前进 / 转向符号和 `basic_state`、现场急停 |

## 7. 接真机的步骤（每一步都要用户同意；会让机器狗动的步骤必须有人拿遥控器）
1. 小脑 `network.toml` 加算力盒并重启 jy_exe；启动 robot.launch，**不 arm**，看 `/dog/base_state`：静止时速度≈0、电量正常、`basic_state` = 6，推一下机器狗看 `/odom` 变化方向。
2. 现场人员让机器狗站立，arm，用 `ros2 topic pub` 发 0.05 m/s 前进 1 秒，核对方向；原地转向同样（核对 −wz 的约定）。
3. 接上建图模块的定位（map→odom、/localization/status）和雷达点云，空旷处跑一个几米远的路网目标，限速 0.2 m/s。
4. 逐步放宽限速，按仿真里的场景逐个复测。

## 2026-11-10 横移支持更新

底盘桥已支持linear.y：max_vy默认0保持旧模式，field preset设.5且max_vy_measured=.5（超速故障阈值=.7）。lateral_sign默认+1，依据厂家Lite3_ROS commit e4ab5dc1c7f3ff46274162a1ef302253936578aa 的Jetson2Motion.cpp:325-354；linear.y直传0x0145，ROS左正，接口范围±.5m/s。core.on_cmd(vx,wz,now,vy=0)兼容旧调用；纯横移可接管/保活，禁用轴不续租，超时/idle/fault/disarm三轴归零。BaseState新增cmd_vy，所有接口依赖包已重建。回环假狗和虚拟控制验收见runs/omni_navigation；实际机器侧移方向及性能仍需现场验证。

## Optional stock RL fast mode

The experimental adapter is disabled by default. The startup parameter
`fast_firmware` is empty. Only the audited Deeprcs 2.0.158 build is eligible
for the explicit opt-in. The current field configuration leaves it disabled
pending a supervised zero-velocity mode and remote-handover qualification.
The experimental software ceiling is 1.6 m/s. The 2.5 m/s firmware policy
setting describes a command bound. Actual tracking and stopping at the
higher software limit have yet to be measured.

- `/lite3_base_bridge/set_high_speed_mode` is a SetBool service. Its reply
  confirms request acceptance. It cannot authorize navigation. The bridge
  must be disarmed with fresh, stable stationary feedback. Entry starts
  from ready normal standing. Exit starts from stationary RL or an already
  observed normal stance.
- `/dog/control_mode` carries JSON in std_msgs/String. The phases are
  normal, entering, selecting, fast, exiting and uncertain. It reports the
  configured firmware, observed basic/motion/policy states, fault and
  current mode/effective bridge limits. The UDP command has no direct
  acknowledgment. The bridge uses new state packets to confirm RL
  basic state 16, motion state 14 and selected policy 9. Exit requires
  stable normal standing, even when the last policy number remains 9.
- The transition sends zero velocity. On success it releases manual control
  and stays disarmed. Fast takeover requires a separate arm, stationary
  feedback and a new nonzero command. Stale or incompatible state revokes
  fast authorization. The normal cap applies after confirmed exit.
- The settle and timeout values are candidate settings, with defaults of
  0.4 s and 8 s. A fault or operator stop sends zero and selects manual
  without blindly leaving the motion mode. An automatic rollback request
  on failed entry requires fresh stationary feedback. If restoration
  is uncertain, navigation stays inhibited.
- Explicit manual selection gates out the autonomous velocity source inside
  the RL path. Verify independent remote stop, manual takeover and mode
  restoration with an on-site operator before enabling the adapter. A
  second command producer such as track must be addressed in that
  qualification. Mode transitions, actual stopping distance and remote
  takeover have only been reasoned about from firmware and tested against
  simulated feedback.

The bridge unit suite and `tests/fast_mode/fast_mode_loopback.py` cover
the candidate offline. The loopback test uses ROS domain 93, localhost-only
discovery and ephemeral UDP ports. Firmware evidence and telemetry
interpretation are in `runs/web_speed/REPORT.md`.
