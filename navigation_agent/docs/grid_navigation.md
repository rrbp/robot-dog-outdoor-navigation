# 栅格导航与现有 Agent 接入

## 正式输入

统一入口是绝对路径 map_meta.yaml，默认 /home/zhaolab/outdoor_navigation/maps/lite3_480s_b/map_meta.yaml。用户已确认正式输入为lite3_480s_b。文件路径由meta引用；不生成占位地图，不替换成其他地图。

```yaml
bundle_schema: outdoor_navigation.map_bundle.v1
map_version: lite3_480s_b
frame: map
frame_id: map
units: m
nav_grid: nav_grid.yaml
nav_grid_image: nav_grid.pgm
source_database: localization/rtabmap.db
extrinsics: localization/extrinsics.yaml
rtabmap_config: ../../application/config/rtabmap_b.yaml
annotations: annotations/annotations.yaml
```

路径相对于 meta 所在目录。栅格入口读取 nav_grid，图片由 nav_grid.yaml 的 image 指定；图像使用现有8位二进制PGM(P5)、三态占据语义。地图方向和分辨率以 nav_grid.yaml 为准。目标单位米、yaw弧度。定位入口读取 source_database/extrinsics/rtabmap_config，导航不会直接解析RTAB数据库。

地点唯一输入为 annotations.yaml，semantic_places.json可保留作上游导出但导航不读取。下面仅为格式示例，不能当作现场目标：

```yaml
frame: map
units: m
map_version: lite3_480s_b
annotations:
  - place_id: example_gate
    name: 示例地点
    type: point
    vertices: [[1.0, 2.0, 0.0]]
    approach_pose: {x: 1.0, y: 2.0, yaw: 0.5}
```

place_id可显式指定，未指定时使用name（改名即改变身份）。point/polygon的vertices保留原XYZ；approach_pose必须明确包含x/y/yaw并落在Free格。没有approach_pose仍可按名称查询，但预览和导航返回TARGET_NOT_READY。不会将polygon中心或缺省零值作为目标。栅格模式不需要route_graph.geojson、places.json或approach_node_id。

## 启动与输出

先source ROS与本工作区install/setup.bash。以下入口均不会自动启动传感器、定位或大模型服务；真实定位输入由上游提供。

独立Nav2：

```bash
ros2 launch dog_nav_bringup grid_nav.launch.py map_meta:=/实际目录/map_meta.yaml
```

Nav2 + 地点查询 + 执行器：

```bash
ros2 launch dog_nav_bringup grid_stack.launch.py map_meta:=/实际目录/map_meta.yaml
```

如已启动上游saved_map_localization.launch.py，它已发布/map，两个入口都应加publish_map:=false，防止重复地图服务器。所有消费者必须指向同一份meta。

grid_stack加with_agent:=true可以启动原Agent节点；它连接既有vLLM服务，不会启动Docker或模型。默认不启动Agent，便于独立检查Nav2。

两个入口默认速度输出/grid_nav/cmd_vel。grid_stack默认start_base_bridge:=false，未启动任何实体命令发送程序。底盘状态检查默认/dog/base_state，缺失或未授权时执行器拒绝开始任务。不得为了真机运行而清空base_state_topic；隔离虚拟测试使用合成状态。

grid_stack的可选start_base_bridge:=true仅供后续现场授权部署，桥接启动仍DISARMED。它订阅同一cmd_vel_topic，把腿式里程计发布/dog/leg_odom并关闭odom→base_link TF，导航位置来自LIO。此轮未启动该选项，未调用arm，未进行真机运动验证。原robot.launch.py/dognav-nav服务仍使用旧路网模式，未自动切换服务。

## 行为与边界

NavFn/GridBased直接ComputePathToPose，SimpleSmoother后交给FollowPath，行为树1Hz重新规划。保留生产MPPI、静态/实时障碍代价地图、速度平滑和碰撞监测。新行为树只清图/等待恢复，不含自动后退或旋转。

Agent原有find_place/get_place_info/get_robot_state/preview_route/start_navigation/get_navigation_status/cancel_navigation工具继续使用；preview改为栅格路径长度，预计用时为长度/nominal_speed估算（栅格入口0.3m/s）。路网节点字段通过has_*标记不向模型伪造0号节点；缺到达目标时不输出零坐标。

find_road/close_road/reopen_road保留工具和服务，栅格模式明确返回UNSUPPORTED_IN_GRID_MODE。不声称已经封路。栅格地图版本固定到启动时，更新通知明确拒绝GRID_FIXED_MAP_UPDATE_UNSUPPORTED；完整热更新未实现。

NO_MATCH仍是原生匹配事件，不自动当成LOST；已有执行器新任务要求OK、持续LOST取消的规则未修改。定位健康状态契约仍需跨模块确认。栅格图中楼梯等禁行区需由上游占据/禁行输入表达；当前未新增按坡度/高差自动禁行层，不沿用路网stairs过滤的保证。

## 验证

脚本 /home/zhaolab/outdoor_navigation/tests/grid_navigation/simulate.py；证据 /home/zhaolab/outdoor_navigation/tests/output/grid_navigation/。合成地图、位置和点云独立于真实生产包，仅localhost隔离ROS域；命令用于虚拟运动积分，无物理底盘连接。现场完整地图/定位和地面运动仍须单独验收。

新grid入口默认use_composition:=false（各服务器独立进程）；use_composition:=true可用于调试。多组件共用进程在软件验收中出现原生销毁崩溃，因此不作为新入口默认。旧route入口不变。

最终验证（2026-11-09）：六个ROS包构建成功，nodes/agent/base共99项单元测试通过。真实Nav2与真实执行器/ROS后端在localhost隔离域98、合成占据地图/里程计/点云下完成2m目标SUCCEEDED，脚本化AgentCore完成查询/预览/开始/取消CANCELED。未使用真实模型推理作本轮语言评测。默认独立进程模式原生生命周期SHUTDOWN成功，11个子进程正常退出；/cmd_vel发布者0，测试速度输出仅/grid_nav/cmd_vel。正式B地图包加载器已只读加载，四地点可查询，到达位姿尚未填写。实体底盘未启动、未arm、未发送运动命令。

## 站立实物挡板复测修正（2026-11-09）

旧Lite3原始点云高度下限0.15m在odom/机身参考下排除了前方低高度的竖直挡板回波。新的grid_nav和point_goal_test共同加载lidar_obstacles.yaml/launch，使用已安装rtabmap_util/obstacles_detection按法向/聚类分类；分类后的点用于障碍标记，原始点只用于射线清除。Nav2和CollisionMonitor不再用0.15m下限重复丢弃分类后的点。实时分类器的参考框架为lidar，上限为实时雷达中心沿重力对齐竖直方向+0.30m；下限关闭，绝对odom/map高度不参与阈值。normal45度为分类参数，不是机器狗爬坡能力。OMP2/OpenBLAS1限制线程。

现场站立挡板复测保留31个低高度候选体素，路径由近直线2.09m改为3.06m绕行，侧偏0.88m，终点误差0。真实控制消息0。原始点云地面覆盖不足，native地面输出0；不能宣称地面分割或所有低障碍已验收。名义padding矩形全路径扫掠仍触及1个致命格，禁止把这条路径直接当作完整车体净空合格的真机路线。

新增FrontStop（body框架x0.41..0.65m、y±0.32m，至少6点时硬停车），保留Approach。仅是前方保护，不保证侧后方停车。隔离native CollisionMonitor测试：空闲0.1m/s→近障碍0→移除0.1→数据超时0，退出正常。现场当前FrontStop点数0。此修改属于运行时前方停车保护，与已取消的人工路网标注余量要求无关。

新输入接线完整软件回归成功：真实Nav2虚拟到达及AgentCore开始/取消通过；分类点云接收年龄median60ms/p9586ms（模拟场景），不是实机延迟保证。测试发布器预计算点云并按实际10Hz发，TF20Hz。所有12子进程正常退出。

用户已取消单独的实体前进脉冲测试。bounded_forward.py及run_authorized_forward.py均默认禁止实体运动；不属于当前建图→Agent→Nav2导航验证流程。

原生分类实现参考：https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_util/src/nodelets/obstacles_detection.cpp 。


## 完整会话的软件流程验证（2026-11-09）

统一入口 `ros2 launch outdoor_navigation navigation_session.launch.py` 组合传感器（可选）、保存地图定位、栅格Nav2、地点查询/执行器及Agent（可选）。默认不启动底盘桥；大模型服务单独启动。始终显式指定正式 `map_meta`，当前为 `/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/map_meta.yaml`。

`navigation_startup` 等待真实 `/localization/pose` 与 `map→base_link` 可用后，调用原生生命周期 STARTUP，避免定位尚未建立时激活代价地图失败。它不发布定位/TF，不发导航目标，也不连接底盘。独立grid入口保留autostart默认true；完整会话设置false，由该节点启动。

实测使用正式户外地图、已录制的五类原始传感器输入、真实FAST LIO/RTAB及本机Qwen3-30B模型；ROS域96、localhost隔离、模拟时钟，无合成位姿/定位状态/TF。定位OK，七个被检查生命周期节点全部ACTIVE，地图发布者仅1个。真实模型分别调用get_robot_state、find_place/get_place_info，完成当前位置及校门查询。纯状态/地点详情的最终事实文本由工具结果生成，缺失地点/类别/描述不会由模型补造。七节点包括map_server/planner_server/smoother_server/controller_server/bt_navigator/collision_monitor/velocity_smoother。

`/cmd_vel`发布者0，非零控制消息0，导航目标状态列表为空；未启动硬件传感器桥或底盘桥，未arm。正式数据库大小/mtime/SHA256完全不变。两个生命周期管理器正常SHUTDOWN，launch与回放进程退出0。证据 `runs/software_session_flow/result.json`（passed=true）、session.log、bag.log；可复用检查脚本 `tests/software_session_flow.py`，须在独立ROS域且已有模型服务时使用。

本次完成启动、定位输入衔接、Nav2就绪、Agent只读工具调用的软件验证。设备充电离线，未验证本次现场时钟同步、现场重定位或实体导航/动态避障。四个正式地点仍缺approach_pose；查询可用，按地点名开始导航返回TARGET_NOT_READY。

最新Agent事实字段保留回归：全Agent测试57项通过；可用电量、任务、地图版本、明确到达姿态及标注几何均保留，缺失字段不生成。本轮自有模型容器已停止，硬件时钟服务保持原状。


## 2026-11-10 四地点到达位姿配置
已按用户授权在正式B包annotations/annotations.yaml显式填写四个approach_pose。原name/type/vertices/map_version完全保留。下坡用原点XY；校门用原多边形面积质心；曹东楼入口、上坡沿静态接近方向反向退0.20m，避免最终FrontStop区域覆盖静态障碍。yaw来自正式地图原生NavFn从保存轨迹首点到原标注位置的路径末1m切线。此方向是静态接近候选，不代表已测量门朝向或坡度。
| 地点 | x (m) | y (m) | yaw (rad) |
|---|---:|---:|---:|
| 下坡 | -38.522853 | 4.813947 | 2.700793 |
| 曹东楼入口 | -56.308886 | -40.098925 | -2.565468 |
| 校门 | 31.386532 | -117.025805 | -1.754096 |
| 上坡 | -65.665262 | -95.626788 | -2.403308 |

正式load_grid/validate通过；按配置机身矩形含原0.05m padding、FrontStop多边形所有接触静态格均Free，没有新增人工标注余量。check_goal_geometry.py保留可复用检查；这不是全路径车体扫掠或实时障碍/实体运动验收。catalog同步真实AP，navigation_ready仅表示目标配置完备。网页/服务端/RViz同名编辑保留原显式字段，application已构建；未启动或重启web服务。证据runs/arrival_pose_validation。定位断流自动停止问题不在本次修改范围内，仍需处理。

最终正式AP原生NavFn静态规划4/4成功（unknown禁行），终点XY/yaw误差0；全路径1cm中心线采样unknown/lethal均0，不等同全体扫掠；长度39.139/84.568/179.910/139.967m（统一测试起点，不是现场机器人到各点距离）。原生SHUTDOWN及自有进程退出正常，七项受保护地图/定位文件SHA/size/mtime完全不变。最终证据runs/arrival_pose_validation/result.json。

2026-11-10侧移已接入：户外脚本Omni运动，前进1/侧向±.5m/s/转向±.4rad/s；实际Twist.y贯通速度平滑/CM/桥0x145，日志新增BaseState.cmd_vy。侧移不由Agent工具指定速度，Nav2按路径/避障选择。旧grid默认Lite3 overlay仍DiffDrive，field脚本生成Omni覆盖。软件证据与未验收实体边界见runs/omni_navigation/REPORT.md和summary.json。
