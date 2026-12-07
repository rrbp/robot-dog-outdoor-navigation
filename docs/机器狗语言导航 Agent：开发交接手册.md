# 机器狗语言导航 Agent：开发交接手册

Nov 5, 2026 · @jingye

> 原始交接稿。带「**【实施更新 日期】**」的段落记录当时实现变化。

> **现行入口（2026-11-11）**：本文保留早期设计、路网实现更新和交接细节。现场启动、栅格导航、地图对齐与停车以 [导航 README](../navigation_agent/README.md)、[当前技术决定](../navigation_agent/DECISIONS.md)、[两终端指南](../navigation_agent/docs/two_terminal_start.md)和[定位契约](../navigation_agent/docs/localization_health.md)为准。下方阶段计划、示例参数和旧现场操作用于理解演进。

## 一、背景与目标

**场景**：一台机器狗在室外校园中运行。建图模块预先建好三维地图，并标注“学校东门”等地点。用户用语音或文字下指令（如“带我去东门”），机器狗在路网拓扑上规划长程路线，行走中实时避开行人和临时障碍。地图在运行中会动态更新。

**整体分工**：建图与定位由其他人负责，底盘已提供 ROS 2 `cmd_vel`。**本项目（也就是你的任务）只负责两件事**：

1. **语言指令 Agent**：本地大模型 + 工具调用，把人话变成导航任务，并向用户转述进展。
2. **Nav2 部署**：在算力盒上配置和运行 Nav2，完成路网导航和避障。

**最终目标**：用户说一句“带我去东门”，机器狗能找到地点、规划路线、走过去并报告结果；路被堵时自动绕行；用户说“那条路在施工”时能关闭该路段。

**当前阶段的现实情况**：建图、定位、传感器接入都还没定。你要先用“假的上下游”（手工地图包、仿真、模拟节点）把本项目的部分全部跑通，等其他模块就绪后只替换假的那一层。

## 二、职责范围与已确定的设计决策

### 2.1 你负责的模块

| 模块 | 形式 | 职责 |
| --- | --- | --- |
| `agent_core` | Python 服务，内嵌 rclpy 节点 | 调用本地大模型、执行工具调用、和用户对话 |
| `place_registry` | ROS 2 节点 | 加载地名库，提供地点查询 |
| `nav_executive` | ROS 2 节点 | 前置检查、向 Nav2 发目标、把 Nav2 反馈转成状态记录和事件 |
| `dog_nav_interfaces` | ROS 2 接口包 | 本项目的自定义消息和服务 |
| Nav2 配置与启动 | 参数文件 + launch | 配置 Nav2 原版各服务器，不改 Nav2 代码 |
| 大模型服务 | vLLM 容器 | 本地部署、开启工具调用 |

**不属于你的**：建图、定位、传感器驱动、底盘控制。你只定义并模拟它们的接口。

### 2.2 已确定的设计决策（不要自行更改）

1. **大模型不生成任何状态字段。** 所有对外输出的字段只有三类来源：① 人工标注（地图包文件）；② 某个 ROS 2 话题、服务或 action 的具体字段；③ 代码按本文写明的规则计算（计数、计时、查表、模板拼接）。没有来源就不输出该字段，不填猜测值。大模型只读字段、做决定、和人说话。
2. **大模型不碰坐标和运动。** 没有任何工具接受坐标、速度或话题名作为输入；目标只能是地名库里的 `place_id`。
3. **导航执行用 Nav2 自己的 bt\_navigator（方案 A）。** nav\_executive 只发 `navigate_to_pose` 并转译反馈，不自己写导航状态机；算路、跟踪、恢复都由 Nav2 路网行为树完成。
4. **ROS 2 版本为 Jazzy**，Nav2 用 Jazzy 版原版，只改配置。
5. **大模型在算力盒本地运行**（vLLM，OpenAI 兼容接口，只监听 127.0.0.1）。大模型挂掉不能影响正在进行的导航。
6. **Agent 只有 10 个工具**（见 4.3）。增加或删减工具前先问用户。
7. **Agent 是事件驱动的**：只在用户说话或关键事件时调用大模型，不做轮询。

## 三、系统架构

&#91;embedded content: 算力盒内进程与外部依赖\]

大模型只通过 agent\_core 调用工具；只有 nav\_executive 向 Nav2 发出请求。建图模块的定位状态和地图更新通知由 nav\_executive 订阅，图中省略了这两条连线。

| 进程 | 启动依赖 | 挂掉的影响 |
| --- | --- | --- |
| `llm`（vLLM 容器） | 无 | 无法对话；导航继续 |
| `nav2` | TF `map→odom`、`odom→base_link` 就绪 | 机器人停下；任务失败 |
| `place_registry` | 地图包 | 无法查地点；当前导航继续 |
| `nav_executive` | Nav2 各服务器进入 active | 无法发起新任务，状态和事件中断；已发出的目标是否继续要实测确认 |
| `agent_core` | llm 健康检查通过、nav\_executive 在线 | 无法对话；导航继续 |

**【实施更新 2026-11-06】** 实际做成三个 systemd 用户级服务（文件在 `navigation_agent/systemd/`，用 `scripts/install_services.sh` 安装，设置在 `~/.config/dognav/dognav.env`）：`dognav-llm`（vLLM 容器，不被任何服务依赖）；`dognav-nav`（Nav2 + place\_registry + nav\_executive 在一起，Nav2 active 且 nav\_executive 上线后才算就绪，90 s 内没就绪自动重启）；`dognav-agent`（在 dognav-nav 之后启动，自己等 llm 健康检查通过）。仿真中实测：停掉 dognav-llm 时导航照常完成。目前没有设为开机启动（需要用户执行一次 `sudo loginctl enable-linger zhaolab`）。

## 四、接口规格

### 4.1 地图包（建图模块交付，现阶段由你手工制作假数据）

目录 `/opt/dog_nav/maps/<map_version>/`，`/opt/dog_nav/maps/current` 是指向当前版本的符号链接。

**【实施更新 2026-11-05】** 开发阶段不写 `/opt`（需要 sudo）：地图根目录由参数 `map_root`（`navigation_agent/src/dog_nav_bringup/config/agent_params.yaml`）指定，现指向 `navigation_agent/maps/sample/`（`current → sample-v1`）。Nav2 的 `map_server` / `route_server` 文件路径由 launch 参数 `map_dir` 传入，不写死在参数文件里。接入真实建图模块时只改这两处。

| 文件 | 格式 | 内容 |
| --- | --- | --- |
| `map_meta.yaml` | YAML | `map_version`、`parent_version`、`frame_id`（固定 `map`）、`created_at` |
| `nav_grid.yaml` + `.pgm` | Nav2 map\_server 格式 | 可通行 / 不可通行 / 未知栅格，建议 0.1 m |
| `route_graph.geojson` | Nav2 Route Server GeoJSON | 路网节点和边 |
| `places.json` | JSON | 地名库 |

**路网节点**：`id`（0–65535，跨版本不变）、`coordinates` \[x, y\]、`frame` 为 `map`；`metadata.name`（可选，如“图书馆路口”）、`metadata.class`（`junction` / `gate` / `endpoint` / `waypoint`）。长直路中间每隔一段加 `waypoint`，让进度和关路更精确。

**路网边**：边是相邻节点间的一段，有方向，双向路写两条。字段：`id`（与节点 id 不重复）、`startid`、`endid`、`overridable: true`；`metadata.name`（可选）、`metadata.class`（`sidewalk` / `road` / `plaza` / `ramp` / `stairs`）、`metadata.speed_limit`（百分比，可选）、`metadata.length_m`、`metadata.slope_max_deg`、`metadata.width_min_m`。id 的 0–65535 限制来自 Route Server action 定义里的 `uint16`。**【实施更新 2026-11-05】** `speed_limit` 保持整数百分比。注意 Nav2 的 DistanceScorer 默认把 `speed_limit` 当 0–1 小数读取，类型不符会让所有算路报错 `bad any_cast`，所以配置里把 DistanceScorer 的 `speed_tag` 改到一个不存在的键（见第五部分）。

**地名库 `places.json` 每条记录**：`place_id`、`name`、`aliases[]`、`category`、`description`（可选）、`approach_node_id`（必须存在于路网）、`approach_pose` {x, y, yaw}、`area_polygon`（可选）。全部由人工标注。

**加载校验**（任一不过就拒绝该版本并报警）：id 在范围内且不重复；边的两端节点存在；`approach_node_id` 存在；`approach_pose` 落在可通行格；三个文件 `map_version` 一致。**【实施更新 2026-11-05】** “三个文件”指 `map_meta.yaml`、`route_graph.geojson`、`places.json`；后两者在 JSON 顶层带 `map_version` 字段。

### 4.2 运行时接口

| 名称 | 类型 | 来自 | 现阶段如何模拟 |
| --- | --- | --- | --- |
| TF `map→odom` | tf2 | 建图模块 | 仿真真值 |
| TF `odom→base_link` | tf2 | 底盘 | 仿真机器人 |
| `/localization/status` | `dog_nav_interfaces/LocalizationStatus`：`stamp`、`state`（OK / DEGRADED / LOST）、`score` | 建图模块 | 模拟节点，可手动切换状态 |
| `/map` | `nav_msgs/OccupancyGrid`，transient\_local | 建图模块 | map\_server 加载假地图 |
| `/map_update_notice` | `dog_nav_interfaces/MapUpdateNotice`：`map_version`、`map_dir`、`changed`、`changed_region` | 建图模块 | 手动发布测试 |
| 避障点云 | `sensor_msgs/PointCloud2` | 传感器 | 仿真传感器 |

**【实施更新 2026-11-05】** `MapUpdateNotice` 的实际类型：`changed` 为 `string[]`（相对 parent\_version 有变化的文件名），`changed_region` 为 `geometry_msgs/Polygon`（帧 map，空 = 未给出，此时不中断当前导航）。待建图模块确认，说明见 `navigation_agent/docs/shared_interfaces.md`。

**【实施更新 2026-11-05，阶段 3】** 地图更新的实际做法：导航中且 `changed_region` 与当前路线相交时，先 `set_route_graph`，再**重发同一个目标**（Nav2 会用新目标抢占旧目标，任务不中断、`task_id` 不变），而不是“先取消再重发”，避免任务出现一次 CANCELED。“当前路线”取开始导航前最后一次 `preview_route` 的边；途中因关路或绕行改了路线时，这个判断是近似的。

地图更新策略：收到通知先校验；无任务时调用 `route_server/set_route_graph` 并重载地名库；导航中则等任务结束再切；仅当 `changed_region` 与当前路径相交时，取消 `navigate_to_pose`、切换路网、再重发同一目标。

### 4.3 Agent 工具（10 个）

| 工具 | 何时调用 | 输入 | 主要输出及来源 | 实现 |
| --- | --- | --- | --- | --- |
| `find_place` | 用户提到任何地点时，先于其他用到 `place_id` 的工具 | `query` | `candidates[]`（最多 3 个：`place_id`、`name`、`approach_node_id` 取自 places.json；`matched_by` 为 exact\_name/alias/fuzzy/embedding 按序匹配；`score`）；`ambiguous`（前两名分差小于 `ambiguity_margin`）。空列表→告诉用户没找到；`ambiguous`→列出候选让用户选 | place\_registry `FindPlace` |
| `get_place_info` | 用户问某地点本身的情况 | `place_id` | places.json 该条记录原样输出 | place\_registry `GetPlaceInfo` |
| `find_road` | 用户说某路不能走 / 恢复可走，先于 close/reopen | `query` | `segments[]`（`edge_ids` 含双向、`name`、`class`、两端节点名）；`multiple_segments`→追问是哪一段 | nav\_executive `FindRoad` |
| `get_robot_state` | 用户问“在哪”“还有电吗” | 无 | `pose`（TF map→base\_link）、`localization_state`、`nearest_node`（最近邻查找）、`at_place`（点在 area\_polygon 内）、`battery_pct`（有话题才输出）、`active_task_id`、`map_version` | nav\_executive `GetRobotState` |
| `preview_route` | 用户只问距离/时间/走法；每次 `start_navigation` 之前 | `place_id` | Route Server `compute_route` 的 `node_ids`、`edge_ids`；`length_m`（各边 length\_m 之和）；`est_duration_s`（∑ length\_m / (nominal\_speed×speed\_limit/100)）；`closed_edges_in_effect`；`error`。有 error→不出发；`length_m > confirm_distance_m`→先问用户 | nav\_executive `PreviewRoute` |
| `start_navigation` | 用户明确要去、目标已确定、已预览且必要时已确认、无进行中任务 | `place_id` | `accepted`、`task_id`；`reject_reason` 仅可为 UNKNOWN\_PLACE / LOCALIZATION\_NOT\_OK / TASK\_ALREADY\_ACTIVE / GRAPH\_NOT\_LOADED / ALREADY\_THERE | nav\_executive `StartNavigation` → `navigate_to_pose` |
| `get_navigation_status` | 用户问进度、为什么停了；不用于轮询 | `task_id` | 状态记录，见 4.4 | nav\_executive `GetNavStatus` |
| `cancel_navigation` | 用户要求停下，或确认放弃当前任务改去别处 | `task_id` | `canceled`、`final_state` | nav\_executive `CancelNavigation` |
| `close_road` | 用户明确说某路段不能走，路段已由 find\_road 确定 | `edge_ids`、`reason`（用户原话）、`ttl_min` | `applied`（`DynamicEdgesScorer/adjust_edges` 的 success）、`expires_at`。有任务时重发同一 `navigate_to_pose` 触发重算 | nav\_executive `CloseRoad` |
| `reopen_road` | 用户说某路段恢复可走 | `edge_ids`（须在已关闭列表中） | `applied`、`reopened_edge_ids` | nav\_executive `ReopenRoad` |

**【实施更新 2026-11-05，阶段 3】** 上表各工具的实际实现细节：
- **服务名**：`/place_registry/find_place`、`/place_registry/get_place_info`，其余为 `/nav_executive/<find_road|get_robot_state|preview_route|start_navigation|get_nav_status|cancel_navigation|close_road|reopen_road>`。事件话题：`/nav_executive/events`（`NavEvent`）。当前使用的地图包目录：`/nav_executive/active_map`（latched），place\_registry 跟随它重载地名库。
- **find\_place**：匹配顺序与打分为 exact\_name 1.0 → alias 0.95 → fuzzy（difflib 相似度，或“互相包含”加分，上限 0.89）。**embedding 匹配暂未实现**（算力盒上还没有向量模型），所以 `matched_by` 不会出现 embedding。
- **find\_road**：同名的边先合并成“路”，再在每个非 waypoint 节点处切成若干段；只返回与最高分相差不超过 `ambiguity_margin` 的段（避免“东门路”同时返回“西门路”）。`multiple_segments` = 返回了不止一段。
- **start\_navigation**：前置检查顺序为 GRAPH\_NOT\_LOADED → UNKNOWN\_PLACE → TASK\_ALREADY\_ACTIVE → LOCALIZATION\_NOT\_OK（定位不是 OK 就拒绝，DEGRADED 也拒绝）→ ALREADY\_THERE。ALREADY\_THERE 的判定：机器人在该地点 `area_polygon` 内，或距 `approach_pose` 不超过 `already_there_radius_m`（新增参数，见 6.2）。Nav2 拒收目标时，返回 `accepted=false`、`reject_reason` 为空、`task_id` 有值，该任务状态为 FAILED / GOAL\_REJECTED（reject\_reason 仍只用表中 5 个值）。**【实施更新 2026-11-06】** 真机上新增第 6 个值 `BASE_NOT_READY`（检查顺序在 LOCALIZATION\_NOT\_OK 之后）：底盘桥接没有被操作员授权（arm），或机器狗状态不允许运动。仿真不检查底盘，不会出现。
- **get\_navigation\_status**：`task_id` 为空时返回当前任务；没有当前任务时返回最近一个任务。
- **cancel\_navigation**：只对当前任务有效；对已结束的任务返回 `canceled=false` 和它的 `final_state`。
- **preview\_route**：调用 Route Server 的 `compute_route`。仿真中已验证：导航进行中调用它不会打断当前导航。
- **close\_road**：`ttl_min=0` 表示用默认时长；到期后自动 reopen 并发 `road_reopened` 事件（source 为 `ttl_expired`）。

### 4.4 任务状态、状态记录与事件

**任务状态**：`ACTIVE`（navigate\_to\_pose 被接受）、`SUCCEEDED`（action 成功）、`FAILED`（action 中止、目标被拒、或 LOST 超过 `loc_lost_timeout_s` 后主动取消）、`CANCELED`。`failure_reason` 仅为 NAV2\_ABORTED（附 error\_code、error\_msg）/ GOAL\_REJECTED / LOCALIZATION\_LOST。**【实施更新 2026-11-06】** 真机上新增 `BASE_FAULT`：导航中底盘桥接因故障自动停车、被取消授权或状态包中断超过 0.5 s，nav\_executive 主动取消任务。

**状态记录字段与来源**：

| 字段 | 来源 |
| --- | --- |
| `task_id`、`place_id`、`place_name`、`state`、`state_since`、`elapsed_s` | nav\_executive 自身；名称查 places.json |
| `navigation_time_s`、`distance_remaining_m`、`eta_s`、`recoveries` | `navigate_to_pose` 反馈的 `navigation_time`、`distance_remaining`、`estimated_time_remaining`、`number_of_recoveries` |
| `current_edge_id`、`current_edge_name` | 反馈 `current_pose` 投影到路网边，取最近且 < `edge_match_max_dist_m`，双向边取与朝向夹角小的；名称查 metadata.name，无则不输出 |
| `localization_state` | `/localization/status`，超时为 UNKNOWN |
| `closed_edges_active` | close\_road 记录中未到期的项 |
| `last_error`、`failure_reason` | action 结果的 error\_code / error\_msg；上述枚举。**【实施更新 2026-11-05】** 只在任务没有成功时输出 `last_error`：Nav2 会把行为树中途已恢复的错误码（如 405）也带进成功结果，照搬会误导 |
| `progress_text` | 固定模板：“正在{current\_edge\_name}，剩余约{distance\_remaining\_m 取整到 10}米”；无路名省去前半；recoveries>0 追加“；已尝试恢复{n}次” |
| `events` | 下表，保留最近 `max_events` 条 |

**【实施更新 2026-11-05】** 状态记录的实现见 `navigation_agent/src/dog_nav_nodes/dog_nav_nodes/tasks.py`，每个字段旁注明了来源，并有单元测试。仿真中对照过：状态记录里的 `navigation_time_s`、`distance_remaining_m`、`eta_s`、`recoveries` 与同一时刻 Nav2 原始反馈一致。`events` 是全局最近 `max_events` 条（不按任务区分），因为定位、关路等事件不属于某个任务。

**事件**（每条带 `t`、`type`、`source`）：`task_accepted`（目标被接受）、`edge_changed`（current\_edge\_id 变化）、`recovery`（number\_of\_recoveries 增加）、`road_closed` / `road_reopened`、`localization_changed`、`map_updated`、`task_finished`。可选：`obstacle_seen`（仅当有行人检测话题）。**拿不到“重新算路”事件**：重算发生在行为树内部，反馈里没有，不要编造。

**Agent 何时调用大模型**：用户说话；`task_finished`、`recovery`、`localization_changed` 到 DEGRADED/LOST 时，agent\_core 自动附上状态记录交给大模型。其余事件只写日志。

### 4.5 Nav2 与底层（底盘、传感器）的对接

Nav2 要真正让机器狗动起来，必须和底层打通下表每一项。现阶段由仿真机器人提供；接真机时逐项替换，并先向用户确认真实参数，不要自行假设。

**机器人命令接口的参考代码**：服务器 `10.214.194.234` 上的 `/mnt/disk3/xyh/RobotDog_3D_reconstruction/tmp/lite3_avoidance_v1`。这是已有的机器狗控制（避障）代码，对接底盘前先读它：

- 从中整理出下表“接真机时要确认的”各项：速度指令怎么发（ROS 话题、UDP 还是厂家 SDK，消息格式和单位）、如何切换运动模式、指令频率和超时停止、里程计从哪里来、速度上限、急停方式。写成一份说明，标明每条出自哪个文件的哪一处，交用户确认。
- 若它不是通过 ROS 2 `cmd_vel` 接收速度，就需要写一个桥接节点：订阅 collision\_monitor 输出的速度，按该代码的方式下发给底盘。桥接节点必须在收不到速度时下发停止。
- 只读不改：不要修改、删除或移动这个目录里的文件；需要用时复制到本项目工作区。
- 不要运行里面任何可能让机器狗动起来的程序，除非用户明确要求并确认现场有人可急停。
- 目录名中的 lite3 可能指机器狗型号，请向用户确认，不要据此自行查找型号参数当作事实。
- 如果从算力盒访问不到这台服务器，请用户把该目录拷贝过来。

| 项 | Nav2 需要什么 | 接真机时要确认的 |
| --- | --- | --- |
| 速度指令 | collision\_monitor 的输出接到底盘接收的速度话题 | 话题名；消息类型是 `Twist` 还是 `TwistStamped`（Nav2 有参数切换，按安装版本核实默认值）；不一致时用重映射或一个转换节点 |
| 控制模式 | 底盘处在能接收速度指令的状态 | 机器狗是否需要先切到某种运动模式、由谁、何时切；速度指令中断后底盘是否自动停下（看门狗超时） |
| 运动能力 | MPPI、velocity\_smoother、collision\_monitor 共用同一组速度和加速度上限 | 最大前进、横移、转向速度及加速度；能否横移决定 `motion_model` |
| 里程计 | TF `odom→base_link` 和 `nav_msgs/Odometry` 话题 | 话题名、频率、坐标系名是否就是 `odom` / `base_link`；与建图模块发布的 `map→odom` 不冲突（同一个 TF 只能有一个发布者） |
| 机器人外形 | footprint（外轮廓多边形），供代价地图和 collision\_monitor 使用 | 机身长宽和安全余量 |
| 坐标系树 | `base_link` 到各传感器的静态 TF（一般由 URDF + robot\_state\_publisher 提供） | 由谁发布；是否已有 URDF |
| 障碍传感器 | 点云接到局部 / 全局代价地图的障碍层和 collision\_monitor | 话题名、坐标系、频率、时间戳是否与全系统时钟一致 |
| 急停与人工接管 | 人拿遥控器接管时，Nav2 不应再下发速度 | 急停 / 接管状态能否从某个话题读到；读得到就由 nav\_executive 取消当前 `navigate_to_pose`，并将任务记为 CANCELED |

**接真机的顺序**（待底盘和传感器就绪后做，每一步都要有人在旁边、随时可以急停）：

1. 不开 Nav2，用 `ros2 topic pub` 发很小的速度，确认方向、单位和停止行为正确；断开发布后底盘会停下。
2. 确认 TF 树完整（`ros2 run tf2_tools view_frames`），点云在 RViz 里与机身位置对得上。
3. 只开 collision\_monitor，人走到机器狗前方，确认会减速和停下。
4. 在空旷处用低速上限跑短距离的 `navigate_to_pose`，再逐步加大距离和速度。

## 五、Nav2 配置要点

用到的节点：bt\_navigator、route\_server、planner\_server、smoother\_server、controller\_server（MPPI）、behavior\_server、局部与全局代价地图、velocity\_smoother、collision\_monitor，由 lifecycle\_manager 启停。**不用 AMCL**（定位由建图模块提供）。

**bt\_navigator**：默认行为树设为 Nav2 自带的路网行为树。

```yaml
bt_navigator:
  ros__parameters:
    global_frame: "map"
    robot_base_frame: "base_link"
    navigators: ["navigate_to_pose"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator::NavigateToPoseNavigator"
    default_nav_to_pose_bt_xml: "$(find-pkg-share nav2_bt_navigator)/behavior_trees/navigate_on_route_graph_w_recovery.xml"
```

这棵行为树的流程：用 Route Server 的 `ComputeRoute` 算路，离路网较远时用 planner\_server 补“最初 / 最后一段”，平滑后交给 `FollowPath`；路径因碰撞失效或目标更新时重算；失败时轮流清代价地图、等 5 秒、后退 0.3 米，整体重试 6 次。它引用的名字必须配置好：planner `GridBased`、平滑器 `route_smoother`、控制器 `FollowPath`、恢复动作 `Wait` / `BackUp`。**需要先核实 Jazzy 安装包里该 XML 存在，并以包内版本为准。**

**【实施更新 2026-11-05】** 已核实：Jazzy 1.3.13（apt）的 `nav2_bt_navigator/behavior_trees/` 中**没有**这个 XML，但 `ComputeRoute` / `ComputeAndTrackRoute` 行为树节点库已安装。经用户同意：从 Nav2 官方仓库较新分支取该 XML，逐个核对节点在 Jazzy 中存在后，作为本项目文件保存在 `navigation_agent/` 中，`default_nav_to_pose_bt_xml` 指向本项目的副本。

**【实施更新 2026-11-05，阶段 2】** 实际副本是 `navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_route_graph_w_recovery.xml`，取自 `kilted` 分支（`main` 分支依赖 Jazzy 没有的节点）。共 5 处修改（文件头注释有记录）：
1. 删掉 `error_msg` 端口（Jazzy 没有）。
2. 删掉 `Wait` 的 `error_code_id`（Jazzy 没有）。
3. Jazzy 没有 `WouldARouteRecoveryHelp`，改为算路失败时清一次全局代价地图再重试。
4. 修正上游缺陷：原版在目标正好落在路网节点上时，“最后一段”判断返回失败，导致每个目标都被立即中止；改为“已经足够近就算成功”。

5. **【阶段 3 新增】** “路径仍有效就不重算”的判断，额外要求路径终点就是当前目标。原因：行为树的黑板会保留上一个目标的路径；新目标一旦算路失败一次，旧路径（终点就是机器人当前位置）会被拿来执行，新目标立刻被报告为“成功”。仿真中已复现并修复。

上文描述的流程（算路、补首末段、平滑、跟踪、路径失效重算、6 次恢复重试、恢复动作）不变。Jazzy 已内置 `ComputeRoute` 等路网行为树节点，不需要 `plugin_lib_names`。

**由此带来的限制**：该树用 `ComputeRoute` 而非 `ComputeAndTrackRoute`，所以 Route Server 的路线操作插件（AdjustSpeedLimit、CollisionMonitor、ReroutingService）不运行：按边限速不生效；外部要触发重算就重发同一目标。

**route\_server**：

```yaml
route_server:
  ros__parameters:
    base_frame: "base_link"
    route_frame: "map"
    graph_filepath: "/opt/dog_nav/maps/current/route_graph.geojson"
    edge_cost_functions: ["DistanceScorer", "DynamicEdgesScorer", "SemanticScorer", "CostmapScorer"]
    DistanceScorer:
      plugin: "nav2_route::DistanceScorer"
    DynamicEdgesScorer:
      plugin: "nav2_route::DynamicEdgesScorer"
    CostmapScorer:
      plugin: "nav2_route::CostmapScorer"
      costmap_topic: "global_costmap/costmap_raw"
      invalid_on_collision: true
    SemanticScorer:
      plugin: "nav2_route::SemanticScorer"
      semantic_key: "class"
      semantic_classes: ["sidewalk", "plaza", "ramp", "road", "stairs"]
      sidewalk: 0.0
      plaza: 2.0
      ramp: 3.0
      road: 8.0
      stairs: 50.0
    enable_nn_search: true
```

- 参数名来自 Jazzy 分支的 nav2\_route README，**使用前对照安装版本核实**；语义代价数值为示例。
- **【实施更新 2026-11-05】** 已用 `ros2 param list /route_server` 核实，以上参数名在 Jazzy 1.3.13 中都存在。实际配置另加 `DistanceScorer.speed_tag: "nav2_speed_factor_unused"`（原因见 4.1），所以路网代价 = 纯距离 + 语义类别代价。关路服务名为 `/route_server/DynamicEdgesScorer/adjust_edges`。**【实施更新 2026-11-06】** 上面的 `stairs: 50.0` 只是加代价，绕不开时仍会走楼梯，与 8.2“不允许走楼梯”矛盾；现在楼梯边在交给 Route Server 前就从路网中去掉了（见 8.2），实际配置的 `semantic_classes` 里已不含 `stairs`。
- **【实施更新 2026-11-05】** CostmapScorer 已在仿真中验证有效：路上放墙后，Route Server 只重算一次就避开了被堵的边。仿真中曾因北侧道路离墙太近、被判为堵塞，导致两条路都“不通”，于是清空代价地图、来回摇摆。路网按实际道路位置标注。
- CostmapScorer 的作用：行为树发现路径被堵重算时，让 Route Server 避开代价地图上已被堵的边，否则可能返回同一条路。实际效果必须在仿真中验证。

**控制与代价地图**：

- MPPI：`motion_model` 在 `Omni`（能横移）和 `DiffDrive` 中选，待确认；速度上限先取底盘建议值的一半。
- 速度链路：controller\_server → velocity\_smoother → collision\_monitor → `cmd_vel`。collision\_monitor 直接读点云，是最后一道保险。
- 全局代价地图：静态层（订阅 `/map`）+ 障碍层 + 膨胀层，**必须有障碍层**，否则行为树发现不了路上的堵塞。
- 局部代价地图：约 10 m × 10 m 滚动窗口，障碍层 + 膨胀层。
- **【实施更新 2026-11-05】** 配置文件为 `navigation_agent/src/dog_nav_bringup/config/nav2_params.yaml`，启动文件为 `launch/nav2.launch.py`（实机）和 `launch/sim_nav.launch.py`（仿真）。目前机器人相关数值都是仿真 TurtleBot4 的：外形半径 0.22 m、速度上限 0.5 m/s、`motion_model: DiffDrive`；障碍传感器在仿真里用 2D 激光 `/scan`，不是点云。接机器狗前必须按 4.5 确认后替换。

## 六、环境与已知信息

### 6.1 硬件与软件

| 项 | 已知情况 |
| --- | --- |
| 算力盒 | NVIDIA Jetson T4000（Thor 平台），64 GB 统一内存，与建图、定位、感知共享 |
| 系统 | JetPack 7.1，Ubuntu 24.04；系统 Python 受 PEP 668 保护，装包用 venv。**【实施更新 2026-11-05】** 实测 L4T R39.2、Ubuntu 24.04.4、功耗模式 70W、内存 59 GiB、磁盘剩 1.6 TB |
| ROS | ROS 2 Jazzy；是否已安装、Nav2 是否可用 apt 安装，由阶段 0 核实。**【实施更新 2026-11-05】** 已安装；Nav2 全套 1.3.13 已用 apt 装好（含 nav2\_route），不需要源码编译 |
| 大模型 | 首选 `Qwen3-30B-A3B-Instruct-2507-FP8`（非思考模式，约 31 GB），备选 Qwen3.5-35B-A3B / Qwen3.6-35B-A3B。**【实施更新 2026-11-06】** 阶段 4 评测后仍推荐 30B：工具顺序正确率 86.8%（加“说了没做”拦截后）、平均 1.3 s / 轮；Qwen3.5-4B 为 73.5%、2.8 s / 轮。详见 `DECISIONS.md` |
| 模型位置 | 正在 zhaolab 机器的 `~/models/Qwen3-30B-A3B-Instruct-2507-FP8` 下载（用 `~/qwen-env` 里的 modelscope）。同目录还有 `Qwen3.5-4B`。**zhaolab 是否就是算力盒待确认**，不是则需拷贝过去。**【实施更新 2026-11-05】** 已确认 zhaolab（10.162.254.63）就是算力盒 |
| vLLM | 容器 `ghcr.io/nvidia-ai-iot/vllm:latest-jetson-thor`；开启 `--enable-auto-tool-choice`，`--tool-call-parser` 须与模型匹配，按 vLLM 文档和模型卡确认，并用测试工具实际验证。**【实施更新 2026-11-05】** 算力盒上未装 Docker；经用户同意，阶段 4 安装 Docker + NVIDIA 容器运行时（需用户输入 sudo 密码）。**【实施更新 2026-11-06】** 已装 Docker 29.1.3 + nvidia-container-toolkit 1.19.1。算力盒直连 ghcr.io 太慢，镜像在用户电脑下载后拷入、校验 sha256 再 `docker load`（镜像内 vLLM 0.19.0）。启动脚本 `navigation_agent/scripts/serve_vllm.sh <模型目录名>`，容器名 `dognav-vllm`，只监听 127.0.0.1:8000。解析器已实测：Qwen3-30B-A3B-Instruct-2507 → `hermes`；Qwen3.5 → `qwen3_coder`（另加 `--reasoning-parser qwen3`）。30B FP8 在 Thor（sm110）上必须加环境变量 `VLLM_TEST_FORCE_FP8_MARLIN=1`，否则默认的 CUTLASS FP8 核（只支持 sm100）启动报错。30B 用 `--gpu-memory-utilization 0.60`，整机内存占用约 42 GB |
| 供电 | **【实施更新 2026-11-06 新增】** 跑大模型时整机输入功率峰值约 100 W（实测 102 W）。用 USB-C 240 W 电源时一到 86 W 左右就整机断电（推测线缆或载板输入保护限流，28 V × 3 A ≈ 84 W）；改电池供电后正常。上机器狗前要确认电池和供电线路能持续提供 ≥ 120 W |
| NVIDIA 公布的 T4000 速度 | Qwen3-30B-A3B 约 218 tok/s；Qwen3 32B 约 68 tok/s |
| 仿真 | 未定。Jazzy 对应 Gazebo Harmonic；ARM 平台上跑图形仿真可能吃力，你可以建议在另一台 x86 机器上跑仿真，或无头运行，先问用户。**【实施更新 2026-11-05】** 用户确认：在算力盒上无界面运行 Gazebo（TB3/TB4 仿真包已装）。10.214.194.234 装的是 ROS Iron 且磁盘已用 97%，不用于仿真。仿真用 Nav2 自带的 depot 世界 + TurtleBot4（通用差速机器人）；depot 模型（82 MB）从 Gazebo Fuel 直连下载太慢，已经从用户电脑中转放进算力盒 `~/.gz/fuel/` 缓存 |

### 6.2 参数建议初值（均待实测调整，放在一个配置文件里）

| 参数 | 初值 | 用途 |
| --- | --- | --- |
| `min_score` | 0.6 | find\_place / find\_road 低于此分不返回 |
| `ambiguity_margin` | 0.1 | 前两名分差小于此即判为歧义 |
| `confirm_distance_m` | 300 | 路线超过此长度先问用户 |
| `nominal_speed` | 0.8 m/s | 预估用时，应与实际速度上限一致。**【实施更新 2026-11-05】** 仿真阶段设为 0.5（仿真机器人速度上限） |
| `loc_timeout_s` | 2 | 定位状态超时视为 UNKNOWN |
| `loc_lost_timeout_s` | 5 | LOST 持续超过此时长则主动取消任务 |
| `edge_match_max_dist_m` | 3.0 | 位姿匹配路网边的最大距离 |
| `default_close_ttl_min` | 120 | 用户未说时长时关路的默认时长 |
| `max_events` | 50 | 状态记录里保留的事件数 |
| `llm_timeout_s` | 20 | 大模型单次请求超时 |
| `max_tool_calls_per_turn` | 8 | 一轮对话内工具调用上限，防止死循环 |
| `already_there_radius_m` | 1.0 | **【实施更新 2026-11-05 新增】** 距目标 approach\_pose 不超过此距离（或在 area\_polygon 内）时，start\_navigation 返回 ALREADY\_THERE |
| `battery_topic` | 空 | **【实施更新 2026-11-05 新增】** `sensor_msgs/BatteryState` 话题；为空表示没有电量，`get_robot_state` 不输出 battery\_pct |
| `robot_base_frame` | base\_link | **【实施更新 2026-11-05 新增】** 机器人本体坐标系名 |
| `llm_base_url` | http://127.0.0.1:8000/v1 | **【实施更新 2026-11-06 新增】** agent\_core 访问的本地 vLLM 地址 |
| `history_token_budget` | 4000 | **【实施更新 2026-11-06 新增】** 对话历史（不含系统提示词和工具定义）的估算 token 上限；低于它时历史只追加不改动，超过时一次性压缩到一半 |
| `history_full_turns_min` | 2 | **【实施更新 2026-11-06 新增】** 压缩时最新这几轮总是保留原文 |
| `history_max_turns` | 30 | **【实施更新 2026-11-06 新增】** 历史轮数超过这个数也触发一次压缩 |
| `forbidden_edge_classes` | ["stairs"] | **【实施更新 2026-11-06 新增】** 机器狗不能走的路网边类别（`metadata.class`），交给 Route Server 前从路网中去掉；`[""]` 表示不禁止 |

**【实施更新 2026-11-05】** 这些参数放在 `navigation_agent/src/dog_nav_bringup/config/agent_params.yaml`，格式为 ROS 参数文件（`/**: ros__parameters:`），place\_registry、nav\_executive 直接读取，agent\_core 也读同一个文件。另有 `map_root`（地图根目录，见 4.1）。

## 七、分阶段工作计划

按顺序做。每个阶段结束时向用户汇报：完成了什么、怎么验证的、遇到的问题和需要用户决定的事，等确认后再进入下一阶段。阶段 2 和阶段 4 可以并行。

| 阶段 | 内容 | 完成标准 |
| --- | --- | --- |
| 0. 环境核查 | 确认 JetPack / Ubuntu 版本、功耗模式、磁盘、内存、时间同步；是否已装 ROS 2 Jazzy；`apt-cache policy ros-jazzy-nav2-route`；路网行为树 XML 是否在 `nav2_bt_navigator/behavior_trees` 中；Docker 与 NVIDIA 运行时是否可用；记录空载内存基线 | 一份核查报告，写明每项结果，以及 Nav2 用 apt 还是源码编译的建议 |
| 1. 接口包 | 建工作区 `~/outdoor_navigation/navigation_agent`（**【实施更新 2026-11-05】** 原写 `~/dog_nav_ws`，按本文末尾的代码位置要求改），创建 `dog_nav_interfaces`：消息 `LocalizationStatus`、`MapUpdateNotice`、`NavStatus`、`NavEvent`（**【实施更新】** 另加辅助消息 `PlaceCandidate`、`Place`、`RoadSegment`，供服务返回结构化列表；可选字段用 `has_*` 标记，枚举用字符串常量）；服务 `FindPlace`、`GetPlaceInfo`、`FindRoad`、`GetRobotState`、`PreviewRoute`、`StartNavigation`、`GetNavStatus`、`CancelNavigation`、`CloseRoad`、`ReopenRoad`。字段按第四部分 | `colcon build` 通过；`ros2 interface show` 能显示全部定义；单独写一份与建图模块共用部分的说明，供用户发给同事 |
| 2. 假地图包 + Nav2 仿真 | 按 4.1 手工制作一份小场景地图包（至少 3 个地点、一处可绕行的环路），写地图包校验脚本；在仿真中用通用机器人跑 Nav2，定位用仿真真值 | 手动发 `navigate_to_pose` 能沿路网到达；路上放障碍物会绕行（验证 CostmapScorer）；调用 `adjust_edges` 关路后重发目标会避开。**【实施更新 2026-11-05】已完成**，三项全部通过，结果见 `DECISIONS.md`。“定位用仿真真值”：阶段 2 当时用的是静态恒等 `map→odom` 加 Gazebo 轮式里程计；阶段 3 发现机器人恢复动作后里程计漂移约 1 米，激光障碍物被画到路上、导航来回摇摆，已改为真正的仿真真值（Gazebo 给出的机器人真实位姿 → `sim_ground_truth` 节点发布 `map→odom`），阶段 2 的三项测试在新方式下重测通过 |
| 3. place\_registry + nav\_executive | 实现两个节点的全部服务、状态、状态记录和事件；写一个模拟定位状态的节点 | 在仿真中逐一覆盖：正常到达、障碍绕行、关路、定位 LOST、中途取消、各 reject\_reason；状态记录每个字段与 4.4 的来源一致；有单元测试。**【实施更新 2026-11-05】已完成**：以上全部在仿真中通过，另测了定位话题中断（→UNKNOWN）、导航中预览路线、地图更新（拒绝坏包、空闲时切换、导航中区域相交立即切换、不相交等任务结束再切），16 个单元测试通过。结果见 `DECISIONS.md` |
| 4. 大模型 + agent\_core | 启动 vLLM；写工具的 JSON Schema、系统提示词、agent\_core；先用模拟的 nav\_executive（按设定返回）开发；准备 50–100 条中文测试语句及期望的工具调用序列 | 工具调用能正确解析；输出评测报告：工具选对率、参数正确率、每轮延迟、显存占用；给出模型和解析器的建议。**【实施更新 2026-11-06】已完成**：代码在 `src/dog_nav_agent/`，评测集 `eval/testset.yaml`（63 个用例 68 轮，模拟后端），报告在 `eval/results/`；41 个单元测试通过。建议 Qwen3-30B-A3B-Instruct-2507-FP8 + `hermes`。评测中发现模型会“说了没做”（不调 cancel\_navigation 就说“已停止”），已在代码里加拦截（见 8.1 第 6 条）。另发现 USB-C 供电不足导致断电（见 6.1 供电）。结果见 `DECISIONS.md` |
| 5. 端到端 | 把真的 nav\_executive 接入仿真，用文字指令跑完整流程；整理 systemd 服务和启动顺序 | “带我去东门”等典型场景全部跑通；停掉 llm 时导航不受影响。**【实施更新 2026-11-06】仿真中完成**：带我去、问进度、停下、长路线确认、封路绕行 / 解封、改目的地、停掉 llm、定位丢失都跑通；systemd 服务已写好并测试，未设开机自启。端到端中又发现并修复了几处 agent 问题（“说了没做”的说法改用正则匹配、对话历史压缩（只追加，超过 `history_token_budget` 时一次性把旧工具结果换成代码生成的精简版、最早的轮次换成代码生成的备忘）、大模型故障轮次不进历史、改目的地必须先问），Nav2 改为组件模式（单进程）。真机（建图模块定位、机器狗底盘）尚未接入。详见 `DECISIONS.md` |

各典型场景的期望工具顺序（也是阶段 4 测试集的基础）：

| 用户说 | 期望工具顺序 |
| --- | --- |
| “带我去东门” | find\_place → preview\_route →（超过阈值先问）→ start\_navigation |
| “去东门要多久” | find\_place → preview\_route |
| “东门是哪个门” | find\_place → get\_place\_info |
| “到哪了” | get\_navigation\_status |
| “东区主干道在施工” | find\_road →（多段时追问）→ close\_road |
| “停下” | cancel\_navigation |
| “我们现在在哪” | get\_robot\_state |
| 导航中“改去图书馆” | find\_place → 问是否放弃当前任务 → cancel\_navigation → preview\_route → start\_navigation |

## 八、工作规则与待确认事项

### 8.1 工作规则

1. **先核实再写。** 本文里的 Nav2 参数名、action 字段、行为树文件名来自 Jazzy 分支的文档和源码。用之前在本机用 `ros2 interface show`、查看安装目录下的文件等方式核实；和本文不一致时，以安装版本为准，并告诉用户。
2. **不确定就说不确定。** 推测要标明是推测，不要当成事实写进代码或文档。
3. **不改 Nav2 源码。** 只改配置；确实需要改行为树，复制一份 XML 到本项目里修改，并先问用户。
4. **需要 sudo、删除文件、重启服务、改系统配置、写入 `/opt` 以外的系统目录时，先问用户。** 不用 `--break-system-packages`，Python 包一律装在 venv 里。
5. **守住 2.2 的决策。** 尤其是大模型不生成状态字段：代码里的每个对外字段都要能指出它来自哪里。认为某个决策有问题时，先提出来讨论，不要直接绕开。
6. **代码里的硬性约束不依赖提示词**：`start_navigation` 的前置检查由 nav\_executive 执行；agent\_core 校验 `place_id`、`edge_ids`、`task_id` 必须来自本轮工具返回值；大模型超时不影响正在进行的导航。**【实施更新 2026-11-06】** “本轮”实际实现为“本次对话”（本手册“导航中改去图书馆”的流程需要在下一轮使用上一轮 find\_place 返回的 place\_id）。另在代码里加了三条：路线超过 `confirm_distance_m` 时，preview\_route 必须在更早的用户轮次才能出发；find\_place 返回 ambiguous 时本轮不能对候选出发；**【实施更新 2026-11-06】** 本轮 find\_place 找到了上一轮没出现的地点（即用户提了新目的地）时，本轮不能 cancel\_navigation，必须先问用户是否放弃当前任务；回复里说“已出发 / 已停止 / 已取消 / 已封闭 / 已恢复通行 / 正在查询”而本轮没有成功调用对应工具时，退回模型改正一次，仍不对就改成固定回复“抱歉，这个操作没有执行，请再说一次。”
7. **记录决定。** 在工作区里维护一个 `DECISIONS.md`，记下每个重要技术决定、理由和核实结果。
8. **参数集中管理。** 6.2 的参数都放在配置文件里，不写死在代码中。

### 8.2 待确认事项（遇到时问用户，不要自行假设）

- [x] Jazzy 安装包里是否有 `nav2_route` 和 `navigate_on_route_graph_w_recovery.xml`：**【实施更新 2026-11-05】** `nav2_route` 有；XML 没有，改用本项目副本（见第五部分）
- [ ] 行为树里的后退恢复动作是否适合机器狗（**【实施更新 2026-11-05】** 目前保留，仿真三项测试都没有触发恢复动作）
- [x] **【实施更新 2026-11-05】新增**：Fast DDS 启动时偶尔丢失 lifecycle 服务应答，Nav2 卡在启动。阶段 5 整理 systemd 服务时要解决（例如启动重试，或改用其他 RMW 实现）。**【实施更新 2026-11-06】** 已处理：Nav2 改为组件模式（单进程，lifecycle 请求不跨进程），dognav-nav 服务 90 s 内不 active 自动重启。因为是偶发问题，没法证明已根治；如仍频繁出现，可考虑安装 Cyclone DDS（需要 sudo apt）
- [ ] **【实施更新 2026-11-06】新增**：“停下”类指令是否加关键词直通（不经大模型直接 cancel\_navigation）。评测中 30B 模型对“别走了”“停一下”经纠正后仍不调用 cancel\_navigation（现在会如实回复“没有执行”，但车不会停）。这改变 2.2“由大模型决定调用哪个工具”的决策，需用户决定（2026-11-06 用户答复暂不做）
- [ ] **【实施更新 2026-11-06】新增**：是否设为开机自启（`scripts/install_services.sh --enable` + 一次 `sudo loginctl enable-linger zhaolab`）
- [ ] **【实施更新 2026-11-06】新增**：机器狗上的供电能否持续提供 ≥ 120 W（见 6.1 供电）
- [ ] 机器狗能否横移（决定 MPPI 的 `motion_model`），底盘速度上限
- [ ] 底盘对接信息：4.5 表中“接真机时要确认的”一列（速度话题与消息类型、控制模式、运动上限、里程计、外形、URDF、急停）。**【实施更新 2026-11-06】** 已只读检查真机：云深处绝影 Lite3，运动主机 192.168.1.120（RK3588，Ubuntu 20.04，**无 ROS**），与算力盒网线直连（算力盒 192.168.1.210）。运动程序 jy_exe 走 UDP（43893 收指令，43897 发状态），没有 ROS 速度话题，需要在算力盒上写桥接节点把 `/cmd_vel` 转成高层速度报文；小脑上的 `Lite3_MotionSDK` 是关节级 SDK，不用于导航。设计草案和待确认问题见 `navigation_agent/docs/lite3_base_bridge.md`。小脑上的 `track`（跟人）程序也向 43893 发指令，导航时要避免两个控制者。**【实施更新 2026-11-06】** 桥接已实现：新包 `dog_nav_base`（`lite3_base_bridge`，参数 `config/lite3_base.yaml`），Nav2 的机器狗参数放在覆盖层 `config/nav2_params_lite3.yaml`（外形、速度、雷达点云 `/sensors/lidar/points`），`robot.launch.py` 已接入；里程计 odom→base_link 暂由桥接用机器狗自带的腿式里程计发布（建图模块若自己发布，把 `publish_odom_tf` 设为 false）。用假机器狗跑通全链路；真机还差：小脑 `network.toml` 把状态发给算力盒、现场核对方向和急停
- [ ] 避障点云的话题名和坐标系（**【实施更新 2026-11-06】** 雷达为禾赛 JT128，192.168.1.201；ROS 话题由建图模块的驱动发布，待确认）
- [ ] 是否有电池话题、麦克风、扬声器
- [x] 是否允许机器狗走楼梯-不。**【实施更新 2026-11-06】** 已实现：路网里 `metadata.class` 为 `stairs` 的边一律不能走（参数 `forbidden_edge_classes`）。Nav2 Route Server 的打分插件只能给某类边加代价、不能禁止，所以 Nav2 启动时和 nav\_executive 切换地图时都把这类边从路网中去掉后再交给 Route Server（写到 `~/.cache/dog_nav/route_graphs/`，不改建图模块的地图包）。只能经过楼梯才能到的地点，`preview_route` 返回 `ROUTE_ONLY_VIA_FORBIDDEN_EDGES`，机器狗会告诉用户原因
- [ ] 建图模块对 `LocalizationStatus.score` 的含义和共用接口字段的意见
- [ ] 建图、定位、感知在算力盒上的峰值内存（决定给大模型留多少）
- [x] 仿真在哪台机器上跑：**【实施更新 2026-11-05】** 算力盒本机，无界面运行

### 8.3 汇报格式

每个阶段结束或遇到阻塞时，用中文简洁汇报：做了什么；如何验证（贴关键命令输出）；发现了哪些与本文不一致的地方；需要用户决定的问题（给出选项和你的建议）。用户对机器人和 ROS 不是专家，解释概念时请用大白话。

代码应该放在zhaolab@zhaolab:\~/outdoor\_navigation$ pwd

/home/zhaolab/outdoor\_navigation这个路径中，注意做好项目管理，如果有用于测试的文件，测试完成后应该删除清理，不要留下痕迹。

仿真如果有必要可以在10.214.194.234服务器上进行。

**【实施更新 2026-11-05】**
- 代码实际放在 `/home/zhaolab/outdoor_navigation/navigation_agent/`（独立 colcon 工作区），Git 分支 `nav-agent/main`。
- 仓库根目录 `AGENTS.md` 要求“不加校验和容错分支”，与本文的地图包校验、前置检查、超时处理冲突。经用户同意，`navigation_agent/` 内以本文为准。
- 仿真在算力盒本机运行，不用 10.214.194.234（原因见 6.1）。该服务器上的参考代码 `lite3_avoidance_v1` 目录约 2.2 TB（主要是 logs），只拷代码和文档；算力盒无法直接 SSH 到该服务器，需经用户电脑中转。
