# 语言导航模块与建图模块的共用接口（征求意见稿）

本文给建图 / 定位模块的同事看，说明语言导航模块需要建图模块提供什么。消息定义在 ROS 2 包 `dog_nav_interfaces`（ROS 2 Jazzy）。标「待确认」的地方请直接回复意见。

## 1. 运行时接口

| 名称 | 类型 | 谁发布 | 说明 |
| --- | --- | --- | --- |
| TF `map→odom` | tf2 | 建图模块 | 全系统只能有一个发布者 |
| `/map` | `nav_msgs/OccupancyGrid`，QoS transient_local | 建图模块（现阶段由 map_server 加载地图包） | 帧 `map` |
| `/localization/status` | `dog_nav_interfaces/msg/LocalizationStatus` | 建图模块 | 见下 |
| `/map_update_notice` | `dog_nav_interfaces/msg/MapUpdateNotice` | 建图模块 | 见下 |

### LocalizationStatus

```text
string STATE_OK="OK"
string STATE_DEGRADED="DEGRADED"
string STATE_LOST="LOST"
builtin_interfaces/Time stamp   # 当前导航可用性判定时刻
string state                    # OK / DEGRADED / LOST，首次原生定位前为 NO_MATCH
float32 score                   # 当前适配器为可用性0/1标记，不是概率置信度
```

- 发布频率建议 ≥ 1 Hz。导航模块超过 2 s（`loc_timeout_s`）收不到即视为 UNKNOWN；LOST 持续超过 5 s 会主动取消当前导航。
- 当前适配器以0.2秒心跳及LIO更新发布状态。原生地图校正仍有效、传感器新鲜且运动一致时为OK，否则DEGRADED；未获得原生地图位姿时为NO_MATCH。DEGRADED拒绝新目标，不新增已在途任务取消。完整规则见[localization_health.md](localization_health.md)。

### MapUpdateNotice

```text
string map_version              # /opt/dog_nav/maps/ 下的版本目录名
string map_dir                  # 该版本目录的绝对路径
string[] changed                # 相对 parent_version 有变化的文件名，如 route_graph.geojson、places.json、nav_grid.yaml
geometry_msgs/Polygon changed_region  # 变化区域，帧 map，单位米；为空表示未给出
```

- 手册原文只写了 `changed` 一个字段名，没有类型。这里按「有变化的文件列表」实现。**待确认**。
- 导航模块的处理方式：先校验新版本；空闲时立即切换；导航中先等任务结束再切换；只有 `changed_region` 与当前路线相交时，才中断当前导航、切换后重发同一目标。`changed_region` 为空时不中断，等任务结束再切换。

## 2. 地图包格式

目录 `/opt/dog_nav/maps/<map_version>/`，`/opt/dog_nav/maps/current` 是指向当前版本的符号链接。

| 文件 | 格式 | 内容 |
| --- | --- | --- |
| `map_meta.yaml` | YAML | `map_version`、`parent_version`、`frame_id`（固定 `map`）、`created_at` |
| `nav_grid.yaml` + `.pgm` | Nav2 map_server 格式 | 可通行 / 不可通行 / 未知，建议 0.1 m |
| `route_graph.geojson` | Nav2 Route Server GeoJSON | 路网节点和边 |
| `places.json` | JSON | 地名库 |

- 路网节点：`id`（0–65535，跨版本不变）、坐标 `[x, y]`（帧 `map`）、`metadata.name`（可选）、`metadata.class`（junction / gate / endpoint / waypoint）。
- 路网边：有方向，双向路写两条；`id` 不与节点重复；`startid`、`endid`、`overridable: true`；`metadata.name`（可选）、`metadata.class`（sidewalk / road / plaza / ramp / stairs）、`metadata.speed_limit`（百分比，可选）、`metadata.length_m`、`metadata.slope_max_deg`、`metadata.width_min_m`。id 上限 65535 来自 Nav2 Route Server 接口的 `uint16`。
- 地名记录：`place_id`、`name`、`aliases[]`、`category`、`description`（可选）、`approach_node_id`（必须在路网中）、`approach_pose {x, y, yaw}`、`area_polygon`（可选）。
- 加载校验（任一不过就拒绝该版本）：id 范围和唯一性；边两端节点存在；`approach_node_id` 存在；`approach_pose` 落在可通行格；`map_meta.yaml`、`route_graph.geojson`、`places.json` 三个文件的 `map_version` 一致（后两者在 JSON 顶层带 `map_version` 字段）。
- `metadata.speed_limit` 用整数百分比（如 `80`）。
- 路网按实际道路位置标注。导航根据实时代价地图判断路段是否被堵。

样例地图包位于 `navigation_agent/maps/sample/`，可直接参考（生成脚本 `navigation_agent/tools/make_sample_map.py`）。

## 栅格模式补充（2026-11-09）

原第2节为route模式。新的grid模式统一读取map_meta.yaml的nav_grid与annotations(YAML)，不要求route_graph或approach_node_id；精确格式见grid_navigation.md。运行中地图更新暂不支持，明确拒绝通知。单帧匹配事件与持续导航健康状态已分离，具体参数和状态契约见[localization_health.md](localization_health.md)。
