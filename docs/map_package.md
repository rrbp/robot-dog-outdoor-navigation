# 保存地图包：定位、语义与导航共用坐标

地图包的入口是 `map_meta.yaml`。它把同一版地图中的栅格、定位观测和人工标注联系起来：Nav2 读取格图，RTAB 读取历史观测，地点注册表读取命名标注。它们共享 `map` 坐标和米制单位，但用途不同。

## 目录与持久化格式

```text
maps/<site>/
  map_meta.yaml                    bundle_schema: outdoor_navigation.map_bundle.v1
  nav_grid.yaml / nav_grid.pgm      Nav2 原生地图，0.30 m
  config/
    rtabmap_b.yaml                  本图的 RTAB 配置
    nav_grid.yaml                   本图的格图生成配置
  localization/
    rtabmap.db                     RTAB SQLite 原生观测、特征与约束
    optimized_poses.txt / .json    固定图，id、源时刻、weight、map←base_link
    extrinsics.yaml                当次外参与来源
  annotations/annotations.yaml      点/区域与可选停靠姿态的人工源
  semantic_places.json              只供查询的派生目录
  nav_grid_preview.png              人工预览
  native_nav_metrics.json           原生生成摘要
  node_nav.csv / graph_binding.json 逐节点证据及优化图绑定记录
```

清单路径相对清单目录，`frame_id: map`、`units: m`、map_version 标识坐标和版本；SHA256用于追溯来源。地图服务器读取 YAML 的 resolution/origin/negate/occupied_thresh/free_thresh；PGM 白254=Free、黑0=Occupied、灰205=Unknown，第0行在地图局部最大Y一侧。Windows 镜像没有 B/C 的大数据库，不能直接作为完整运行包搬迁。

同一份固定优化图用于栅格融合和 DB 优化位姿缓存绑定；不能将不同优化结果下的地图层拼接。已有图定位加载本图包的配置和外参，新建图或离线重建才读取新模板/参考图。早期 `tests/output/terrain_sampling/grid_coarse/navigation`、`tests/output/terrain_sampling/shared` 和 `annotations/navigation` 是正式包的别名，不是额外可删除的数据库。

## 标注、停靠与路网

`annotations.yaml` 的每项含 name/type/vertices/map_version，顶点是米制 XYZ；点有一个顶点，多边形至少三个。任意手绘坐标不会随图优化自动变形。到达位置独立保存为可选 `approach_pose: {x,y,yaw}`，由人在图上指定，不能从区域中心猜测；8770 校验其落在 Free 格。保存同一文件时只用一个编辑器，避免旧 8769/RViz 覆盖网页中的新字段。

`semantic_places.json` 是只读查询目录，包含 schema/map_version/frame_id/units 及各地点的 name/type/vertices/area_polygon；名称也是当前派生 ID。旧导出器的 approach_pose/approach_node_id 留空，不能将该 JSON 当作可执行 places.json。现场 grid 模式读取地图包标注中的到达姿态并用 NavFn 规划；旧 route 模式仍需要自己的 `route_graph.geojson`、`places.json` 和节点 ID。两者均需实际定位与独立运动授权。

## 保存图与新生成默认

| 地图 | 用途与已保存配置 |
|---|---|
| 第一代 `lite3_480s_working` / `lite3_480s_frozen` | 早期数据库及高程；466有效节点，无当前导航 PGM。 |
| B `lite3_480s_b` | 旧 8769 和独立保存图脚本默认。3807 节点、depth stride 1、45°、OccupancyThr=.35（16支持）。版本 `lite3_480s_b_e3a44588fb_3c68bec704`。 |
| C `lite3_480s_stride4` | 户外现场入口和网页新建默认参考；2989 节点，depth stride 1、45°、OccupancyThr=.43（8支持）。版本 `lite3_480s_stride4_b6120793e0_1a52745a33`。 |

C 栅格阈值更新沿用同一 DB 和固定图，见[地图报告](../maps/lite3_480s_stride4/REPORT.md)。B 的对照见[障碍实验](../tests/output/navigation_obstacles/REPORT.md)。退役2 Hz 版本的紧凑证据见项目清理清单；不与 C 混称。

离线生成使用显式目标，避免脚本省略参数时覆盖 B：

```bash
MAP_DIRECTORY=/home/zhaolab/outdoor_navigation/maps/new_site \
  bash application/scripts/export_global_navigation.sh
```

准备目标包的定位 DB、外参和固定优化图；若从 DB 首次导出固定图，加 `EXPORT_GRAPH=true`。生成入口先把应用模板写入目标 `config/` 再导出和绑定。新模板离线 depth stride 1，8770 在线分类 stride 2；详细参数及几何解释见[全局导航](global_navigation.md)。现场静态 Free 证据不能取代净空、动态障碍检查或导航授权。
