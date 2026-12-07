# 当前生成模板与 RTAB-Map 原生默认对照

更新：2026-11-09。本表比较当前 `rtabmap_b.yaml`/`nav_grid.yaml` 生成模板，不把模板名称B与已保存B包混为一谈。未来生成默认为dense45/8支持（阈值`.43`）；服务绑定和8769标注仍使用3807节点、16支持、阈值`.35`的已保存B，未迁移或重建。

## 1. 当前选择与数据含义

正式配置保留普通视觉处理 **1 Hz**，并保存普通处理之间的中间 RGB-D/scan 观测；当前绑定的历史B保存 **3807 节点＝450 普通＋3357 中间**，新C保存 **2989＝447 普通＋2542 中间**。这些是各次采集的实际结果，不是配置保证的节点数，也不代表视觉检索提高到保存观测的约6–8Hz。

离线导航占用图使用深度每行每列都采样（`Grid/DepthDecimation=1`）、局部 5 cm 体素、`Grid/MaxGroundAngle=45°`、全局 30 cm 栅格；不裁剪障碍高度，不刷白机器人轨迹，不腐蚀、不射线补空、不人工补洞。全局融合采用已核对有限C数据集的“至少 8 个节点提供地面支持”等价概率设置。它不是人体/车辆语义删除器，也不是安全通行证明。

原生默认的准确含义是：本地固定版本 `downloads/rtabmap-0.23.13-Parameters.h` 中的 `RTABMAP_PARAM` 宏声明，而不是官方示例 YAML、ROS 启动包装器推导值或项目旧配置。部分宏受编译特性影响，表内保留分支，不能假称所有安装包只有一个默认值。本地留存未包含 `Parameters.cpp`；宏声明足以核对下表，不能据此虚构缺失源码已被审阅。

## 2. 项目显式 core 参数全表

范围：`application/config/rtabmap_b.yaml` 的全部 RTAB core 键，另加 `nav_grid.yaml` 与 `mapping.launch.py` 额外显式键。等于原生默认也列出，避免把“显式固定”误认为“改了算法”。

| 参数 | 原生默认 | 当前生成模板 / 作用 |
|---|---|---|
| Rtabmap/DetectionRate | 1 | 1 Hz；相同 |
| Rtabmap/CreateIntermediateNodes | false | true；创建普通处理之间的节点 |
| Mem/IntermediateNodeDataKept | false | true；保留中间节点原始观测 |
| Mem/BadSignaturesIgnored | false | false；相同 |
| Mem/BinDataKept | true | true；相同 |
| Mem/SaveDepth16Format | false | false；相同，不强制量化为毫米 uint16 |
| Mem/DepthCompressionFormat | .rvl | .png；32FC1 本来就使用 PNG，不等于把米值转成 16 位 |
| Mem/STMSize | 10 | 30 |
| RGBD/CreateOccupancyGrid | false | false；在线不缓存局部占用，离线重新分类 |
| RGBD/LinearUpdate | 0.1 m | mapping 0.1，localization 0 |
| RGBD/AngularUpdate | 0.1 rad | mapping 0.1，localization 0 |
| RGBD/ProximityByTime | false | false；相同 |
| RGBD/ProximityPathMaxNeighbors | 0 | 10；空间近邻可合并多节点扫描 |
| RGBD/ProximityMaxGraphDepth | 50 | 50；相同 |
| RGBD/LocalRadius | 10 m | 10；相同 |
| RGBD/ForceOdom3DoF | true | false；且 Reg/Force3DoF=false 时原生该选项不触发 |
| RGBD/StartAtOrigin | false | YAML true；launch mapping true / localization false；此参数原生仅定位模式有意义 |
| RGBD/OptimizeFromGraphEnd | false | false；相同，参考较老节点 |
| Reg/Force3DoF | false | false；相同，保留六自由度 |
| Reg/Strategy | 0（视觉） | 2（视觉后 ICP） |
| Icp/PointToPlane | 有 POINTMATCHER=true，否则 false | true |
| Icp/VoxelSize | 0.05 m | 0.1 |
| Icp/MaxCorrespondenceDistance | 有 POINTMATCHER=0.1 m，否则 0.05 m | 0.5 |
| Icp/Iterations | 30 | 30；相同 |
| Icp/CorrespondenceRatio | 0.1 | 0.2 |
| Icp/RangeMax | 0（关闭范围过滤） | 30 m |
| Grid/3D | 有 OCTOMAP=true，否则 false | true；局部保存 XYZ，并非全局输出一定是三维地图 |
| Grid/Sensor | 1（深度） | 2（深度＋扫描） |
| Grid/DepthDecimation | 4 | 1；不是在线视觉处理频率 |
| Grid/CellSize | 0.05 m | 局部分割 0.05；离线全局覆盖为 0.3 |
| Grid/RangeMax | 5 m | 20 m（在线及离线YAML都显式固定） |
| Grid/NormalsSegmentation | true | true；相同 |
| Grid/MaxGroundAngle | 45° | 45；回归原生值，不是项目另创的默认 |
| Grid/MaxObstacleHeight | 0（不裁剪） | 0；相同，不是离地高度 |
| Grid/RayTracing | false | false；相同 |
| Grid/FootprintLength | 0 | 离线显式 0；相同 |
| Grid/FootprintWidth | 0 | 离线显式 0；相同 |
| Grid/FootprintHeight | 0 | 离线显式 0；相同 |
| GridGlobal/ProbHit | 0.7 | 0.500001 |
| GridGlobal/ProbMiss | 0.4 | 0.49 |
| GridGlobal/OccupancyThr | 0.5 | 0.43 |
| GridGlobal/FootprintRadius | 0 m | 0；相同，不按轨迹清障 |
| GridGlobal/Eroded | false | false；相同 |
| Mem/IncrementalMemory | true | launch mapping true / localization false |
| Mem/InitWMWithAllNodes | false | launch mapping false / localization true |
| Mem/LocalizationReadOnly | false | launch mapping false / localization true |
| RGBD/ProximityBySpace | true | launch mapping true / localization 初始 false；首个原生 loop_closure_id>0 后适配器一次性开启 |

未显式改变但影响分割/融合的原生值：`Grid/PreVoxelFiltering=true`、`NormalK=20`、`ClusterRadius=0.1 m`、`MinClusterSize=10`、`FlatObstacleDetected=true`；`GridGlobal/ProbClampingMin=0.1192`、`ProbClampingMax=0.971`。45°是局部法线分类阈值，不是机器人可爬坡验收阈值。

## 3. ROS 包装层与独立深度点云

下面不是 Parameters.h 中的 core 参数，不能混进“RTAB core 默认”列。

- RTAB 节点：`frame_id=base_link`、`map_frame_id=map`、`odom_frame_id=odom`、`publish_tf=true`；订阅 RGBD 和 scan_cloud，关闭单独 RGB/depth；`approx_sync=true`，topic/sync 队列各 50；qos/qos_image/qos_camera_info/qos_scan/qos_odom 都为 1（可靠 DDS）。`wait_for_transform=0.2 s`，`pub_loc_pose_only_when_localizing=true`。
- 本地 `CoreWrapper.cpp` 可直接核对：frame/map 原生也是 base_link/map；odom_frame_id 原生为空；wait_for_transform 原生 0.2；pub_loc_pose_only_when_localizing 原生 false；odom_tf_linear_variance/odom_tf_angular_variance 原生都为 0.001，项目显式固定相同值，单位分别 m²/rad²。它们不是 FAST 输出的协方差；旧 `odom_default_*` 键不被这个版本读取。
- RGBDSync：approx_sync=true、最大间隔 0.04 s、topic/sync 队列各 30、qos/qos_camera_info=1。0.04 是项目显式同步窗口；不要把旧 RTAB 节点处未声明的 0.06 当成生效参数。
- `/depth_cloud`：approx_sync=true、最大间隔 0.04 s、队列各 30、qos/qos_camera_info=1；decimation=2、min_depth=0.2 m、max_depth=8 m、voxel_size=0.05 m、filter_nans=true。这是供独立局部高程的点云支路，**不覆盖离线 nav_grid 的 DepthDecimation=1**。

> 工程注记：本地留存没有 RGBDSync、CommonDataSubscriber、point_cloud_xyz 的完整声明文件，因此这里完整列出项目设置，但不把未经本地源码核对的包装层默认冒充已核对事实。core 对照表不受此缺口影响。

## 4. “8 支持”究竟怎样工作

原生占用融合不是整数投票器。它维护占据对数几率：

`L = log(p/(1-p))`，一次障碍命中加 `logit(ProbHit)`，一次地面支持加 `logit(ProbMiss)`，并应用原生上下限截断。

本项目选择使每次障碍只增加约 **0.000004053**，每次地面支持减少约 **0.0400053**；输出阈值 `logit(0.43)≈−0.281851`。原生浮点下7次地面支持约p=0.430444687，仍为Occupied；8次地面再加C图最多2989次障碍命中约p=0.423620667，为Free。这是有限数据集上的等价集合，不是原生实现变成了永久整数投票器。

同一节点、同一格最多一次地面更新和一次障碍更新，一帧几百个点不是几百票。无观测仍为Unknown；支持不足的黑格不必然是真实障碍。支持可以跨不同经过，不要求连续时间；此设置几乎忽略障碍命中，误分地面仍可能让固定物体被接纳。原生上下限截断及后续新增证据依然生效，长期无限在线运行不能直接沿用“8”结论，也不是人体/车辆语义删除。

已保存C `maps/lite3_480s_stride4/` 有2989节点，8支持结果Free40896，所有节点位置在同一四邻接Free分量，版本 `lite3_480s_stride4_b6120793e0_1a52745a33`；这不是足迹净空或安全验收。其证据见该包 `REPORT.md` §7。已保存B保留3807节点和历史`.35`/16支持；旧推导和dense45结果仍在 `tests/output/navigation_obstacles/REPORT.md` §6、§9，不因推广模板而改写历史。

## 5. 实际生效入口与覆盖优先级

```text
mapping.launch.py / system.launch.py
  → rtabmap_b.yaml
  → mapping.launch.py 的模式相关覆盖
  → RTAB 保存 DB 观测及参数

原生编译默认 → DB 最后保存参数 → nav_grid.yaml.local_grid
                                         ↓ LocalGridMaker（5 cm）
                       local 参数 → nav_grid.yaml.global_grid
                                         ↓ OccupancyGrid（30 cm）
固定优化位姿中的全部节点 ────────────────────┘
```

离线适配器 `application/native_nav/export_nav_grid.cpp` 明确按此顺序合并；所以单改 rtabmap_b.yaml 不会让旧 DB 自动采用新离线分割值，关键离线选择必须在 nav_grid.yaml 显式覆盖。2026-11-09已将RangeMax=20、NormalsSegmentation=true在离线YAML显式固定，与当前图的已记录有效值相同，不重算地图。反过来，nav_grid.yaml 未写出的键会继承 DB，而不是必然使用新 YAML。`worker_threads=4` 是导出适配器并行选择，不是 RTAB 原生参数。

硬编码的执行选择还有：只读 DB、固定优化位姿、按源节点 ID 有序合并、不重新优化；OpenCV 单线程、禁用 OpenMP 嵌套并行。地图编码为原生三态→PGM 0/254/205，map-server YAML 的 occupied_thresh=.65/free_thresh=.196 只是解码这些已经分类好的颜色，**不是另一次 .43 原生融合阈值**。

历史 `tests/run_terrain_sampling.sh` 明确覆盖 DepthDecimation=4，属于保留的旧实验入口，不得作为正式默认生成器。`tests/run_navigation_trial.sh` 以保存的历史试验配置为起点逐步做单变量覆盖，保留实验含义。旧 `application/scripts/export.sh` / `export_map.py` 从 ROS cloud_ground 导出高程并冻结地图，不是此原生静态占用格生成流程；高程图也不是 nav_grid 的前置依赖。

此表的 depth stride 1 属离线生成模板。网页在线建图独立启用原生 wrapper 与 depth stride 2，已有图定位继续读包内快照。离线导出请显式设置 MAP_DIRECTORY，避免省略时覆盖 B；操作见[地图包](map_package.md)。FAST-LIVO2 启动配置见[接口](../api.md)。
