# 历史冻结地图：数据库、地形与语义的文件实解

本文保留 2026-11-06/07 的冻结地图与 A/B 导出实物盘点。正文中的缺口和拟议步骤是当时结论。当前导航包、路线和定位接口分别见[地图包](map_package.md)、[应用入口](../application/README.md)及[接口](../api.md)。

## 0. 当时对照产物：两套图不能混为一套

板端统一根目录是 `/home/zhaolab/outdoor_navigation`。历史 `maps/lite3_480s_frozen/` 与最新 `tests/output/terrain_sampling/` 来自同一原始录制，但观测节点集合和优化结果不同；即使都声明坐标系名 `map`，也不能直接互相叠加。

| 内容 | 历史480秒冻结图 | 最新中间节点A/B实验 |
|---|---|---|
| 数据库 | 613,322,752字节；476记录、466最终节点 | 3,938,480,128字节；3,807记录/最终节点，450普通+3,357中间 |
| 原始节点观测 | RGB、深度、扫描 | 3,807节点全部有RGB、深度、扫描；平均7.957Hz，仍不是全部7,205帧视频 |
| 缓存局部地面/障碍 | Data内有ground_cells/obstacle_cells | 两列均全部NULL；采集时显式关闭CreateOccupancyGrid，之后离线生成 |
| 空闲空间缓存 | empty_cells均NULL | empty_cells均NULL |
| 语义 | 六类语义点和逐关键帧记录 | 采集关闭语义，无新语义地图 |
| 全局高程 | 原生0.1m，37,379有效格 | A抽样1/0.1m，322,213格；B抽样4/0.3m，24,671格；同图基准抽样4/0.1m，152,874格 |
| 已保存全局障碍点云 | 没有单独文件，但数据库有局部障碍 | 没有。离线工具计算障碍后只统计数量，没有导出坐标 |
| 可直接导航的包 | 没有本场地完整导航包 | 仍没有，A/B仅比较地面与高度 |

**重要修正：本页后文“障碍数据没有丢”指原始传感器证据仍在、历史DB也有局部分类缓存，不表示最新A/B已经保存了全局障碍图。** 新图必须从自己的共享DB重建并输出障碍几何；不能拿CSV里的障碍数量代替坐标，也不能不经重投影就使用旧图障碍/语义。

### 0.1 最新共享目录：定位依据与实验记录

| `tests/output/terrain_sampling/shared/` 文件 | 真实含义 |
|---|---|
| `rtabmap.db` | 原生SQLite观测/特征/词典/位姿约束；主要定位资料和重新导出来源，不是PGM导航图 |
| `optimized_poses.json` | 最终固定图；每节点ID、源时间、weight和4×4的map←base_link矩阵；A/B共同空间依据 |
| `optimized_poses.txt` | 同一图的文本导出，供C++逐节点读取；不是另一条轨迹 |
| `odometry.json` | 4,773条纯LIO的`[源秒,x,y,z,qx,qy,qz,qw]`，位于odom，未接受历史图重排 |
| `graphs.json` | 回放过程中发布的图快照，含节点位置/ID/约束数；不是替代最终图的完整约束档案 |
| `info.json` | 每次RTAB处理的匹配ID和耗时等诊断数据，不是图像或地图 |
| `map_nodes.json` | 运行时收到节点的weight及RGB/深度压缩字节数摘要，不是全部图像数据 |
| `states.json` | 定位/建图状态消息时序；有消息不等于定位准确 |
| `rtabmap.yaml`、`parameters.yaml` | 本次请求的配置与实际参数dump；需区分配置键是否被当前软件读取 |
| `extrinsics.yaml` | 本次实际使用的传感器外参，仍是test-only候选 |
| `acquisition.json` | bag路径、0.25倍回放、482秒窗口、参数覆盖和实验范围 |
| `coverage.json`、`summary.json` | 源扫描覆盖/重复、消息数量、匹配与延迟摘要，不是道路覆盖率 |
| `terrain.json`、`semantics.json`、`semantic_map_samples.json` | 本轮为`[]`，因为相应模块关闭；不是空白场景的观测结论 |
| `*.log`、`imu_initialization.txt`、`exit_code.txt`、`pids.txt` | 回放/进程/初始化的运行记录；旧PID不是当前在运行的进程 |

### 0.2 A/B导出：每个文件能用于什么

| 文件或目录 | 真实含义 |
|---|---|
| `depth_full/global_ground.pcd` | A的5,436,373个map中XYZ地面点；没有障碍、颜色、语义或原始帧归属 |
| `grid_coarse/global_ground.pcd` | B的1,673,594个map中XYZ地面点；同图基准直接复用它 |
| 各组`global_elevation_bag/metadata.yaml` | ROS bag存储格式、话题/类型等索引，不是像素图 |
| 各组`global_elevation_bag/global_elevation_bag_0.db3` | 序列化的`grid_map_msgs/GridMap`，话题`/terrain/global`；当前保存elevation层，未知为NaN。虽也叫db3，它不是RTAB观测数据库 |
| A/B的`node_terrain.csv` | 每节点ID、源时间、输入尺寸、地面/障碍数量及耗时；没有点坐标 |
| A/B的`native_grid_parameters.txt` | 原生RTAB地面生成参数；两组差异仅DepthDecimation1/4 |
| A/B的`native_terrain_metrics.json` | 全局/局部点计数、4-worker设置、真实墙钟/累计节点时间和峰值RSS |
| 各组`native_pcl_metrics.json` | 原生高程格宽、中心、尺寸、有效高度格和资源统计 |
| `matched_control/` | 只有复用B点云生成的0.1m高程及指标，无额外点云副本 |
| 根目录`results.json`、`comparison.json` | 同图/同观测审计和资源/覆盖统计、坐标布局与图像口径 |
| `comparison.png`、`comparison_zoom.png` | 静态审阅图，不是可发送给Nav2的地图；局部窗口有意选在A新增支撑明显处 |
| `REPORT.md`、`resume.json`、`acquisition_failure.json` | 唯一实验解释、断电恢复/完成记录、首轮失败的紧凑证据 |
| `acquisition/`、`stages/`、`variants.log`、`analysis.log`、`plot.log` | 阶段资源采样/日志，不是导航必需数据 |
| `export_dense_terrain`、`native_pcl_build/` | 薄原生导出程序与构建目录，不是地图 |

原始全视频仍在已有480秒输入bag中：`tests/output/lite3_480s_input/bag/`；它记录时间同步相关的相机、LiDAR和IMU消息，不是一份已经配准完的“全部RGB-D全局点云”。原始采集位于`/home/zhaolab/Data/benchmark_data/`，本轮未修改。

### 0.3 定位与导航怎样共用地图，而不混淆职责

定位档案与规划图需要共用**同一优化图版本和坐标定义**，不需要使用同一份数据表示。当前实现是FAST给出连续的odom←base_link，RTAB通过历史外观检索、几何验证及扫描配准建立/更新map←odom：

`T_map_base(t) = T_map_odom(t) × T_odom_base(t)`。

这里的视觉匹配是纹理特征和几何匹配，不是必须先识别“汽车/楼房”才能定位；规划也不用反复解析全部历史照片。当前未知起点门控必须先收到已接受视觉回环，再启用空间近邻匹配。纯LIO能连续运动估计，但不能凭自己决定该次启动在历史地图的哪个位置。先前480地图/300回访的未知起点实验仍是0次接受；A/B地形更密没有改变这一定位结论。

固定长期底图不妨碍动态导航：长期map内保留道路/稳定地形，odom内滚动维护新观测，再经当前TF把路线与局部障碍对齐。暂时障碍影响当前局部避让；真正堵路时也要影响全局绕行或路网封边。反复看到结构变化后才讨论长期更新。修改历史优化位姿则是另一类更新，必须重新摆放几何并复核地点标注，不能只改一张图片。

### 0.4 本次源码核对发现的实机接入缺口

- 地图侧发布`/localization/state`的String JSON，导航侧需要`/localization/status`的`dog_nav_interfaces/LocalizationStatus`（时间、OK/DEGRADED/LOST、score）。已有`fake_localization.py`只是开发占位，不是真实定位；当前建图侧状态主要依据接受匹配和消息年龄，也不是经过标定的精度概率。
- FAST当前确实发布源时刻的odom→base_link及带机身线/角速度的Odometry；导航基座配置`publish_odom_tf=true`也声明该TF。若两套启动默认同时用会重复发布；接入时必须只保留一个权威来源，不能把两路估计相同命名后叠加。
- FAST话题`/lio/odom`与Nav2配置`/odom`尚需统一，TF和导航使用的速度也要来自明确一致的契约。
- 当前实机Nav2覆写直接用`/sensors/lidar/points`，固定高度过滤0.15—1.2m，足迹和范围带confirm注记。它不是已经消费CuPy地形评分的接口，坡地/负障碍/身体包络和时间对齐尚需接入验收；新地面导出不能替代实时障碍接口。
- 现有导航包含Nav2 Route Server、NavFn、MPPI、速度平滑、Collision Monitor和默认disarmed的Lite3桥接代码；这些代码/配置的存在不证明本场地已实机导航。此轮未启动它们。

建议先完成**同一新图的地面＋障碍＋未知证据及粗导航候选**和**受控初始位置下的真实定位状态闭环**。复用已装RTAB LocalGridMaker/OccupancyGrid与Nav2，不自写规划算法；先回放/无运动接入验证，再单独授权短距离实机。可保留0.3m全局尺度，局部使用更细的地形/障碍与完整机器人足迹。语义车辆剥离、全场未知起点和持续长期地图更新分开推进，避免一次将所有未知量叠加。

最新数值及可复现命令见[唯一A/B实验报告](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/terrain_sampling/REPORT.md)。历史包逐文件细节继续见下文。

## 1. 先建立一个整体印象

**现在保存的不是一张“可以直接寻路的地图”，而是一套可以重新组织成导航地图的观测档案。** 它已经包含照片、深度、扫描、机器人历史位置、地面与障碍观测，以及一些地表类别信息。

可以把它理解成四层：

| 层次 | 它回答的问题 | 当前保存情况 |
|---|---|---|
| 观测与定位档案 | 当时看见什么？这些观测分别在哪里？回访时可以和谁匹配？ | RTAB 数据库、最终优化位姿、局部语义记录已保存 |
| 几何与地表证据 | 地面大约多高？哪里观测到障碍？表面像道路还是植被？ | 地面点、局部障碍点、高度格、六类语义概率已保存 |
| 机器人通行地图 | 按这台机器人的体型和能力，哪里能走、哪里不能走、哪里不知道？ | 有最后一帧局部通行评分，但没有这批实测地图的完整全局导航包 |
| 地点与任务知识 | “东门”“某栋楼入口”在哪里？从哪里接近它？ | 有标注接口和导航地名格式；300/480 秒地图的人工标注目前为空 |

**关键好消息：障碍数据没有丢。关键缺口：这些证据还没有转换成现有导航模块需要的实测地图包。**

```mermaid
flowchart TD
  A[RTAB 数据库：照片、深度、扫描、局部地面/障碍] --> C[最终优化位姿：把各次观测摆到同一 map 坐标]
  B[逐关键帧语义：相机局部点与六类概率] --> C
  C --> D[已有：全局地面、高度、语义表面]
  C -. 尚需实现并审核 .-> E[导航栅格：障碍、可通行、未知与代价]
  E -. 尚需生成并审核 .-> F[道路连接图]
  G[人工名称、区域、入口] -. 尚需转换 .-> H[places.json：可搜索地点与到达姿态]
  F --> I[已有 navigation_agent 接口与规划代码]
  H --> I
  E --> I
  J[当前仿真 sample-v2] --> I
```

这里的虚线表示本次发现的转换缺口，不表示已经实现。以下先解释已有数据，最后再讨论如何接通。

## 2. 480 秒冻结目录：每份文件负责什么

```text
lite3_480s_frozen/
  rtabmap.db                     观测、视觉特征、位姿约束等原生数据库
  version.json                   冻结版本、来源、数据库指纹、语义快照信息
  extrinsics.yaml                这次运行实际使用的传感器相对安装变换
  annotations.yaml               人工点/区域；本图为空
  semantic_keyframes/
    <节点ID>.npz                  相机局部语义点、外参、源时间
    optimized_poses.json          最终 map←base_link 位姿
    snapshot.json                 最终语义快照节点集合与位姿指纹
  semantic_surfaces.npz           按最终位姿摆放的全局 RGB-D 语义表面
  rtab_ground_points.npz          RTAB 优化后的地面 XYZ
  global_ground.pcd               同一地面点集的标准点云格式
  global_elevation_bag/           原生全局高度 GridMap 消息
  native_global.npz               原生高度消息数组的便捷副本
  native_global_derived.npz       高度、有效性、坡度、相邻高度差
  native_global_summary.json      格图尺寸、中心、分辨率、数组布局
  native_global_elevation.png     已生成的高度示意图
  simplified_terrain.npz/.json    另一路 5 cm 中位高度对照，不是原生格图
  simplified_terrain_bag/         上述对照格图的 ROS 消息
  browser/                       派生网页与显示清单，不是地图原始档案
  artifact_summary.json           导出产物概要
```

最后的局部地图另存于 `tests/output/lite3_480s_run/final_local_map/`，**不在这个冻结目录内**。网页把它作为独立 `odom` 视图展示，不能因此把它当成全程全局地图。

三个容易混淆的“位置”要先分清：

- **`base_link`**：以机器人机身 IMU 基准为原点，随机器人移动。一个历史节点的局部点表示“当时相对机器人在哪里”。
- **`odom`**：这一段 LIO 连续累积出来的坐标系；其历史轨迹不接受 RTAB 回环的逐节点重排。
- **`map`**：RTAB 最终图优化后的全局坐标系。导航地图与人工地点最终要在这个坐标系中一致表达。

这些坐标用米表示，但 `map` 不是经纬度，也不因为单位是米就自动成为测量真值。

## 3. 数据库不是一团点：它保存的是“带位置关系的观测档案”

### 3.1 节点、观测和连接分别是什么

480 秒的 `rtabmap.db` 大小为 **613,322,752 字节，约 613 MB**。直接读取 SQLite 后得到：

| 数据 | 实际数量 | 应该怎样理解 |
|---|---:|---|
| `Node` 记录 | 476 | 历史记录总数；不是 476 个已命名地点 |
| 最终优化位姿 | 466 | 当前冻结地图实际采用的历史机器人位置与姿态 |
| 顺序连接 | 465 条有效无向边 | 相邻历史位置之间的运动估计约束 |
| 视觉连接 | 21 条有效无向边 | 回访图像几何验证后形成的相对位置约束 |
| 空间近邻连接 | 1 条有效无向边 | 保留在最终图中的近邻约束 |
| `Feature` | 424,943 行 | 某幅图像中某个局部纹理特征的记录 |
| `Word` | 200,844 行 | 用于视觉检索的纹理词典条目，不是自然语言词汇 |

数据库的 `Link` 实际有 974 行，因为这些连接以两个方向保存。上表按两端都有最终位姿的有效连接去重。另有 10 个 `weight=-9` 节点不在最终 466 节点图中，不能简单拿所有数据库节点重新拼一次地图。

**为什么图中的连线不能直接拿来寻路？**

假设机器人在街道一侧看到了对面的建筑。视觉回环连接的是“两次观测之间应该相差多少位置和角度”，它并没有证明两处之间可以直线穿过去。中间可能隔着围栏、绿化带或台阶。

```text
位置 A ● ───── 看见同一建筑，得到位姿约束 ───── ● 位置 B
                中间仍可能有不可穿越的围栏

位姿图的边：帮助估计 A、B 在哪里
导航图的边：承诺 A、B 之间存在可走的通道
```

即使是顺序边，也首先只是位姿约束。历史上走过的轨迹可以成为候选道路的证据，但还需要通道宽度、环境变化与机器人约束等检查。

### 3.2 地面和障碍确实都保存了

476 条 `Data` 记录均保存了图像、深度、相机标定、扫描及扫描说明，也保存了 `ground_cells` 和 `obstacle_cells`。

这些名称里的 `cells` 容易让人误以为它们已经是一整张全局二维栅格。**按保存矩阵格式及对应源码，它们表示每个节点的局部三维观测点集合。** 每点四个 32 位槽位：前三个是局部 `base_link` 下的 X、Y、Z，单位米；第四个装 RGB 颜色位，不是障碍概率。

| 最终 466 节点的局部记录 | 观测点数之和 |
|---|---:|
| 地面观测 | 958,794 |
| 障碍观测 | 5,119,377 |

同一堵墙会被多次看见，因此 **511 万条障碍观测不等于 511 万个不同障碍物，也不等于去重后的全局点数**。

要把节点 `i` 的点放到最终地图，可以使用已保存的刚体变换：

\[
p_{map}=R_i p_{base,i}+t_i
\]

其中，`p` 是三维点；`R_i` 是节点最终姿态对应的三维旋转；`t_i` 是节点在地图中的三维位置。`optimized_poses.json` 的每个 4×4 矩阵把这两部分放在一起：左上 3×3 是旋转，最后一列前三项是平移，最后一行是 `[0,0,0,1]`。这不是 4×4 个地图格子。

所以，后续生成障碍地图不必只从 `global_ground.pcd` 猜测；可以回到数据库里的局部障碍证据，再按最终位姿组装。

> 工程注记：本次地面/障碍点数由每个压缩矩阵尾部的行数、列数、类型信息统计，没有批量解压全部点坐标。局部坐标与第四槽颜色含义同时核对了对应 RTAB 源码；这不是新运行一次全局点云融合。

### 3.3 没有障碍点，不代表那里已证实为空

本次全部 `empty_cells` 都是 SQL NULL，保存参数中 `Grid/RayTracing=false`。数据库也没有缓存完整全局 `opt_map`、`opt_cloud` 或网格表面。

这意味着：**没有一份现成的、全局完整的“已观测空闲空间”层可以直接取出来使用。**

```text
传感器 S -------- 测量射线 -------- ● 命中表面
           射线经过区域              表面之后
           可提供空闲证据            未知/被遮挡
```

扫描仍在，因此可以另行设计从测量射线恢复空闲证据的转换；但必须按真实传感器原点、有效量程和遮挡处理，不能把“没有点的地方”整片涂成可通行。空闲也不等于有地面支撑，例如坑洞上方的空气可能没有障碍，却不能落脚。

> 工程注记：保存的 `Grid/CellSize=0.05 m` 是 RTAB 局部观测离散尺度；`Grid/MaxGroundAngle=35°` 是地面分割参数，**不是机械狗已经验证可爬 35° 坡**。地面/障碍分类本身也会有误差。

## 4. 高度图：回答“多高”，还没有回答“能不能走”

### 4.1 原生全局高度图

`global_ground.pcd` 与 `rtab_ground_points.npz` 保存同一组 **617,541 个全局地面点**，每点只有 XYZ。它们不包含全部障碍，也不是完整 LiDAR 地图。

`grid_map_pcl` 随后把地面点投进水平小格，形成一张“每个水平位置存一个地面高度”的表。当前原生分辨率是 **0.10 m**：每格代表 10 cm × 10 cm 的水平区域，而不是一个传感器点。

| 原生格图属性 | 480 秒实际值 |
|---|---:|
| 坐标系 | `map` |
| 水平矩形尺寸 | 125.8 m × 131.9 m |
| 格阵列 | 1258 × 1319，共 1,659,302 格 |
| 有效高度格 | 37,379 |
| 可计算坡度的格 | 4,272 |
| 有相邻高度差的格 | 30,548 |

默认处理包含 2 cm 点云降采样、离群点去除、格内点簇分析；每格至少需要 4 点，当前高度取**各有效点簇平均高度中的最小值**，不是最低单点的高度。这样会舍弃支撑不足的格，而不是每遇到一个孤立点就宣称地面已知。

有效高度只占外围矩形约 2.25%。**这个比例不是道路覆盖率或建图成功率**：矩形包住了整条环形路径，中间大量区域本来就未被观测。

![480 秒原生全局高度图；有色表示保存了高度证据，空白不是可通行区域](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/maps/lite3_480s_frozen/native_global_elevation.png)

颜色表示地图 Z 高度，不表示安全程度。高度随路径变化也不能单凭这张图分辨真实地形起伏与位姿误差。

### 4.2 每层数字具体代表什么

| 层 | 数值物理意义 | 容易犯的误读 |
|---|---|---|
| `elevation` | 该水平格的地图 Z，米；未知为 NaN | 不是距机器人脚底的高度，也不是可通行概率 |
| `is_valid` | 该格有没有有效高度，0/1 | 所有格都存着一个有限的 0 或 1，不代表所有格都有效 |
| `slope_rad` | 局部表面倾角，弧度；越大越陡 | 未知坡度不等于零坡度 |
| `neighbor_height_difference` | 与有效四邻格之间最大的绝对高度差，米 | 不是整条路线最大台阶，也不是精度误差 |

坡度需要邻居，是因为一个高度数字本身没有“倾斜”这一信息。当前程序看一个十字邻域：

```text
                 h(x,y+r)
                     |
 h(x-r,y) -------- h(x,y) -------- h(x+r,y)
                     |
                 h(x,y-r)
```

左右两格的高差除以它们相距的 `2r`，得到 X 方向每前进一米升高多少；Y 方向同理。两个方向合成后才得到坡度：

\[
g_x=\frac{h(x+r,y)-h(x-r,y)}{2r},\quad
g_y=\frac{h(x,y+r)-h(x,y-r)}{2r},\quad
\theta=\arctan\sqrt{g_x^2+g_y^2}.
\]

这里 `r=0.1 m`，`h` 是高度，`θ` 是倾角。当前实现要求中心与四个邻居都有高度，因此 37,379 个有效高度格只产生 4,272 个有效坡度格。**不能把其余坡度空白当成平路。**

源码入口：[terrain_layers.py，第 17 行起](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/terrain_layers.py:17)。

### 4.3 还有一个 5 cm 对照版本，不要混用

`simplified_terrain.npz` 用同一组 RTAB 地面点直接取每格中位高度，只要有一个点就记录高度。因此它保留得更密，但不意味着更可信。

| 比较 | 原生 `native_global*` | 对照 `simplified_terrain` |
|---|---|---|
| 分辨率 | 10 cm | 5 cm |
| 高度形成方法 | 过滤后最低有效点簇均值 | 每格现有点的中位数 |
| 数组恢复后形状 | 1258×1319 | 2551×2699 |
| 有效高度格 | 37,379 | 496,515 |
| 附加统计 | 有效性、坡度、邻格高度差 | 另有点数、格内高度方差 |

对照文件中的 `height_spread` 是格内点高度的方差，单位 m²；不是 Kalman 位姿协方差。一格只有一个点时这个值可以是零，不能据此认为估计没有误差。

> 工程注记：两个数组的存储方向不同。原生 NPZ 是一维消息数组，需结合 summary 按列优先恢复；行索引增加指向 −X，列索引增加指向 −Y。对照 NPZ 已是二维，第一轴增加指向 +X，第二轴增加指向 +Y。直接 `reshape` 或把图片行列当世界 XY，可能转置或镜像地图。对应源码：[export_map.py，第 61 行起](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/export_map.py:61)。

### 4.4 后续原生补洞尝试

2026-11-06 后续已实际尝试原生 `Inpainting`：直接读取本节480秒原生全局高度，不复制地图，64格孔洞面积上限新增6,536个预测高度格，原测量不变。它是独立派生层，不是已经生成可通行图。对比图和开放缝隙限制见[补洞实验报告](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/terrain_inpainting/REPORT.md)。

### 4.5 已有局部 traversability，但它不是全局导航成品

最后的局部快照是 `odom` 中 **16×16 m、320×320 格、每格 5 cm** 的滚动窗口，含 `elevation / variance / is_valid / traversability / time` 和六个语义层。

其中有 48,005 个有效高度格，六类语义各在 14,392 个格上有值。`traversability` 的确已经存在，它是上游地形模型的局部评分；不应因为字段名是“通行性”，就把它当成已经核验了机器人宽度、头顶净空、全部障碍与动力学约束的安全地图。

它只保存最后一个窗口，没有覆盖完整 480 秒路径；又位于 `odom` 而不是回环后的 `map`，不能原样贴到全局高度图上。

> 工程注记：当前局部数组按 odom 轴平移维护，但发布消息的 `info.pose.orientation` 带有机器人姿态；该四元数不表示数组已随机器人旋转。接标准格图消费者前需单独核对这一接口，避免再旋转一次。本轮只记录问题，没有修改运行代码。局部 `variance` 也没有传播完整 LIO 位姿不确定性。

## 5. 语义点云：知道“像什么”，还不知道“这是哪个地方”

`semantic_surfaces.npz` 的主数组是 **4,030,583×9 的 float32**。每一行是一条相机深度表面观测，不是一个物体：

```text
列：  0  1  2 |  3      4         5          6          7       8
      X  Y  Z | road  sidewalk  building  vegetation  terrain  other
单位：   米    |                  无量纲类别概率
```

例如，一个点的 `road=0.8` 只表示模型倾向于认为这个像素属于道路。它没有说“这里是东门前的那条路”，也没有说“目前一定可走”。道路上仍可能停着车，植被也可能遮住坑洞。

逐关键帧 NPZ 还保存：

- 相机光学坐标中的 XYZ：X 向右、Y 向下、Z 向前，单位米。
- `base_from_camera`：相机坐标到机身坐标的 4×4 变换。
- `stamp_ns`：该记录使用的源时间，整数纳秒。
- 六类名称。

冻结时，程序先把相机点变到机身，再使用最终关键帧位姿变到地图：

\[
T_{map\leftarrow camera,i}
=T_{map\leftarrow base,i}\,T_{base\leftarrow camera,i}.
\]

这里相机到机身的变换读取每个节点 NPZ 内保存的那份记录。因此即使回环调整了历史节点位置，局部语义观测也能重新摆放。当前 476 份局部记录中，只有最终图的 466 份参与拼接，得到上述 403 万点。**拼接会保留不同帧对同一表面的重复观测，不是物体实例融合。**

当前没有物体实例 ID、物体名称、包围盒、地点描述或全局逐格语义融合。网页还对语义点做了显示采样，不能把网页显示点数当成存储点数。

源码入口：[semantic_mapping.py](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/semantic_mapping.py:129)、[freeze_map.py，第 27–36 行](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/scripts/freeze_map.py:27)。

> 工程注记：本批相机外参仍是明确标记的 test-only 候选，没有完成物理验收。当前几何和语义可以用于离线分析，不应直接当成户外测量精度或安全通行的证明。

## 6. 人工标注现在哪里，未来应该怎样使用

### 6.1 当前真实内容

300 秒与 480 秒 `annotations.yaml` 的 `annotations` 都是空列表。192 秒图只有 `interface_test_point`、`interface_test_region` 两个接口示例，不是已经完成的场地标注。

已有接口可以保存以下结构；下面只是格式示意，不是现有地点：

```yaml
frame: map
units: m
map_version: <冻结地图版本>
annotations:
  - name: <人工名称>
    type: point  # 或 polygon
    vertices: [[x_m, y_m, z_m]]
    map_version: <冻结地图版本>
```

`point` 表示一个点，`polygon` 的多个顶点描述一个区域。现在用 `name` 作为记录键，没有另一个稳定 ID，也没有绑定关键帧。

这里最需要注意的是：**这些顶点是固定的 `map` 坐标，后续回环不会带着它们自动移动。** 冻结程序只更新版本字符串，不重算标注几何。因此最简单可靠的流程是先冻结、再在最终图上标注；若以后重优化地图，需要明确迁移或复核标注。

还有一个不同功能是给 RTAB 节点设置文字标签：`SetLabel(node_id,node_label)`。它给历史机器人位置命名，不等于给任意画出的区域建立了关键帧绑定。不能因为两者名称相同就认为它们会一起变形。

源码入口：[annotations.py，第 40 行起](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/annotations.py:40)、[freeze_map.py，第 19 行起](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/scripts/freeze_map.py:19)。

### 6.2 “标注对象在哪里”和“机器人应走到哪里”要分开

如果把一栋楼圈成区域，让机器人前往区域中心，目标点可能落在墙内。导航还需要一个**可接近位置**：例如门外地面上的点，以及机器人到达后应朝向哪边。

```text
      建筑区域（供搜索与解释）
     ┌──────────────────┐
     │       建筑中心 ×  │  × 不应默认作为机器人目标
     └─────── 门 ────────┘
              ↑ 朝向门
              ● 到达位置 —— 接入可走路网
```

这正是现有导航 `places.json` 已有的区分，不需要重新发明另一套地点格式。

## 7. 现有 navigation_agent 实际已经提供了什么

算力板已有另一组正在开发的导航代码。本次核对的是 2026-11-06 源码与保存配置快照，**不是对它正在运行的参数或真实运动效果的验收**。

### 7.1 它期待的地图包与 RTAB 冻结包不同

| 导航包文件 | 内容与用途 |
|---|---|
| `map_meta.yaml` | 地图版本与包元数据 |
| `nav_grid.yaml` + `nav_grid.pgm` | 二维导航栅格及其分辨率、原点等说明 |
| `route_graph.geojson` | 路网节点与有向连接，供道路级寻路 |
| `places.json` | 可搜索地点及可接近位置 |

真实的 192/300/480 冻结目录均没有这五类文件。当前配置的 `map_root` 指向 `navigation_agent/maps/sample`，其 `current` 指向 `sample-v2`：

| 保存的样例包 | 路网节点 | 有向边 | 地点 |
|---|---:|---:|---:|
| sample-v1 | 11 | 22 | 4 |
| sample-v2 | 12 | 24 | 5 |

这些“东门、西门、图书馆、食堂、看台”来自手工构造的 Nav2 depot 仿真样例，**不是本次实测场地识别出来的地点**。

### 7.2 地点搜索已经有接口，但不是视觉搜索

`places.json` 的关键字段是：

| 字段 | 含义 |
|---|---|
| `place_id` | 稳定地点标识 |
| `name`、`aliases` | 正式名称和人可能使用的别名 |
| `category`、`description` | 类别与文字说明 |
| `area_polygon` | 地点区域，map 中的二维米坐标 |
| `approach_node_id` | 接入哪个**导航路网节点**，不是 RTAB 关键帧 ID |
| `approach_pose` | map 中的 `x,y,yaw`；位置米、朝向弧度 |

`/place_registry/find_place` 已实现名称/别名匹配与字符串模糊匹配。当前它**不会搜索图像、点云、语义概率或文字描述的向量相似度**。在完整且校验通过的导航包中补齐规范名称、别名和到达点后，agent 就可以先利用这个轻量接口完成“找东门→取得到达点”，无需把 403 万点塞进语言模型。只填写地点列表还不够：加载器也要求路网接入节点存在、到达点位于可通行格等条件成立。

规划源码中已有 `/nav_executive/preview_route`、Nav2 道路级 `ComputeRoute`、首末段栅格规划与路径跟踪逻辑。但本次没有调用这些 API，也没有将实测地图接入运行。

> 工程注记：建图侧发布 `/localization/state`，类型为 `std_msgs/String`；导航侧订阅 `/localization/status` 的自定义消息。所查路径中未发现二者适配器。除文件转换外，定位状态的消息契约也要接通，不能只让两个模块名字看起来相近。

## 8. 下一步应该补哪一层，而不是推倒重来

以下是依据存储现状提出的工作顺序，**尚未实施**。

### 第一步：从最终图生成可审阅的通行证据层

以冻结的 480 秒 `map` 为唯一坐标基准，从数据库重摆地面与障碍，保留“已观测”和“未知”的区别。结合高度、坡度、台阶/起伏、障碍及空闲证据，生成导航栅格候选。

为什么不能只给高度图设一个坡度阈值？因为平坦地面上可以有桌子、矮横梁或墙；机器人也不是一个无厚度的点。路径附近要留出机身和运动时腿部所需空间。需要把可接受坡度、台阶、身体包络与安全余量作为明确输入，不能直接照搬 RTAB 地面分割阈值。

第一版应先画出**已知地面、障碍、未知、候选通道**，让人检查薄弱区域；不要用无条件补洞把未知变成安全。

### 第二步：建立真正的路网，连接可走通道

可以用历史行走轨迹提出道路中心线候选，再利用周围几何审核连接与宽度。回环边只能辅助判断地点关系，不能直接变成可走捷径。

输出应复用现有 `route_graph.geojson`。它已能描述节点、方向和道路元数据，如长度、最大坡度、最小宽度。双向道路可以有两条有向边；这些路网边和“顺/逆方向都录到照片”是两件不同的事。

### 第三步：把人工标注转换为可搜索、可到达的地点

保留地点区域与名字，补上稳定 `place_id`、别名、入口/到达姿态和路网接入点，输出 `places.json`。所有文件绑定同一个地图版本。地图重新优化或换版时，地点坐标也必须一并处理。

### 第四步：再讨论“最佳路径”与运行验收

“最佳”需要先定义目标：最短距离、最少台阶、远离障碍、避开草地，可能给出不同答案。几何上连通以后，再选择代价与约束；不能用寻路算法替代对地图是否可靠的判断。

最后还需要真实定位状态接入、未知区策略和实时局部障碍处理。旧地图能规划出路径，不等于现场现在没有新障碍。

**双向采集是合理的下一轮数据策略。** 它能为相反朝向提供更多共同可见的图像，但要让两方向观测在同一个全局图中对齐并保留下来；仅完成“两趟路”并不自动保证定位成功，也不自动生成可通行地图。其收益可以在后续离线定位任务里单独检查，不必与本轮结构盘点混在一起。

## 9. 本次证据与源码入口

- [存储盘点 JSON](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/map_storage_inventory.json)：数据库字段、实际矩阵大小、点数、格图、源配置与 SHA256。
- [标注与导航衔接 JSON](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/annotation_navigation_inventory.json)：实际标注、样例包、导航格式、服务、远端源码路径和行号。导航代码正在另行开发，结论限于本次快照。
- [已有分层查看说明](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/visualization.md)：网页、RViz 与数据库查看入口。
- [RTAB 原理说明](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/system_principles.md)：视觉检索、几何验证、回环、优化与保存机制。

本次本地与算力板核对的 8 个建图/导出源码和配置文件 SHA256 一致。冻结 480 秒数据库 SHA256 为 `a72e4101123009b523b04b5e2670592ee51252124c40aff0df084cfcec69dae9`，优化位姿文件 SHA256 为 `9efba8904b781976b8648024777e28b2ff8695b09b71ddbed06b7b0a6081d2a9`。本次没有改动这些地图产物。
