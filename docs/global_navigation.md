# 全局导航栅格与保存图定位

## 当前入口

| 路径 | 生效配置 |
|---|---|
| 离线生成模板 | 普通视觉 1 Hz，保存已接受的中间观测；depth stride 1，局部 0.05 m、全局 0.30 m，地面角 45°，融合 Hit=.500001 / Miss=.49 / OccupancyThr=.43（8支持构造），不做高度裁剪。 |
| 网页新建地图 | 原生在线 wrapper，depth stride 2，其余使用参考图参数，默认参考 C；在线和封图均使用 0.30 m 原生格。最新现场会话未封版，见[诊断](../tests/output/online_grid_latest/REPORT.md)。 |
| 已有图 | B 仍供旧 8769（3807节点，16支持）；C 供户外现场入口（2989节点，8支持）。定位读各包自己的配置和 DB，参见[地图包](map_package.md)。 |

本页主要解释离线生成算子和 RTAB 参数。B 历史对比在[障碍与密度报告](../tests/output/navigation_obstacles/REPORT.md)，C 的同图8支持对照在[地图报告](../maps/lite3_480s_stride4/REPORT.md)。0.30 m Free 是静态观测融合结果；机器人足迹、动态障碍与运动许可由下游另行处理。

## 1. 交付文件在哪里

板端根目录：`/home/zhaolab/outdoor_navigation`。

| 文件 | 用途 |
|---|---|
| `maps/lite3_480s_b/nav_grid.pgm` | 三态地图图像：白色为融合后的Free，黑色为融合后的Occupied，灰色为Unknown |
| 同目录 `nav_grid.yaml` | Nav2地图服务器直接读取的分辨率、原点和图像路径 |
| 同目录 `map_meta.yaml` | 导航图、定位数据库、固定优化图、外参和配置的输入路径与来源清单；路径相对于清单目录，指纹仅作记录、不再作为启动拒绝条件 |
| 同目录 `nav_grid_preview.png` | 人工查看用，橙线是历史优化轨迹，不是规划路线 |
| 同目录 `native_nav_metrics.json`、`node_nav.csv` | 原生参数、三态数量、时间/内存与逐节点生成记录 |
| 同目录 `graph_binding.json` | 固定优化位姿写入派生数据库缓存的记录及前后文件指纹 |
| 同目录 `adoption_audit.json` | 此前B由dense45升级绑定地图的来源、保护项、Admin字段与表行数前后记录 |
| 同目录 `installed_entry_audit.json`、`application_build.log` | 安装文件与源码一致性、默认B入口、消息包依赖和成功构建记录；不是定位成功记录 |

它是用于地图发布的最小包，不是既有 `navigation_agent` 地点/路网管理器的完整包；本轮没有伪造 `route_graph.geojson` 或 `places.json`。

## 2. 未来默认如何生成（与已保存B区分）

已保存B的历史输入是已完成B实验的同一份 `maps/lite3_480s_b/localization/rtabmap.db` 和同目录 `optimized_poses.txt`，不重放录像，不复制数据库。3,807个节点均保留RGB-D和LiDAR，包括3,357个中间节点。两个默认建图launch现均选择 `application/config/rtabmap_b.yaml`：普通视觉仍1Hz，保存中间观测；离线深度stride为1，几何留到离线生成。旧 `rtabmap.yaml`文件未改，可显式覆盖用于历史复现，但不再是这两个入口的默认值。

```text
每个节点保存的 RGB-D + LiDAR
             ↓ 原生 RTAB LocalGridMaker，局部5cm、depth stride1、45°候选方向门
         每个真实节点：地面点 / 障碍点 / 空闲点
             ↓ 三类一起提交；同一份最终优化位姿
         原生 OccupancyGrid，按真实节点ID递增融合，最终0.3m
             ↓ 累计概率：Hit=.500001、Miss=.49、阈值=.43
             ↓ 在已核对的有限C数据集下等价于至少8个节点提供地面支持
             ↓
       Free / Occupied / Unknown
```

4个worker各自使用只读数据库连接和局部地面生成器。每个节点生成后，以原始节点ID把`ground/obstacle/empty`三类观测一起放入原生缓存；全局图按真实ID递增顺序融合，因此worker完成快慢不改变证据顺序。仍使用原生累计概率更新，但当前三个融合参数是为8次节点支持构造的项目策略，不是原生默认概率模型；不把全部障碍人为排在全部地面之后，也不创建临时组装ID。

未增加观测的地方保持未知。没有射线空闲推断、轨迹强制清障、插值补洞、车辆剥离或机器人足迹膨胀。当前`MaxObstacleHeight=0`关闭高度上限，所以高于机器人身体的枝叶/立面仍可能贡献障碍证据；本轮没有采用1m裁剪。未来默认Free主要表示至少8个不同源节点提供了地面支持；极小的障碍正权重使它不再是“只要出现过障碍就覆盖地面”。这不能保证当前没有人或车辆占用，它仍不表示已经验收机器人的坡度、台阶、净空和动态腿部包络。

这里的0.3m是**占据导航格**，不是把B的高程颜色转换成黑白。原B高程bag仍保留不动。

**不要与16m局部高程窗口混淆。** `elevation_mapping_cupy`独立生成16m×16m、5cm格的滚动`/terrain/local`，坐标为odom，直接接收`/lio/cloud_deskewed`和`/camera/depth/points`，与RTAB并行；它不是从全局图裁出的局部窗口。当前0.3m全局导航图并不消费该话题，而是按上图读取RTAB保存观测和优化位姿。局部配置中的`enable_visibility_cleanup=true`不会自动清理全局导航图里的旧障碍。RTAB自身“每节点局部栅格”也不等于这个16m滚动高程模块。

以后需要从保存观测重新生成时，必须先准备目标包的定位DB和固定图，再显式选择 `MAP_DIRECTORY`。脚本省略该变量时仍默认指向B，运行会覆盖目标配置快照并重建该目标地图；不要把更新模板理解为允许覆盖B。**本轮没有执行导出命令。**

```bash
cd /home/zhaolab/outdoor_navigation
MAP_DIRECTORY=/home/zhaolab/outdoor_navigation/maps/your_target bash application/scripts/export_global_navigation.sh
```

原生实现位于 `application/native_nav/`，生成参数在 `application/config/nav_grid.yaml`。PGM写入翻转Y，使标准地图服务器加载后的XY和原生图一致；YAML保留原生浮点分辨率和原点。

## 3. 定位为什么能与这张图对齐

离线最终优化图与数据库原先保存的优化缓存不一定相同。只让二者都叫 `map` 不能解决这个问题。

生成结束后，原生 `bind_nav_graph` 把同一份固定优化位姿写入**本次派生数据库**的优化缓存，同时清除“上次定位位置”。只更新Admin的`opt_ids`、`opt_poses`、`opt_last_localization`及`time_enter`，不更改Node、Link、Data或Word，不触碰原始采集或旧冻结地图。元信息记录绑定后的数据库指纹。本次缓存中的3,807个位姿内容和NULL最后定位前后相同，实际仅绑定时间改变；Node/Data/Link/Word行数分别保持3,807/3,807/7,654/198,397。写入范围由原生SQL限定，行数核对不是逐表内容哈希。

定位时只读加载该数据库，使用所有有效节点，不继承上次定位位置、不移动历史图根。入口直接使用清单给出的数据库、配置、外参与导航图路径，不再额外读取大文件计算指纹并拒绝启动。以后若重新生成共享数据库或优化图，地图仍需在同一份优化图下生成；这个坐标关系由输入准备负责，不再由启动校验门控。

## 4. 坐标链与定位状态

FAST 始终发布 odom→base_link。独立保存图定位由 RTAB 发布 map→odom；网页保存图会话关闭 RTAB 的这条 TF，由适配器发布同一对齐关系。对齐计算使用同一源时刻的两个位姿：

```text
map←odom = (map←base_link)_anchor × inverse((odom←base_link)_anchor)
map←base_link(t) = (map←odom)_anchor × (odom←base_link)(t)
```

因此在两次接受的视觉匹配之间，新的 LIO 仍能提供地图坐标位姿；一张图像未匹配不会抹掉对齐。网页也允许人工指定 XY 与偏航，保留高度和倾斜；人工指定与视觉接受分别标识。ROS 话题及状态字段见[接口](../api.md)。旧仅事件式状态的现场证据见[定位审计](../tests/output/field_localization_latest/REPORT.md)，与当前每 0.2 s 发布对齐可用性的状态分开读。

## 5. 独立保存图入口

`application/scripts/run_saved_map_localization.sh` 读取指定的 map_meta 并启动 FAST、RTAB、地图服务器和定位接口；不启动传感器、控制器或底盘。外部提供五路传感器输入；若已有 FAST，则选择 `LIO=false` 避免重复发布。回放时明确使用仿真时钟。RTAB 首个原生视觉回环后，适配器异步设置空间近邻并调用原生 update_parameters 应用。

配置使用 TF 里程计方差 `odom_tf_linear_variance` / `odom_tf_angular_variance`，当前均为 0.001；独立 RGB/深度同步仍是 0.04 秒。已有地图沿用包内外参与来源，独立物理标定证据见[初版报告](../IMPLEMENTATION_REPORT.md)。

## 6. 参数来源审查：如何读下面的表

此前由三个agent分别审查局部分割、全局融合、视觉/定位接口，本页当前列为未来生成模板的dense45/8支持；已保存B的metrics仍是历史16支持。比较基线是**实际使用的RTAB-Map 0.23.13**，不是最新版文档中的任意默认值，也不是某个轮式机器人示例的调参结果。

审查范围分两层：第7–9节覆盖27个`Grid/*`、12个`GridGlobal/*`参数，当前值来自生成模板；已保存B的原生metrics保留其历史16支持值，不作为新模板的执行证据；第10节列出B配置显式设置的视觉、观测保存、同步和定位参数。不枚举RTAB所有未改动的特征描述子/GUI参数，也不把FAST、CuPy、规划器参数混入这张地图的阈值表。

**“原生参数”不等于“原生默认值”，更不等于“经过本机器人验证的数值”。** 表中的来源分为：

- **默认同值**：与安装版本默认一致；可能通过数据库继承，也可能在YAML中显式写了一遍。
- **项目改值**：当前值偏离原生默认；能确认是项目配置选择，但没有证据就不声称它来自某个官方案例或经过场地调优。
- **项目策略**：我们在适配器中自行决定的顺序、门控或线程数，RTAB没有对应默认值。
- **本路径不使用**：虽然参数被记录在字典中，但当前调用链没有读取它，或它所属功能已关闭。

没有找到“当前整套配置原样沿用某个官方示例”的项目来源记录。因此不把“官方某处也出现过这个数字”当成“我们从该案例采用”的证明。

### 6.1 当前值从哪里来

离线导出器的覆盖顺序是：

```text
RTAB安装版默认值
    ↓ 覆盖
shared/rtabmap.db中保存的参数
    ↓ 覆盖
nav_grid.yaml: local_grid → LocalGridMaker
    ↓ 复制后再覆盖
nav_grid.yaml: global_grid → OccupancyGrid
```

因此，离线配置未显式覆盖的键仍会继承数据库；当前`RangeMax=20`已显式固定。数据库原有的`MaxGroundAngle=35`由`local_grid`中的45覆盖，深度stride也显式覆盖为1。默认`rtabmap_b.yaml`不会因此改写已有数据库参数或旧试验PGM。已保存B的`native_nav_metrics.json`保留已完成45组的历史实测记录，局部为45°/stride1/height0，全局为`.500001/.49/.35`。metrics的local字典也可能带有未使用的`GridGlobal`默认值；全局实际执行值应读global字典，不把局部生成器未消费的键当成最终融合参数。

### 6.2 用户确认并已写入代码/配置的调整

| 参数或流程 | 原生默认/通常方式 | 首版 | 当前实现 | 需要讲清的含义 |
|---|---:|---:|---:|---|
| `Grid/MaxGroundAngle` | 45° | 35°，后曾采用10° | **45°，已采纳** | 与安装默认同值；放宽相对于10°的方向候选，但后续参考簇选择仍会改变最终标签，不是机器人爬坡能力。 |
| `Grid/DepthDecimation` | 4 | 4 | **1，已采纳** | 不再按图像步长抽样；无效深度、距离裁剪和5cm体素仍会减少最终点数。 |
| `Grid/MaxObstacleHeight` | 0，关闭上限 | 0 | **保持0，不采用1m** | 当前不做该高度裁剪。若以后启用，它相对调平后的IMU原点量高，不是对每格地面高度再加一个净空值。 |
| `GridGlobal/ProbHit / ProbMiss / OccupancyThr` | .7 / .4 / .5 | 首版Thr=0；历史B恢复默认 | **.500001 / .49 / .43** | 继续用原生概率更新，但当前参数有意实现已核对有限C数据集下的8次地面支持门；不是校准后的占据概率。 |
| 观测组装 | 同一真实节点的三类观测一起提交 | 地面/障碍拆成两批临时ID | **真实节点ID，ground/obstacle/empty一起提交** | 与概率阈值同时修正，保留每次真实观测的证据关系；不改DB源节点。 |

基线证据：[安装版本参数头文件](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-Parameters.h:909)、[官方0.23.13参数定义](https://github.com/introlab/rtabmap/blob/0.23.13-jazzy/corelib/include/rtabmap/core/Parameters.h#L909)。当前实现：[离线配置](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/config/nav_grid.yaml:3)、[参数覆盖与组装](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/native_nav/export_nav_grid.cpp:32)。[已保存B输出参数与计数](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/maps/lite3_480s_b/native_nav_metrics.json:1)来自成功的dense45导出，此前B采用时未重新计算。

## 7. 局部点云 → 地面/障碍：全部27个Grid参数

先把每次观测分别处理，得到“这一时刻哪里像地面，哪里像障碍”。这里的局部5cm用于点云处理，最终全局30cm用于导航地图；两者不是同一个阶段。以下默认值来自安装版`Parameters.h`第909–946行。

### 7.1 输入、抽样与距离

| 参数（均以`Grid/`开头） | 当前值 | 原生默认 | 来源/当前作用 | 大致含义 |
|---|---|---|---|---|
| `Sensor` | **2** | 1 | **项目改值**，旧配置已设置 | 0只用扫描，1只用深度，2同时用LiDAR和深度；两路分别分类再合并结果，并非先融合后统一分类。 |
| `DepthDecimation` | **1** | 4 | **项目改值，取消图像步长抽样** | 原生逐像素尝试恢复有效深度点；无效深度、范围裁剪和5cm体素仍会减点，并非原始像素全部保留到全局图。 |
| `ScanDecimation` | 1 | 1 | 默认同值 | LiDAR点序列不在这一步抽稀；之后仍会有体素下采样。 |
| `RangeMin` | 0m | 0m | 默认同值，未启用最小距离裁剪 | 排除过近观测；不是地面高度下限。 |
| `RangeMax` | **20m** | 5m | **项目改值**，旧配置已设置 | 点云生成/筛选的最大距离；不是传感器已达到20m可靠深度的声明。 |
| `DepthRoiRatios` | `0 0 0 0` | 相同 | 默认同值 | 深度图左、右、上、下裁剪比例；目前四边均不裁。 |
| `CellSize`（局部） | 0.05m | 0.05m | 默认同值，显式设置 | 局部体素及格图尺度。不是最终导航格大小。 |
| `PreVoxelFiltering` | true | true | 默认同值 | 分割前按局部5cm体素减少重复点；因此stride=1也不意味着全部深度像素进入最终地图。 |
| `3D` | true | 本安装true | 默认同值，显式设置 | 局部地面/障碍保留XYZ，再用完整优化位姿放入全局图；最终仍可以输出2D。安装版`Version.h`定义了OctoMap支持；无此支持的构建默认false。 |

### 7.2 地面判别与高度

| 参数（`Grid/`） | 当前值 | 原生默认 | 来源/当前作用 | 大致含义 |
|---|---|---|---|---|
| `NormalsSegmentation` | true | true | 默认同值，显式设置 | 根据每点周围表面的朝向分地面与障碍；不是只按z高低切一刀。 |
| `NormalK` | 20个邻点 | 20 | 默认同值 | 用附近20个点估计局部平面的垂直方向，即“法向”；邻域太小易受噪声影响，太大易跨越边缘。 |
| `MaxGroundAngle` | **45°** | 45° | **默认同值，当前显式设置**，覆盖DB旧35° | 法向偏离竖直方向的允许角度，作为地面候选筛选；后面还有聚类，不是单靠这一项做最终分类，也不是机器人已验证的爬坡角。 |
| `ClusterRadius` | 0.1m | 0.1m | 默认同值 | 根据点间空间距离把邻近点连成簇；它不是“每簇最多半径10cm”，点串联后簇可以很长。 |
| `MinClusterSize` | 10点 | 10 | 默认同值 | 一个连通点簇至少要有多少点才保留；**不是每个0.3m格至少命中10点**。 |
| `FlatObstacleDetected` | true | true | 默认同值 | 平坦表面不自动都是地面；聚类及高度关系还会区分平坦障碍，例如台面。不是车辆/建筑语义识别。 |
| `MaxObstacleHeight` | 0m，关闭 | 0m，关闭 | 默认同值，本轮明确保持关闭 | 分割前的z上限；本轮不采用1m。以后若启用，超出点会被丢弃，不会因此把其投影格直接设为Free。 |
| `MinGroundHeight` | 0m，关闭 | 0m，关闭 | 默认同值 | 分割点云的z下限；可用于排除异常低点。0表示停用，不表示“禁止z<0”。 |
| `MaxGroundHeight` | 0m，关闭 | 0m，关闭 | 默认同值 | 非零时参与参考地面簇选择/合并，并删除低于该高度的剩余障碍候选；不是把所有低点直接刷成Free。关闭法向分割时还用于定义地面高度带。 |
| `MapFrameProjection` | false | false | 默认同值 | 当前高度以本次机器人原点为基准；点云仍按姿态roll/pitch调平，不等于完全不处理倾斜。 |
| `GroundIsObstacle` | false | false | 默认同值 | 不把已识别的地面再当障碍；true更适合飞行器等把地面视为碰撞面的用途。 |

**高度定义示例：当前裁剪关闭，不存在1m上界。** 为避免以后误把它当成离地净空，仍说明其坐标含义：当前`base_link`原点是机身IMU，不是足底。原生分割先把点云转到机器人基准，再用该节点姿态的roll/pitch调平；`MapFrameProjection=false`时不加全局`pose.z`。假设未来把上限设为非零高度H，它的位置是：

```text
相对IMU的调平z轴
        ↑
 z=H   ─────────────── 假设启用上限H时的裁剪平面（当前不存在）
        │  H
 z=0   ── IMU / base_link原点
        │  机器人机身离地高度（尚不能当已精确标定常数）
 地面   ─────────────────────
```

例如IMU在地面上方h米，假设H设为1m，则裁剪平面在平地上约为离地`h+1m`，不是离地1m；这只是高度定义示例，**不是当前设置**。在坡地上它也不是自动沿每格地形起伏的净空带。实现会在地面/障碍分类前裁整个输入点云，而不是只裁已经判好的障碍。当前H参数为0表示整个上限功能关闭，不表示在IMU高度截断点云。

### 7.3 噪声、机身自过滤与空闲空间

| 参数（`Grid/`） | 当前值 | 原生默认 | 来源/当前作用 | 大致含义 |
|---|---|---|---|---|
| `NoiseFilteringRadius` | 0m | 0m | 默认同值，功能关闭 | 分割后的半径邻域去噪；0关闭，当前没有启用这层额外去噪。 |
| `NoiseFilteringMinNeighbors` | 5 | 5 | 默认同值，**因半径0而不生效** | 启用半径去噪后，一个点附近至少需要多少邻点才保留。 |
| `FootprintLength` | 0m | 0m | 默认同值，显式关闭 | 与下面两项共同定义机身附近的自过滤盒，避免把自身当环境。 |
| `FootprintWidth` | 0m | 0m | 默认同值，显式关闭 | 自过滤盒宽度；不是规划器的机器人碰撞宽度。 |
| `FootprintHeight` | 0m | 0m | 默认同值，显式关闭 | 自过滤盒高度；不是障碍上限，也不是通行净空。 |
| `RayTracing` | false | false | 默认同值，显式设置 | 不把传感器到障碍之间的射线路径推为空闲；本轮Free主要来自地面命中。 |
| `Scan2dUnknownSpaceFilled` | false | false | 默认同值；**本路径不用2D扫描分支** | 为2D激光扫描的未命中范围补空闲；不能用它修补当前3D地面图空洞。 |

> 工程注记：这些全是几何筛选，不包含机器人实际跨台阶能力、腿部包络、语义车辆剥离或地面补洞。`Grid/Footprint*`的自点过滤、`GridGlobal/FootprintRadius`的轨迹清障、下游代价地图的障碍膨胀是三个不同操作。

### 7.4 当前分类链还有一个重要前提

原生实现先筛出法向夹角满足条件的点，再按0.1m邻接距离、至少10点聚类。当前`MaxGroundHeight=0`时，以**点数最多的平坦候选簇**为基础地面；其他簇的质心不高于这一地面簇的最高z时，才合入地面。剩余点还会再次聚类，合格簇才输出为障碍。因此它并不是“夹角小于45°的每一个点最终都是地面”，也不能保证最大的平坦簇必然是真正道路。

还有一个名称不在Grid组内、但被局部生成器读取的参数：`Icp/PointToPlaneGroundNormalsUp=0.0`，与原生默认相同，控制向下地面法线的额外翻转，当前关闭。它在这里是法线处理选项，并不意味着局部分类又运行了一次ICP。

依据：[官方局部分割坐标与裁剪](https://github.com/introlab/rtabmap/blob/0.23.13-jazzy/corelib/include/rtabmap/core/impl/LocalMapMaker.hpp)、[官方法向筛选与聚类实现](https://github.com/introlab/rtabmap/blob/0.23.13-jazzy/corelib/include/rtabmap/core/impl/util3d_mapping.hpp)、[复用法线参数的读取位置](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-source/LocalGridMaker.cpp:111)。此前审查已核对安装头文件、DB保存的27个Grid值与首版产物；当前45°由离线配置显式覆盖，不要求改写DB中的旧35°。

## 8. 全局融合：全部12个GridGlobal参数

局部分类回答“这次看到了什么”，全局融合回答“多次观测互相矛盾时，这个格最后如何表达”。当前保留原生概率更新机制，但12个`GridGlobal/*`中有3项偏离安装默认：`ProbHit`、`ProbMiss`和`OccupancyThr`。它们共同实现有限观测图的8次支持策略；最终0.3m尺度通过复用的`Grid/CellSize`单独设置。

| 参数 | 当前值 | 原生默认 | 来源/本次实际作用 | 大致含义 |
|---|---:|---:|---|---|
| `Grid/CellSize`（全局，复用同一键） | **0.3m** | 0.05m | **用户选定B尺度** | 一个XY格覆盖30cm×30cm；全局改大并没有把局部分割也改成30cm。 |
| `GridGlobal/OccupancyThr` | **0.43** | 0.5 | **项目改值，8支持策略的一部分** | 与下面两项共同决定支持次数门，不是单独把所有格子降低障碍标准；无观测仍Unknown。 |
| `GridGlobal/ProbHit` | **0.500001** | 0.7 | **项目改值** | 一次障碍命中只增加极小正证据；保留纯障碍格为Occupied，但不让它压过8个节点的地面支持。不是识别准确率。 |
| `GridGlobal/ProbMiss` | **0.49** | 0.4 | **项目改值** | 每个节点的地面/空闲支持贡献一次负证据；与0.43阈值一起把7与8次支持分开，不是49%的点必须是地面。 |
| `GridGlobal/ProbClampingMin` | 0.1192 | 0.1192 | 默认同值，参与当前累计 | 累计概率下界，避免太多旧空闲证据让新障碍永远无法改变判断。 |
| `GridGlobal/ProbClampingMax` | 0.971 | 0.971 | 默认同值，参与当前累计 | 累计概率上界，避免太多旧障碍证据让后来的空闲观测永远无法清除它。 |
| `GridGlobal/FootprintRadius` | 0m | 0m | 默认同值，显式关闭 | 节点周围强制清障；原生实现按XY各±Radius遍历方形格区，虽名称为Radius但不是圆距离判定。**不是障碍膨胀**。 |
| `GridGlobal/Eroded` | false | false | 默认同值，显式关闭 | 不做原生障碍侵蚀后处理。 |
| `GridGlobal/MinSize` | 0m | 0m | 默认同值 | 不强制地图至少多大，范围随实际输入产生。 |
| `GridGlobal/UpdateError` | 0.01m | 0.01m | 默认同值；本次初次装配不构成分类阈值 | 图优化使已装配节点移动超过此量时触发重建；不是障碍高度或定位验收误差。 |
| `GridGlobal/MaxNodes` | 0 | 0 | 默认同值；**本导出器不读取** | 普通ROS封装用于限制参与装配的节点；0不限。本次传入全部3807个真实节点，不拆成临时节点。 |
| `GridGlobal/AltitudeDelta` | 0m | 0m | 默认同值；**本导出器不读取** | 普通ROS封装按节点与当前位置的高度差选楼层；0停用。不是裁掉高于机器人1m的点。 |
| `GridGlobal/FloodFillDepth` | 0 | 0 | 默认同值；**本次2D路径不读取** | 属于OctoMap的空闲区域过滤，不是当前导航图的小洞高程修补。 |

默认依据：[安装版参数定义](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-Parameters.h:947)。作用位置：[官方GlobalMap](https://github.com/introlab/rtabmap/blob/faf0ac54d2f546a51d393244973bce9363307d83/corelib/src/GlobalMap.cpp#L34)、[官方OccupancyGrid](https://github.com/introlab/rtabmap/blob/0.23.13-jazzy/corelib/src/global_map/OccupancyGrid.cpp#L35)、[ROS节点筛选封装](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-source/CoreWrapper.cpp:2650)。

### 8.1 “概率融合”不是按点数少数服从多数

同一帧落在同一格的100个障碍点，并不会自动得到100倍权重。原生实现记录格子所属的节点ID：同一节点内重复的同类命中通常只更新一次；同格既有地面又有障碍时，可以先增加一次空闲证据，再增加一次障碍证据。按递增ID装配时，不同节点继续累积；较旧ID晚到、格子已属于更新ID时则跳过更新。

程序把概率换成便于相加的证据分数`L=ln(p/(1-p))`：障碍证据为正、地面证据为负，每次相加后限制在上下界内。默认`ProbHit=0.7`比`ProbMiss=0.4`的一次负向证据更强，所以这也不是简单的“一票对一票”。默认阈值0.5对应`L=0`；无有效证据/累计值为0仍有Unknown分支。

当前不是上述默认权重。`ProbMiss=.49`的一次支持贡献约−0.040005，`ProbHit=.500001`的一次障碍仅贡献约+0.000004，分类门`.43`对应约−0.281851。原生浮点下7次地面支持约p=0.430444687，仍为Occupied；8次支持再加C图最多2,989次障碍命中约p=0.423620667，为Free。没有观测的格仍是Unknown，只有障碍命中的格仍是Occupied。

这里的“8次”是**8个不同源节点**，不是8个点、8个簇或连续时间。同一节点在同格既有ground又有obstacle时，仍贡献地面支持；障碍不会撤销这一票。这是已核对有限数据集、空图起算、真实ID递增、empty=0且没有额外清障下的等价集合，不是永久整数计数器；原生上下限截断和新增障碍证据仍会改变概率，不能直接推广为无限在线更新保证。地面误分类、多层表面和姿态误差仍可能让Free包含不宜通行的位置。已保存B仍使用历史`.35`/16支持，未由本轮模板修改重算。

### 8.2 当前按真实观测逐节点融合

每个源节点保留自己的ID、优化位姿和完整三类观测，一起交给原生缓存，再按ID递增融合：

```text
真实节点1：地面1 + 障碍1 + 空闲1
       ↓
真实节点2：地面2 + 障碍2 + 空闲2
       ↓
      … → 真实节点N
```

空闲层即使为空，也随同该节点传递，不再被适配器主动丢掉。当前射线推空闲仍关闭；“把empty交给原生融合”不等于本轮新增了射线观测。局部处理可以并行，但不根据worker完成顺序重新给节点编号，所以并行不会改变证据属于哪次观测。

依据：[当前按节点提交代码](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/native_nav/export_nav_grid.cpp:102)、[原生逐格更新](https://github.com/introlab/rtabmap/blob/0.23.13-jazzy/corelib/src/global_map/OccupancyGrid.cpp#L404)、[官方同一真实节点保存三类观测](https://github.com/introlab/rtabmap_ros/blob/0.23.13-jazzy/rtabmap_util/src/MapsManager.cpp#L563)。

> 历史问题：首版使用`OccupancyThr=0`，并将全部地面、全部障碍拆成两批临时ID；这会把障碍人为排成较新的观测，且绕过概率分类。由于证据每步会被上下界截断，只把0改成0.5仍不能消除顺序偏置。此前更新已同时撤掉这两项偏离原生方式的策略，旧实现不再作为当前流程。

## 9. YAML外面的项目策略与图片阈值

### 9.1 不在RTAB参数表里的选择

| 当前实现 | 来源 | 当前影响 |
|---|---|---|
| 每个真实节点的ground/obstacle/empty一起提交 | **此前恢复，当前保留的原生组织方式** | 同次观测的证据保留在同一节点，空闲层不再被适配器丢弃；不额外生成观测。 |
| 保留源节点ID，按真实ID递增组装 | **此前撤掉临时ID，当前沿用** | 概率更新按真实节点关系进行，不把全部障碍统一视为比全部地面更新。 |
| 固定最终优化图、离线一次性装配 | 项目离线工作方式 | 不运行实时滚动/选层/节点裁剪；同样的几何必须与定位加载的图绑定。 |
| 4个独立worker；OpenCV线程1；禁止嵌套OMP线程组 | **项目性能选择** | 并行生成每节点局部点云，不是分类阈值，也不是RTAB默认线程配置。 |
| XYZ变换后投影到XY | 原生二维OccupancyGrid行为 | 没有自动按机器人碰撞高度过滤垂直立柱上的点。 |
| 无补洞、无语义车辆剥离、无障碍膨胀 | 当前未实现/未调用 | 不能把输出Free视为已经完成通行安全认证。 |

### 9.2 PGM文件的阈值不是地面/障碍阈值

| 项目 | 当前值 | 来源及含义 |
|---|---|---|
| 像素：障碍/空闲/未知 | 0 / 254 / 205 | 与官方Nav2三态保存编码一致；写文件前已经完成分类。 |
| `mode` | trinary | 三态图片读取方式，不是RTAB融合方式。 |
| `negate` | 0 | 黑色代表障碍。 |
| `occupied_thresh` | 0.65 | 与官方三态输出YAML一致；用来把图片颜色读回Occupied。 |
| `free_thresh` | 0.196 | 与官方三态输出YAML一致；用来把图片颜色读回Free。 |
| `resolution` | 原生浮点值约0.3000000119m | 来自`getCellSize()`，名义值0.3m。 |
| `origin` | 原生`xMin,yMin,0` | 不额外移半格；PGM翻转行序以保持ROS的XY方向。 |

这里存在两级不同门槛：Nav2 map_saver把输入占据概率分成三色时，默认使用free=0.25/occupied=0.65；写出的三态YAML则固定free=0.196/occupied=0.65，让固定像素值正确读回。本导出器自行写三色文件，沿用了后一套官方编码规则。它们不是首版黑格过多的原因，黑格在写PGM之前已经产生；本轮也没有通过修改图片读取阈值来“刷白”地图。[Nav2 Jazzy官方编码实现](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_map_server/src/map_io.cpp#L490)、[map_saver默认阈值](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/map_server/configuring_map_saver/)。

> 工程注记：旧B高程图曾使用`grid_map_pcl`的每格最少点数、聚类及离群点阈值；当前导航图并没有读取那张高程图，也没有调用PCL高程提取器。这些旧阈值不参与当前PGM生成，不能混入上述RTAB占据阈值解释。

## 10. 附录：B配置中的观测保存、视觉与定位参数

这一节回答“除了画地图，我们还改过什么”。**离线地图导出及本次默认切换都不重新执行视觉匹配或ICP**，它们使用已经得到的固定图。本次切换没有改变B的观测保存、视觉处理或正式配准策略，只同步离线派生参数并让实际默认入口使用B。下面是正式配置的值；已完成的纯RGB-D视觉子链held-out试验另行限定输入和模式，不能算作正式`Reg/Strategy=2`链路已验收。

配置依据：[B配置](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/config/rtabmap_b.yaml:1)、[历史配置](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/config/rtabmap.yaml:1)、[安装参数定义](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-Parameters.h:194)。

### 10.1 保存频率与数据内容

| 参数 | 当前B设置 | 原生默认 | 来源和含义 |
|---|---|---|---|
| `Rtabmap/DetectionRate` | 1Hz | 1Hz | **默认同值**；普通视觉检索频率，不是相机视频帧率。本轮没有把原来高频视觉降到1Hz。 |
| `Rtabmap/CreateIntermediateNodes` | true | false | **B改值**；普通视觉节点之间也保存中间节点，不提高完整视觉检索频率。 |
| `Mem/IntermediateNodeDataKept` | true | false | **B改值**；中间节点保留观测，不只是留位姿连接。 |
| `Mem/BinDataKept` | true | true | 默认同值；保留图像、深度、扫描二进制数据。 |
| `Mem/BadSignaturesIgnored` | false | false | 本轮显式固定默认；不因视觉特征不足忽略节点，便于加载完整固定图。 |
| `RGBD/CreateOccupancyGrid` | false | core为false | B显式固定；录入时先不生成局部占据缓存，留待离线。ROS封装可能按订阅需求设置该项，不能只用core默认推断所有ROS运行。 |
| `Mem/SaveDepth16Format` | false | false | 默认同值；不主动把浮点米制深度量化成16位毫米深度。 |
| `Mem/DepthCompressionFormat` | `.png` | `.rvl` | **项目历史显式改值**；但本项目32FC1深度原生就使用PNG，此项不改变当前浮点深度的实际编码。 |
| `Mem/STMSize` | 30个节点 | 10 | **项目历史改值**；短期记忆节点容量，不是固定30秒视频。 |

### 10.2 图关系、视觉与ICP

| 参数 | 当前值（覆盖前/后注明） | 原生默认 | 来源和含义 |
|---|---|---|---|
| `RGBD/LinearUpdate` | 建图0.1m；定位0 | 0.1m | 建图默认；定位项目覆盖。最小平移更新量，定位关闭门槛以支持静止重匹配。 |
| `RGBD/AngularUpdate` | 建图0.1rad；定位0 | 0.1rad | 同上；0.1rad约5.7°。与平移门槛一起置0才允许完全静止更新。 |
| `RGBD/ProximityByTime` | false | false | 默认同值；不额外遍历短期记忆做时间邻近匹配。 |
| `RGBD/ProximityPathMaxNeighbors` | **10** | 0 | **项目历史改值**；一条邻近路径最多合并多少邻居扫描做一对多配准，0关闭此方式。 |
| `RGBD/ProximityMaxGraphDepth` | 50 | 50 | 默认同值；候选搜索的图关系深度，不是50m。 |
| `RGBD/LocalRadius` | 10m | 10m | 默认同值；选择局部节点的空间半径，不限制全局地图边长。 |
| `RGBD/ForceOdom3DoF` | false | true | **项目历史改值，但当前条件不触发**；只有`Reg/Force3DoF=true`时才强制里程计平面化。 |
| `RGBD/StartAtOrigin` | YAML true；定位覆盖false | false | YAML为历史改值，定位恢复默认；**仅定位模式有意义**。false仍可能继承最后定位缓存，本轮绑定器另清空该缓存。 |
| `RGBD/OptimizeFromGraphEnd` | false | false | 本轮显式固定默认；从旧端固定参考，不以最新节点为图根。 |
| `Reg/Force3DoF` | false | false | 默认同值；允许完整XYZ和roll/pitch/yaw配准。 |
| `Reg/Strategy` | **2** | 0 | **项目历史改值**；0视觉、1ICP、2视觉后接ICP。 |
| `Icp/PointToPlane` | true | 本安装true | 显式默认同值；最小化点到局部表面的距离。本安装使用libpointmatcher分支，无此支持的构建默认false。 |
| `Icp/VoxelSize` | **0.1m** | 0.05m | **项目历史改值**；ICP点云抽稀尺寸，不是导航格大小。 |
| `Icp/MaxCorrespondenceDistance` | **0.5m** | 本安装0.1m | **项目历史改值**；超过该距离的点对不参与匹配，不是最终定位误差上限。无libpointmatcher的构建默认0.05m。 |
| `Icp/Iterations` | 30 | 30 | 默认同值；最大迭代数，不保证每次跑满。 |
| `Icp/CorrespondenceRatio` | **0.2** | 0.1 | **项目历史改值**；接受配准所需的对应比例，比默认更严格，不是成功概率。 |
| `Icp/RangeMax` | **30m** | 0，关闭 | **项目历史改值**；ICP使用的点距离上限，和地图分类的`Grid/RangeMax=20m`分别作用。 |

### 10.3 ROS主节点与同步

| 参数/所在节点 | 当前值 | 原生默认对照 | 来源和含义 |
|---|---|---|---|
| 主RTAB `frame_id / map_frame_id` | base_link / map | 相同 | 默认同值；机器人基准/全局图坐标。 |
| 主RTAB `odom_frame_id` | odom | 空字符串 | **项目历史改值**；通过TF读取里程计位姿，不订阅Odometry取得位姿。 |
| 主RTAB `publish_tf` | true | true | 默认同值；发布唯一的map→odom。 |
| `odom_tf_linear_variance / odom_tf_angular_variance` | 0.001m² / 0.001rad² | 相同 | **此前纠正键名，当前沿用旧实际生效值**；TF里程计边的固定不确定性，不是FAST提供的协方差。 |
| 主RTAB `wait_for_transform` | 0.2s | 0.2s | 默认同值；等待指定时刻TF，不是图像同步窗口。 |
| `pub_loc_pose_only_when_localizing` | true | false | **项目历史改值**；限制原生定位pose的发布条件。 |
| 主RTAB `subscribe_rgbd` | true | false | **项目历史改值**；接收前级组合好的RGBD消息。 |
| 主RTAB `subscribe_rgb / subscribe_depth` | false / false | 非GUI默认true / true | **项目历史改值**；不在主节点重复接原始图像。 |
| 主RTAB `subscribe_scan_cloud` | true | false | **项目历史改值**；同时接收FAST去畸变扫描。 |
| 主RTAB `approx_sync` | true | RGB-D路径true | 默认同值；允许按源时间戳近似配对。 |
| 主RTAB `topic_queue_size / sync_queue_size` | **50 / 50** | 10 / 10 | **项目历史改值**；订阅队列/同步缓存容量，是消息数，不是秒。 |
| 主RTAB `qos` | **1** | 0，系统默认 | **项目历史显式选择**；可靠传输。 |
| 主RTAB `qos_image / qos_camera_info / qos_scan / qos_odom` | 均为1 | 默认继承qos | 项目显式选择；当前走TF里程计，`qos_odom`不影响FAST→RTAB位姿获取。 |
| RGBDSync `approx_sync` | true | 独立工具默认本轮未核实 | 项目历史值；前级RGB/深度同步。 |
| RGBDSync `approx_sync_max_interval` | 0.04s | 独立工具默认本轮未核实 | 项目历史值；限制源时间戳差，不是处理耗时差。 |
| RGBDSync `topic_queue_size / sync_queue_size` | 30 / 30 | 独立工具默认本轮未核实 | 项目历史值；前级订阅与配对缓存容量。 |
| RGBDSync `qos / qos_camera_info` | 1 / 1 | 独立工具默认本轮未核实 | 项目历史值；可靠传输。 |

ROS依据：[精确版本CoreWrapper](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/downloads/rtabmap-0.23.13-source/CoreWrapper.cpp:104)、[官方CommonDataSubscriber](https://github.com/introlab/rtabmap_ros/blob/0.23.13-jazzy/rtabmap_sync/src/CommonDataSubscriber.cpp#L344)。对于RGBDSync独立默认，本轮没有取得足够精确的源码证据，故不猜填或冒称官方推荐；其当前值和用途可由本地配置及既有同步审查确认。

> 工程注记：旧`rtabmap.yaml`中的`odom_default_lin_variance=0.01`、`odom_default_ang_variance=0.0025`不被这个版本读取，旧注释中的标准差不等于实际执行。主RTAB下的`approx_sync_max_interval=0.06`同样无效；B删掉了它。前级RGBDSync下的0.04s是另一个有效参数，不应混淆。

### 10.4 实时depth_cloud：不参与此次离线导航图

该节点仅在`elevation=true`时启动，供局部高程使用；保存地图定位入口设为false。这组值全部沿用项目旧配置，独立工具原生默认未完成核实，不能冒称默认值。

| 参数 | 当前值 | 大致含义 |
|---|---|---|
| `approx_sync / approx_sync_max_interval` | true / 0.04s | 深度与相机内参按源时刻配对。 |
| `topic_queue_size / sync_queue_size` | 30 / 30 | 接收与配对缓存容量。 |
| `qos / qos_camera_info` | 1 / 1 | 可靠传输。 |
| `decimation` | 2 | 该实时点云通道仍隔2个像素采样，独立于当前离线Grid的stride1。 |
| `min_depth / max_depth` | 0.2m / 8m | 实时点云保留的深度范围，不覆盖离线Grid的0/20m。 |
| `voxel_size` | 0.05m | 实时点云体素尺寸。 |
| `filter_nans` | true | 删除无效点。 |

### 10.5 保留的launch覆盖与已删除的项目门控

先读YAML、再应用launch覆盖，所以只看YAML不够。[模式覆盖代码](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/launch/mapping.launch.py:55)：

| 参数 | 建图 | 保存图定位 | 原生默认/来源 |
|---|---|---|---|
| `Mem/IncrementalMemory` | true | false | 默认true；项目模式选择，定位不扩建图。 |
| `Mem/InitWMWithAllNodes` | false | true | 默认false；项目定位选择，加载全部节点。 |
| `Mem/LocalizationReadOnly` | false | true | 默认false；定位显式使用只读。 |
| `RGBD/StartAtOrigin` | true但不影响建图 | false | 默认false；定位不假定从原点开始。 |
| `RGBD/ProximityBySpace` | true | 启动false，首个原生loop>0后true | 默认true；仅恢复用户指定的首次视觉触发，异步set→native update_parameters，不加年龄/TF条件。 |
| `RGBD/LinearUpdate / AngularUpdate` | 0.1m / 0.1rad | 0 / 0 | 默认建图值；定位项目覆盖，允许静止匹配。 |

现行状态适配器不执行匹配年龄、行程或运动一致性预算。独立定位直接转发原生位姿；网页为计算对齐查询原生位姿同源时刻的 LIO TF。两种入口都把单帧匹配和已建立对齐分开，见[接口](../api.md)。旧门控数值、实验和限制保留在[留出定位报告](../tests/output/heldout_localization/REPORT.md)。

`mode`、`map_version`与`navigation_outputs`保留为接口/功能选择，不是数据质量门控。保存图入口仍为`use_sim_time=false`、`lio=true`、`imu_init_samples=400`（旧system为500，属于FAST初始化样本数，不是RTAB阈值）、`navigation_outputs=true`，并关闭`elevation/semantics/annotations/rviz`。文件路径与版本由`map_meta`提供；来源记录可以随生成流程更新，但不再据此拒绝启动。[入口代码](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/launch/saved_map_localization.launch.py)。
