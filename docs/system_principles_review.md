# 《RTAB 地图是怎样建立、修正和保存的》审查记录

审查对象：[system_principles.md](system_principles.md)。本轮日期：2026-11-05（用户时区）。本轮任务是重写解释文档，不是修改建图算法或重新验证运行性能。

## 1. 写作目标与分工

用户已学习 Kalman Filter，明确要求把重点放在 RTAB 地图，而非 FAST-LIVO2 位姿纠正。因此正文以“观测档案 → 历史检索 → 几何验证 → 位姿图优化 → 重摆观测 → 保存与再次定位”为主线，推荐先读第一、三、四章。

- 主 agent：全局心智模型、坐标/数据契约、板端只读核对、全文整合。
- 局部感知 agent：第二章背景输入，收束 FAST 滤波内容；独立审阅第一章。
- 全局建图 agent：第三章 RTAB 算法；独立审阅第四章及其导出源码。
- 地图产物 agent：第四、五章；独立审阅第三章及固定 RTAB 源码。

本轮不再把同一组走廊坐标强行带进每个算法，也不保留冗长的导航 A* 开放表手算。小例子只承担一个解释目的。核心机制显式分为已知与困境、直觉策略、数学原理与推导、设计权衡、代码算子落地；排错内容集中到小节末工程注记。

## 2. 实现与证据来源

### 本地与板端

本地修改前根提交为 `15e813c2f68d8ecaa9ee6fa01d140f731ffcdf85`；板端只读查看时根提交为 `c8c2f27539bb43271093d7a802e509e82330486f`。两者不是同一个完整工作树版本，不能用本地根提交代表服务器全部开发状态。

通过 SSH 只读获取板端版本、指定源码内容/哈希和原生高程参数。以下八份文件与本地镜像 SHA256 一致：

- `application/config/rtabmap.yaml`
- `application/launch/system.launch.py`
- `application/launch/mapping.launch.py`
- `application/outdoor_navigation/semantic_mapping.py`
- `application/outdoor_navigation/terrain_layers.py`
- `application/outdoor_navigation/export_map.py`
- `application/scripts/freeze_map.py`
- `application/scripts/export.sh`

板端 `/opt/ros/jazzy/share/grid_map_pcl/config/parameters.yaml` 仍为：统计离群近邻 10、标准差系数 1；三轴体素 0.02 m；格长 0.1 m；点簇距离 0.05 m；格/簇最少 4 点；`height_type=0`；额外旋转/平移全零。读取参数不等于重新运行了该算法。

另确认板端已有独立 `navigation_agent/` 及其他任务的未提交修改。本轮没有触碰它们，也没有将本地文档上传覆盖板端。第五章已将“建图产物不直接等于导航能力”与“整个项目是否存在导航模块”分开，不再沿用旧文的全项目缺失判断。

### 固定源码与保存产物

RTAB 核心固定为 0.23.13-jazzy / `faf0ac54d2f546a51d393244973bce9363307d83`，ROS 包装器为 `4c6e81caf952528e4701e800e4299dcfcce19fd3`。来源及参数见[固定源码清单](../downloads/rtabmap-0.23.13-source/PROVENANCE.txt)、[数据库与参数读回](../downloads/rtabmap_frozen_database_review.txt)。

192 秒主例沿用已有[产物账本](map_artifact_facts.json)，本轮没有重新查询冻结数据库或执行地图生成。原始精确数字不被教学例子替换。300/480 秒录像另见[最新录像报告](../logs/new_recordings/REPORT.md)。

同步参数补充核对：0.23.13 的 [`RGBDSync` 构造函数](https://raw.githubusercontent.com/introlab/rtabmap_ros/0.23.13/rtabmap_sync/src/nodelets/rgbd_sync.cpp)读取 `approx_sync_max_interval` 并调用 `setMaxIntervalDuration`，因此独立上游 RGB-D 的 `0.04` s 是实际最大源时间跨度。主节点的 [`CommonDataSubscriber`](https://raw.githubusercontent.com/introlab/rtabmap_ros/0.23.13/rtabmap_sync/src/CommonDataSubscriber.cpp)没有声明此参数；[`rgbdScan3d` 分支](https://raw.githubusercontent.com/introlab/rtabmap_ros/0.23.13/rtabmap_sync/src/impl/CommonDataSubscriberRGBD.cpp)调用的 [`SYNC_DECL2`](https://raw.githubusercontent.com/introlab/rtabmap_ros/0.23.13/rtabmap_sync/include/rtabmap_sync/CommonDataSubscriberDefines.h)只传入队列容量。板端已安装的 `CommonDataSubscriberDefines.h` 与 `message_filters` 4.11.17 头文件核对也显示：未设置最大间隔时使用 `rclcpp::Duration(INT32_MAX,999999999)`，队列满则删除旧消息；不是 60 ms 门。[跨录像基线参数读回](../tests/output/cross_session_480map_300query/parameters.yaml)没有主节点的 `approx_sync_max_interval`，保留 `topic_queue_size=50`、`sync_queue_size=50`。该发现仅修正文档，不改 YAML 或运行同步器。

## 3. 本轮核对并修订的关键点

| 对象 | 审查结论与正文处理 |
|---|---|
| 时间配对 | 上游 RGB-D 的 40 ms 源时间跨度门有效；RTAB 主节点 YAML 的 60 ms 未被当前包装器读取。队列条数、源时间跨度、计算完成/到达时刻分开；LIO 输出锚定扫描末时刻，不是最后收到的任意 IMU 时间 |
| 检索、配准、优化 | 分别输出候选 ID、相对位姿约束、一组历史位姿；不把外观最高分等同于已接受回环 |
| 像素与角点 | 从亮度差构造窗口内 2×2 统计矩阵，解释两特征值的方向敏感性；明确不是 2×2 像素卷积核 |
| 描述子与词典 | GFTT 找点、ORB 生成 256 bit 描述；词袋暂不保留精确布局，视觉词不是语义类别；1000 原始几何特征与 500 量化子集分开 |
| NNDR 边界 | `VWDictionary::addNewWords` 在 `d1>0.8*d2` 时拒绝，因此字典匹配等号可通过；`RegistrationVis` 的视觉匹配使用严格 `<`，不再以一个严格不等号概括两处 |
| TF-IDF 与地点概率 | 原始得分、似然、预测概率、后验分开；阈值分数是 `1−P(虚拟地点)`，不是最高单个真实地点概率 |
| 视觉后接激光 | 无初值时先视觉建立初值，再 ICP；已有初值的分支及独立空间路径 ICP 分开；ICP 失败不把先前视觉结果直接当成功回环 |
| 图优化 | 从预测相对运动与测量的冲突构造误差；解释信息矩阵、合法旋转微扰与雅可比；图误差检查置于候选试优化之后 |
| `OptimizeMaxError=3` | 解释为线性/角误差相对于对应标准差的无量纲倍数门，不是 3 m、3 rad 或总平方误差 |
| Gauss–Newton 停止 | 按 `OptimizerGTSAM::optimize` 显式 `iterate` 循环说明首轮误差和后续非负误差下降量的停止规则；不只依据 `relativeErrorTol` 字段名称解释 epsilon |
| unknown-start 与跟踪 | 首次需已接受视觉历史 ID；之后才启用空间近邻。Info 接收活性年龄与匹配观测年龄分开，观测超时状态优先 |
| 历史地图重摆 | 每帧相机局部点和类别不变，由各帧优化位姿重新摆放；当前 `map←odom` 的单个刚体校正不能替代历史逐帧重摆 |
| 数据库集合 | 179 Node、174 语义 NPZ、160 最终优化节点分开；469 Link 记录与最终 159/1/72 条无向有效约束分开 |
| 数据库位姿 | `Node.pose` 原记录与 `Admin.opt_ids/opt_poses` 最终优化摆放分开；读取原记录不冒充回环后地图 |
| 全局高程 | 优化地面观测 → 原生点处理/聚类 → 最低合格簇均值；不是无限扩大的局部滚动图，也不是自写 5 cm 中位数对照图 |
| GridMap 坐标 | 格中心公式、从最大 XY 递减的索引与列主序分开解释；修复草稿中显示公式意外嵌入行内 `$` 的排版问题 |
| 冻结顺序 | finalize 锁图并生成位姿哈希；RTAB backup 落库；freeze 备份数据库、生成数据库哈希/版本清单；最后原生高程生成。不再把两个哈希和版本文件都描述为最后一步 |
| 网页层含义 | 分开几何缺高、邻格不足导致属性缺项和显示抽样；方块是点精灵而不是三角面。当前网页下拉没有 traversability 选项，不能写成可直接切换 |
| 导航范围 | 建图的估计边不是可行走路网边；另有板端导航模块，本轮未审计其集成，更没有因文档重写新增运动结果 |

## 4. 事实保留与阅读层次

正文保留关键实现和真实数据，但不再要求读者先背下全部字节账：

- 第一章先建立观察、特征、词、节点、边、体素与高程格的物理区别，再讲坐标链。
- 第二章作为背景，保留源时刻、扫描去畸变、RGB-D 对齐、语义点和局部高度的必要解释，不重复推导完整 FAST 状态滤波。
- 第三章是主干，从像素一路推到地图重摆和旧图重定位；数学名词放在构造和直觉之后。
- 第四章先讲文件与数据库为何这样组织，再用一条真实点和一个真实格解释如何还原空间；3×4/4×4、PNG 深度字节、372 字节标定、压缩位姿和哈希放入 4.6 查阅区。
- 第五章保留缺测、显示和通行评分机制；导航只解释地图之上的必要决策，不再用长走廊搜索算术抢占 RTAB 主线。

保留的主要产物事实包括：2,619,822 条全局语义点、节点 1 的 19,200→14,403 采样筛选、78,865 个地面点、207×260 全局格/7,890 有效高度、320×320 局部格/23,606 有效高度，以及原有数据库/位姿 SHA256。更细数据继续由原账本承担，没有改写账本内容。

## 5. 最终范围

本轮通过独立分工和交叉阅读修正上述内容；主 agent 统一了主线、术语、章节跳转和工程注记。审查是文档与已有源码的阅读核对，不是新的算法精度、性能或端到端验收。

未修改运行代码、参数、原始记录、地图、机器人服务或网络。未运行测试、模型、基准、回放、传感器或运动命令。已知 `odom_default_*` / `odom_tf_*` 名称问题仍未修复，顺序边 1000I 的事实仍有效；物理相机外参与时间对齐也没有因本次文档重写获得验收结论。
