# 首版实施与离线验证（历史证据）

当前运行入口与接口见[项目说明](README.md)和[接口](api.md)；本报告只记录首版离线实现。

服务器项目：`/home/zhaolab/outdoor_navigation`。Windows审查镜像：`E:\github_repo\RobotDog_3D_reconstruction\assets\cache\outdoor_navigation`。本轮使用约192秒的既有室内录像；没有启动实机采集、机器人运动或导航执行。

## 实现和实际结果

| 模块 | 已实现与实际证据 |
|---|---|
| 数据入口 | 官方Hesai SDK解码、相机去畸变/深度投影、统一UTC的ROS bag。1915圈、220497152点完整对应现存录制数据包；38398有效IMU，RGB/depth各2877帧。完整保留现存记录不代表录制过程没有丢包 |
| 连续运动估计 | FAST-LIVO2 ROS2移植，仅LIO。独立全量回放1888条odom/TF/机身点云/世界点云，覆盖初始化后的全部扫描，无同步或跳时错误 |
| RTAB建图与回环 | RGB-D视觉识别后结合LiDAR ICP；最终全栈178条Info，视觉回环ref165→历史1，历史节点70的位置调整约2.96cm。这是实际图优化证据，不是精度真值 |
| 持久地图 | 原生RTAB数据库179行、160个有效位姿。语义finalize读取同一最终图和全部观测，160个节点记录完整，位姿文件SHA与快照一致；冻结版包含2619822个语义点和78865个地面观测点 |
| 局部高程与语义 | 原生GPU高程及官方class_average移植；独立分类更新不重复融合深度。最终全量收到936份局部图，probe末图六类各6107格；队列排空后的原生保存MCAP读回有23606个有限高度格、六类各6649格。两组数字对应不同保存时刻 |
| 全局高程 | 真正的grid_map_pcl由RTAB优化地面PCD生成；0.1m分辨率，53820格中7890格有效。另保留明确标记的simplified中位数对照输出 |
| 重新定位 | 使用冻结DB副本，从录像179s处重新初始化LIO；首个视觉接受时proximity=0。最后一次全栈尾段观察到6次视觉接受和5次后续近邻接受，进入TRACKING；原参考DB哈希保持不变。仅同录像接口演示 |
| 标注与状态 | 点、多边形、交互顶点、YAML与RTAB节点标签已接通；SQLite实际标签及两个冻结标注版本已核对。受控Info/时钟验证6项状态守卫，单独标为软件测试，不作为真实视觉成功证据 |

最终产物在 `maps/rtab_full192_frozen_v3/`，主要文件为 `rtabmap.db`、`version.json`、`extrinsics.yaml`、`annotations.yaml`、`semantic_keyframes/`、`semantic_surfaces.npz`、`global_ground.pcd`、`global_elevation_bag/`、`native_global_elevation.png`。具体运行证据在 `tests/output/rtab_full192_stack_v3/`，地图汇总在冻结目录的 `artifact_summary.json` 和 `native_global_summary.json`。

原生局部保存位于全量输出目录的 `final_local_map/` 与 `final_local_map_raw/`。完整集成证据与复跑命令见 `logs/map_integration/REPORT.md`；该报告将实际视觉重定位与受控状态软件测试分别记录。

最终全栈输出1887条LIO记录，覆盖源scan27–1913；该次没有输出最后的不足一圈scan1914。独立全量LIO和尾段定位均曾处理该帧，因此不能把全栈此次结果说成消费了所有扫描。回放入口增加可靠消息结束确认后，最后一次全栈尾段得到源scan1824–1914连续91条输出，确认尾部数据已处理。RTAB内部处理时间中位约530ms、p95约1194ms、最大约1411ms；这不是整套系统持续实时性能承诺。

所有本轮测试启动的进程已清理。收尾发现早期失败启动遗留过两个静态TF进程，其变换与后续同一候选一致；不能声称整个调试期间静态TF始终只有一个发布者。动态LIO/RTAB边分别单独启动，后续入口通过保存进程组完成清场。

## 校准与时间边界

RGB/depth内参及二者变换使用设备保存参数。雷达angle文件来自本台JT128的PTC读取结果，firetime来自固定官方SDK的JT128型号表，实际文件哈希与来源已核对：`tests/recording_metadata/decoder_correction_audit.json`。

用户确认录像采用V8名义布局，并明确实际可能有小幅平移/倾角。CAD因此只作初值和范围参考。初末静止拟合差4.923cm；进一步审计表明这些静止视角对前向位置约束弱。加入10个移动视角、逐点LIO补偿及有限固定时差后，两组诊断结果仍未通过交叉视角检验。结论是**当前方法和已选数据尚未获得可接受的一致安装外参**，不是证明整个录像理论上不可标定。

正式 `application/config/extrinsics.yaml` 尚未启用。离线演示显式使用有来源说明的test-only候选，实际配置随地图冻结；不能用这些地图验收物理精度。设备时间、曝光时刻、机身时间映射仍有不确定性，未擅自改变原时间、深度比例或内参。

标定证据：`tests/output/camera_extrinsic_joint_audit/REPORT.md`、`tests/output/camera_extrinsic_dynamic_audit/REPORT.md`。当前benchmark目录只有这一份录制。后续物理校准需要更明确的近距离非平行平面/标定物、多视角及用于时间估计的运动观测；本轮未启动新采集。

## 关键实现约定

- 所有自有协调、API、启动和配置在 `application/`；转换、回放、审计与检查在 `tests/`。接口见 `api.md`，文件职责见 `structure.md`。
- LIO独占 `odom→base_link`，RTAB独占 `map→odom`。`base_link`是IMU盒中心代理。精确观测时刻的TF缺失时不融合该观测，不替换成最新位姿。
- 受控输入使用reliable DDS。全栈回放只播放5路原始输入，避免与launch重复发布深度点云。实机驱动仍是外部输入，未完成真实设备接入验证。
- RTAB从TF读取里程计，使用固定图边误差；后续源码/数据库审计查明当前YAML的`odom_default_*`不是该版本读取的`odom_tf_*`键，冻结图邻接信息矩阵为1000I，即默认0.001m²/0.001rad²，未采用注释中的0.01/0.0025。此问题尚未改配置或重跑。没有把LIO速度协方差传给图边，局部高度方差也不含LIO位姿不确定性传播。
- 当前关闭RTAB的射线空闲区计算，保留观测地面/障碍与优化图；持久环境变化清除仍在本轮范围之外。
- 3秒语义年龄门控在应用发布/筛选处执行；MEM实际入队还会增加传输、等待时间。本次最大入队年龄约3.177秒，不能声称融合瞬间严格小于3秒。
- Cityscapes模型在室内只验证推理和融合数据流；类别正确率、户外路缘精度、跨时段未知起点成功率和机器人可通行性均未验证。
- NVIDIA OpenCV4.8开发包与ROS OpenCV4.6运行库共存；实际导入和回放成功，不等于已证明ABI一致。安装过程中发生过一次原因未明的板端重启，包配置已恢复；安装过程日志已随本轮清理删除。

## 当前查看入口与清理结果

保存地图网页为 `http://10.162.254.63:8768/`，仅服务冻结目录的 `browser/`。页面分别显示三维RGB-D表面、RTAB地面点、最终轨迹/图约束、原生全局高度和派生坡度/高度差、局部高度/语义，以及明确标记的测试标注；map与odom不直接叠加。已从保存文件实际导出并通过浏览器看到页面渲染。完整原生观测用DatabaseViewer，RViz另有独立保存地图入口；这两个GUI未在本轮实际启动验证。操作与数据含义见 `docs/visualization.md`。

旧解码、旧地图/会话副本、旧日志、一次性安装/部署探针和未采用的ROS1参考代码已精确清理：服务器13,424,976,947字节，Windows镜像8,131,652字节。保留唯一冻结地图、完整full_v2输入、最新全栈/定位/LIO证据、标定来源和活动依赖。清单为 `tests/cleanup_manifest.json`；历史日志只保留必要摘要，不另建旧输出备份。本轮没有重新建图、运行模型或操作传感器/机器人。

## Git与人工审查

根仓库只管理自有源码、文档、配置、测试代码和补丁；缓存包、模型、地图、日志和派生数据不入Git。`implementation-base`是自有实现前的基线，审查用 `git diff implementation-base HEAD`。

| 上游仓库 | 修改审查入口 |
|---|---|
| FAST-LIVO2 ROS2 port | `patches/fast_livo.patch`、`lio_sources.json`；`git -C third_party/fast_livo diff upstream-5a15374 HEAD` |
| rpg_vikit | `patches/vikit.patch`、`lio_sources.json`；`git -C third_party/rpg_vikit diff upstream-4b7abc8 HEAD` |
| Hesai SDK | `patches/hesai_sdk.patch`、`hesai_sdk_preserve_pcap_first_packet.patch`、`hesai_sdk_source.json` |
| elevation_mapping_cupy | `patches/elevation_mapping_cupy_mem.patch`、`elevation_sources.json`；`git -C third_party/elevation_mapping_cupy diff upstream-v2.2.0` |

ZIP导入的本地基线与真实上游commit分别记录，没有将本地导入commit冒充GitHub历史。独立源码审查记录为 `review_report.md`；详细安装/编译/数据排错留在各模块报告与logs，主线文档只保留接口、决策和结果。
