# FAST-LIVO2 LIO 阶段交付

状态：2026-11-13；Thor 已安装时间处理、内存/解析优化及高度角度裁剪实现，720 s 原始流四组比较见[试验索引](tests/README.md)。当前默认 max3 / stride4 / 60k / 8 m＋30° 已完成720 s联合在线建图回放：LIO连续、地图在线更新和保存通过，RTAB关闭时堆错误仍未解决。下文30秒与约192秒属于2026-11-03旧版本验证。历史构建证据：`logs/lio_timing_fix.json`、`logs/lio_timing_fix_build.log`；旧交接见`logs/lio_integration_report.md`。

## 当前默认

JT128 启动配置见[接口](api.md)。动态表面体素用上一帧点数与源时间间隔调下一帧叶长（0.1–0.5 m）；每帧一次滤波。LRU 按根体素最近更新排序，在帧末淘汰到 60,000；根体素为 0.5 m。默认走 LIO 而非 VIO。通用建图以 500 个实际 IMU 样本初始化，保存图入口默认 400。离线性能对照集中在[试验索引](tests/README.md)及[LIO 积压分析](docs/lio_backlog_analysis.md)。

2026-11-13 默认更新：最多 **3 次迭代、每4点取1点、动态目标60,000点/源秒、LRU60,000**；开启 **z>8 m 且仰角>30°** 联合裁剪。z 和仰角都相对原始雷达坐标，不是重力对齐后的世界高度。裁剪在原生同步确定扫描结束时刻之后、IMU 去畸变之前，保留点顺序和原扫描时间；原始录制不变，LIO 发布的点云会少掉被裁剪点。三套应用入口与原始流回放共用 `third_party/fast_livo/config/jt128_lio.yaml`，所以后续 LIO+RTAB 同样生效。通用 C++ 缺省值不改，由该 YAML 显式指定项目默认。

当前8 m配置的[LIO＋RTAB联合回放](tests/output/raw_720_20261113/lio_rtab_crop8_online/REPORT.md)产生7,153个连续位姿，平均帧耗时64.15 ms、最大source age153.32 ms；正式图在线更新，但RTAB退出失败。此前四组比较中的LIO-only裁剪组使用 **10 m＋30°**，不能与联合运行直接作单变量比较。RTAB参数及逐点匹配共享锁均未修改。

## 来源与 review

- FAST-LIVO2 ROS2 port：xiayip/FAST-LIVO2，ros2，`5a15374bf063956f5041b5788253234c63823e8e`。原始 hku-mars 官方实现为 ROS1；本模块仍是 FAST-LIVO2 的 LIO 算法，未替换为 FAST-LIO2。
- rpg_vikit：Robotic-Developer-Road/rpg_vikit，main，`4b7abc838f5d2ca9137f70f122eaaeff9eaf0f50`。
- 原始下载 ZIP、完整源码与 `.git` 保留在 `upstream/`。导入 tag 分别为 `upstream-5a15374`、`upstream-4b7abc8`，不是伪造的上游 Git commit；真实上游 SHA 单独记录。
- `patches/fast_livo.patch`、`patches/vikit.patch` 是相对导入 tag 的完整 diff，含新文件；`patches/lio_sources.json` 记录来源 SHA、ZIP SHA256、导入/修改 commit 与路径。
- 本地/服务器修改提交一致：FAST-LIVO2 `12a442b9af97373ab33ae885b8ab60af780e42a9`，vikit `90c42b302acc509f6e61fb8daec4092e97f2b7c4`。
- 服务器目录：`third_party/fast_livo` 与 `third_party/rpg_vikit`；各自独立 Git。Review 示例：`git -C third_party/fast_livo diff upstream-5a15374 HEAD`。

## 改动范围

- 增加 JT128 输入类型 7：x/y/z/intensity float32，timestamp float64 绝对 UTC 秒，ring uint16。按 header（本帧最早点时刻）计算毫秒偏移，再按逐点时刻排序；近距离剔除与点抽样沿用配置。
- 初始化完成时将`last_prop_end_time`设为最后初始化组的扫描结束时间。`Process2/UndistortPcl`显式接收已有`SLAM_MODE`：ONLY_LIO在逐点去畸变时使用`curvature/1000 + lidar_frame_beg_time - prop_beg_time`，LIVO保留已重基准的点时间。反向迭代器保证每点只补偿一次；早于当前传播区间的点沿用既有边界行为。原始curvature、扫描结束时间、发布stamp和全部参数不变。专项补丁：`patches/fast_livo_timing.patch`。
- 去除未使用的 zephyr/Livox CustomMsg 输入依赖。其他 PointCloud2 输入处理保留。C++20 对应上游已有模板 lambda 语法。
- 修复 main 在节点创建前构造空 ImageTransport；LIO 模式不创建或初始化 VIOManager，不订阅图像，也不要求相机参数。VIO 源仍编译，因此需要 vikit/OpenCV/Sophus。
- rpg_vikit 原有 common CMake 混用非 ROS、catkin 和 x86-only SIMD 标志；改成 ament/C++17，输出实际库与依赖导出。ROS 部分补齐库导出，源码根目录限定为BUILD_INTERFACE，修复实际CMake导出失败。
- 统一 `/lio/odom`、`/lio/cloud_deskewed`、`/lio/cloud_registered` 的扫描结束时间。只发布 `odom -> base_link` 动态 TF；不发布 map 变换。
- 去畸变后的 LiDAR 点明确计算 `p_body = R_I_L * p_lidar + t_I_L`，再发布 base_link；不是改 frame 标签。机身在 odom 中的位置和姿态也以 IMU 为原点。
- 输出状态估计的 pose/twist covariance；位置采用 odom 坐标，旋转误差从机身右扰动转换成 odom 固定轴，速度采用 base_link。一次重力对齐同步旋转世界向量协方差。协方差是模型估计，不是外参/时钟误差的实测覆盖保证。
- debug 文件、PCD、轨迹文件和不断累积的 Path 默认关闭；减少每条 IMU 的终端日志。LiDAR/IMU订阅采用reliable QoS，队列深度分别20/2000；发布者必须reliable，best-effort硬件publisher不匹配，需要真实接入时显式配置。
- `lio.min_iterations` 上游误名改为实际含义 `lio.max_iterations`。

## 配置与接口

配置在 `third_party/fast_livo/config/jt128_lio.yaml`，ROS 节点名 `laserMapping`，可执行文件 `fastlivo_mapping`。

| 接口 | 内容 |
|---|---|
| `/sensors/lidar/points` | PointCloud2；lidar frame；header=本帧最早点 UTC，逐点 timestamp 同一 UTC 秒基准 |
| `/sensors/imu/data` | Imu；base_link，rad/s、m/s²，UTC header |
| `/lio/odom` | Odometry；odom→base_link，扫描结束时间，位姿/速度及协方差 |
| `/lio/cloud_deskewed` | PointCloud2；base_link；扫描结束时刻的去畸变点，x/y/z/intensity；抽样后未作表面体素降采样（dense_map_en=true） |
| `/lio/cloud_registered` | PointCloud2；odom；同批点变换到连续里程计坐标 |

外参继承 `scripts/live/fast_livo_current.yaml`：I←L yaw +90°，t=[0.10011,0,0.09874] m。IMU 原点为已记录的机身 IMU 盒中心代理，不是新测得的感测中心；动态外参未重新标定。应用侧静态 TF 必须使用相同定义。

## 构建与历史验证

```bash
cd /home/zhaolab/outdoor_navigation
bash third_party/fast_livo/scripts/build_jt128_lio.sh
source install/setup.bash
ros2 run fast_livo fastlivo_mapping --ros-args --params-file third_party/fast_livo/config/jt128_lio.yaml -p use_sim_time:=true
```

构建限定 vikit_common/vikit_ros/fast_livo，记录 `logs/lio_build.log`，不清理别人的 build/install。依赖需要现代 `ros-jazzy-sophus`（`sophus/se3.hpp`，模板 API），不是上游 README 遗留的旧 Sophus a621ff；另需 fmt、PCL、Eigen、OpenCV、Boost、OpenMP、ROS image_transport/cv_bridge/pcl/tf2。

30秒已验证：原best-effort输入在1倍速仅163条里程计输出；改可靠输出probe、0.5倍速仍只197条LIO输出。源bag本身298圈且无大缺口；改LiDAR/IMU输入reliable后1倍速得到272条里程计、TF、机身点云和世界点云，初始化之后间隔100.200–100.468ms，0条IMU/LiDAR不同步警告。首输出UTC1793620674.801685，落在原始约6.9秒静止段内；初始化使用500真实IMU样本。静止XYZ跨度0.54/0.89/0.59mm，只反映本次内部稳定性。3808个采样点的body→world变换最大数值差5.3e-7m；唯一动态TF边为odom→base_link。

完整约192秒已验证：1915个源扫描的前27圈用于初始化，后1888圈（源index27–1914）每圈都有里程计、TF、机身点云和世界点云；UTC1793620674.601011–1793620863.885954。间隔中位100.317ms、最大100.536ms；尾部不足一圈使最小间隔80.084ms。无同步/IMU跳时/时间回退/ERROR日志。26,429采样点body→world最大数值差1.72e-6m，TF位置与同stamp里程计差0。路径和84.263m、末位置[0.0225,-0.3519,0.0062]m只是该算法输出，不能当作闭环误差或实测精度；末RSS377.9MiB不是长期内存上界。结果与原扫描时间对应关系见`tests/output/lio_full192s_reliable/`。

时间定义细节：上游按过滤后最后保留点定义扫描结束；本数据输出stamp比未过滤整圈最晚发射点提前1.440–27.897μs。输出odom/TF/两点云使用相同stamp；这是实际源码与保存数据行为，不将其描述为未过滤整圈的精确最大时刻。

运行隔离：`tests/run_lio_replay.sh` 默认使用 ROS_DOMAIN_ID=73、ROS_LOCALHOST_ONLY=1 和回环 UDP 23680。入口已改为 `LIO_DATASET` 原始录制：PCAP 按捕获节奏输入现有 Hesai SDK 即时解码，IMU 按原接收顺序调用共享时钟换算，不读取预解码点云 bag。`LIO_PLAY_RATE` 默认 1，`LIO_RUN_OUTPUT` 默认新时间戳目录，EOF 后默认保留 20 秒排空时间，仅清理自己启动的进程。结果含 trajectory.csv、点云/TF 统计、原始输入调度延迟、IMU 换算对照和 SDK/LIO 日志。已完成各组的精确参数与运行结论见 [原始输入回放](tests/README.md#lio-raw-input-streaming-replay)，不将历史结果等同于当前 8 m 默认的运行验收。

剩余依赖限制：系统NVIDIA OpenCV开发包4.8与ROS cv_bridge所需Ubuntu OpenCV4.6运行库并存；LIO实际加载两套版本，未发现独立4.6 CMake开发配置，未重建/替换共享OpenCV。30秒LIO-only回放未出现相关异常，但不能据此证明ABI一致或VIO可用。实际库路径见`logs/lio_opencv_audit.log`。原数据时钟与外参限制仍成立；无传感器、运动或共享服务启动。
