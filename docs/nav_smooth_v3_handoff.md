# 机器狗户外导航流畅度与避障优化技术文档（`nav_smooth_v3`）

- **日期**：2026-11-26
- **主仓库**：`/home/zhaolab/outdoor_navigation`（Jetson Thor ARM64, ROS 2 Jazzy / Nav2 1.3.13）
- **基线来源**：严格建立在同学今天（2026-11-26 17:26 & 19:12 CST，即服务器 PST 01:26 & 03:12）最新完成的 `nav_v2` 架构之上（`NavfnPlanner + SimpleSmoother + Omni MPPI + local_traversability_25d + UnlockableStaticLayer + SnapshotObstacleLayer`），保留同学的全部核心架构与单元测试并定向完善。
- **分析依据**：2026-11-26 下午实测完整日志与数据包 `/home/zhaolab/outdoor_navigation/runs/web_console/e465ebc4a3184b719b8d6fe4d17c09e7/`（15:31–15:53 CST，含 `field.log`、`planner_server`、`controller_server`、`bt_navigator`、`collision_monitor`、`behavior_server` 及真实 JT128 MCAP 包）和现役地图 `maps/2611新图3_b4caa01b08fd`（`0.30 m` 原始栅格，细化后 `3303 × 1926 = 6.36M` 栅格）。

---

## 一、下午实测 6 大问题根因定位（结合日志 + 同学 `nav_v2` 残留短板）

### 1.1 下午实测日志证据（`e465ebc4a3184b719b8d6fe4d17c09e7`）
- **规划器严重掉帧**：`planner_server` 期望 20 Hz，实际跌至 `2.47~6.87 Hz` 共 **161 次**，单次规划耗时 150–400 ms；触发 `Start occupied / Exact goal connector is in collision / no valid path found` 共 **24 次**。
- **避障过度保守与误停**：`collision_monitor` 触发 `1.80 s` 前瞻避障 **13 次**（0.6–1.0 m/s 时对应 **1.1–1.8 m** 远处即介入制动）；`RegulatedPurePursuitController detected collision ahead!` **61 次**，`Forward command or pivot footprint overlaps obstacle` **45 次**。
- **频繁走停与中途任务失败**：`Controller patience exceeded` **6 次**、`Failed to make progress` **6 次**、`checked_escape failed` **8 次**、`Goal failed` **9 次**；实测路段 `bag_1.mcap`（22.9 s）内出现 **7 次启停跳变**、**14.8% 原地旋转**、**11.3% 静止**。

### 1.2 同学 `nav_v2` 已解决的问题 vs 残留隐患
同学的 `nav_v2` 架构升级方向非常正确（淘汰了慢速 `SmacPlannerLattice` + `RPP` + `1.8s CollisionMonitor`，引入了 `NavfnPlanner + SimpleSmoother + Omni MPPI + 2.5D 局部可通行性网格`）。但在深度代码审查与真实数据包回放中，发现 `nav_v2` 仍存在以下 **会直接导致 6 大症状复发的关键问题**：

| 对应症状 | `nav_v2` 残留根因 | `nav_smooth_v3` 解决方案 |
|---|---|---|
| **1. 路线歪、直路左右摇摆** | ① MPPI 未启用 `LateralDampingCritic`（已有现成插件）与 `PathAngleCritic`，`Omni` 模式（`vy_max=0.25, vy_std=0.15, wz_std=0.25`）配合 Lite3 ~0.3 s 机身响应延迟产生横向超调与蟹行抖动；② `PathFollowCritic.offset_from_furthest=5` 在 0.05 m 间距的 NavFn 路径上仅前瞻 **0.25 m**，控制器紧盯局部锯齿；③ `SimpleSmoother` 未调平滑权重；④ `global_costmap` 1.0 m 膨胀把路中线反复推偏。 | 启用 `LateralDampingCritic`（`response_delay=0.30, cost_weight=10.0`）+ `PathAngleCritic`（`mode=0, cost_weight=3.5`）；`PathFollowCritic.offset_from_furthest: 5 → 18`（~0.9 m），`PathAlignCritic` 降至 `12.0`、`offset=20`；收敛 `max_vy: 0.25 → 0.20`、`vy_std: 0.15 → 0.08`、`wz_std: 0.25 → 0.18`；增强 `SimpleSmoother`（`w_data=0.15, w_smooth=0.45`）。 |
| **2. 避障等很久（疑似卡计算）** | ① `NavfnPlanner` 设 `use_astar: false`（在 **636 万栅格**全局图上跑全图 Dijkstra 扩散，单次 >110 ms）；② `SnapshotObstacleLayer` 每次更新对 636 万栅格调用全图 `resetMaps()`（2 层共 12.7 MB/s `memset`）；③ `global_costmap` 设 `always_send_full_costmap: true`，每秒通过 DDS 广播 6.36 MB；④ BT 恢复节点无条件 `<Wait wait_duration="1.5"/>` 死等 1.5 s。 | `NavfnPlanner` 切 `use_astar: true`（实测 **7.2× 加速**）；`SnapshotObstacleLayer` 新增 O(K) 稀疏清除（实测 **70–87× 加速**）与同坐标系零 TF 快速路径；`global_costmap` 改 `always_send_full_costmap: false`（仅发脏矩形）；`FootprintCostCritic` 引入 2D 积分图（SAT）O(1) 精确剔除（空旷路段 **8.94× 加速**）；恢复等待缩至 `0.4 s`。 |
| **3 & 5. 能走的路原地踏步 / 离障碍物 1 m 就停** | ① 实测 `bag_1.mcap` 上 `Traversability25DGrid` 每帧产生 **29.5–63.7 个孤立单点噪点**（`dyn_min_points=1`），直接固化为 **12 s 永久障碍**，叠加 `0.65 m / 1.0 m` 膨胀变成 **1.3–2.0 m 直径障碍墙**；② `dyn_max_z=1.00 m` 把机器狗头顶上方（机身+雷达高仅 ~0.54 m）的低垂树叶也标成致命障碍；③ `body_rear_m=0.40 m` 小于真实 CAD 后沿 `0.46 m`，有后腿自遮挡风险；④ `2611新图3` 中 **34.2%** 自由路面落在 1.0 m 全局膨胀区内。 | 新增可开关孤立噪点滤波器 `despeckle_obstacles=True`（过滤“单帧单点且 0 个 8 邻域”飞点，多点/连续 2 帧细杆与行人 0 延迟保留，实测孤立噪点 **-88.5%**）；`dyn_max_z: 1.00 → 0.75 m`；校准自车滤除框 `body_rear_m: 0.40 → 0.50 m, body_front_m: 0.40 → 0.35 m, body_half_width_m: 0.28 → 0.27 m`；校准膨胀半径：局部 `0.65/3.5 → 0.55/5.0`、全局 `1.0/2.5 → 0.65/4.5`（1.1 m 宽通道中心保持 0 代价）；`FootprintCostCritic` 设 `skip_initial_steps=2, cost_weight=3.0, critical_cost=200.0`。 |
| **4 & 6. 无故停下 / 走走停停** | ① `navigate_on_grid.xml` 使用原生 `<IsPathValid path="{path}"/>`，**会校验车后已走过的历史路径**！只要行人/操作员从车后走过就每秒触发重规划；② 周期重规划若因瞬间遮挡失败一次，`PipelineSequence` 立刻中止 `FollowPath` 硬刹车并死等 1.5 s；③ `RecoveryNode` 仅允许 `3` 次重试，长距离行走中 3 次瞬时抖动即永久 `Goal failed` 停死；④ `controller_server.failure_tolerance=0.3 s` 过短，瞬时 6 帧无解即中断；⑤ `SnapshotObstacleLayer`/`UnlockableStaticLayer` 精确时间戳 TF 偶发延迟 10 ms 时直接丢帧冻结障碍。 | BT 改用已有插件 `<CanReusePath>`（仅校验车前 `[0.65 m, 12.0 m]`，彻底免疫车后扰动，冷却 `2.5 s`，关闭后台无效探测 `shortcut_period_s=0.0`）；新增 `KeepActivePathOnTransientPlanFailure` 降级分支（同目标已有路径且非强制恢复时，周期重规划偶发失败**不断开 `FollowPath`**，由 MPPI 丝滑局部绕行）；`RecoveryNode` 提至 `8` 次重试 + `0.4 s` 快速恢复；`failure_tolerance: 0.3 → 0.8 s`；两个 Costmap 图层增加 `fallback_latest_tf` 容错。 |

---

## 二、修改文件清单与算法细节

共修改 **11 个现有文件**、新增 **2 个独立辅助文件**（不覆盖同学原有测试与 V2 行为树）：

| 文件路径 | 修改内容与算法说明 |
|---|---|
| `application/config/lite3_field.yaml` | 新增总开关 `nav_smooth_v3: true`；将 `max_vy` 由 `0.25` 调为 `0.20` 以抑制直行蟹行漂移同时保留侧移绕障能力。 |
| `application/outdoor_navigation/field_profile.py` | 按 `nav_smooth_v3` 分支生成全套 v3 或精确 v2 参数：`NavfnPlanner(use_astar=True)`、`SimpleSmoother(w_data=0.15, w_smooth=0.45)`、MPPI 启用 `LateralDampingCritic + PathAngleCritic`、`batch_size=1600`、`PathFollowCritic.offset_from_furthest=18`、`failure_tolerance=0.8`、局/全膨胀半径 `0.55/0.65 m`、全局代价图脏矩形更新 `always_send_full_costmap=False`。 |
| `application/outdoor_navigation/traversability_25d_core.py` | ① **空间预裁剪**：在计算 3D 距离、车身旋转和 `floor` 之前先用网格边界剔除视野外点云；② **O(N) `np.bincount`** 替代 `np.unique` 排序统计；③ 新增 `obs_hits` 计数与可开关孤立噪点滤波 `despeckle_obstacles=True`（剔除 `0 邻域 && obs_hits < 2` 单帧飞点）；④ 修正车身盒 `body_rear_m=0.50, body_front_m=0.35, body_half_width_m=0.27` 及 `dyn_max_z=0.75`。 |
| `application/outdoor_navigation/local_traversability_25d.py` | 将 `despeckle_obstacles` 及更新后的 `body_*` / `dyn_max_z` 暴露为 ROS 2 运行时参数，便于现场随时微调或关闭。 |
| `application/nav2_field_plugins/footprint_cost_critic.cpp` | 新增 2D 积分图（Summed-Area Table, SAT），在调用 `cos/sin` 和旋转矩形遍历前以 **O(1)（4 次查表）** 精确剔除外接圆/AABB 无障碍区域（**100% 比特级等价**，开关 `use_sat_fast_path`）；用 `map.worldToMap()` 替代裸无符号强转避免越界风险。 |
| `application/nav2_field_plugins/lateral_damping_critic.cpp` | 预分配 `segs_` 成员避免 20 Hz 堆内存分配；新增 `lateral_vel_weight`、`trajectory_point_step` 参数与 `model_dt <= 1e-6` 防除零保护。 |
| `application/nav2_field_plugins/snapshot_obstacle_layer.cpp` | ① 非滚动全局图使用 `marked_indices_` **O(K) 稀疏清除**替代全图 `resetMaps()`（开关 `use_sparse_clear`）；② 同坐标系（`nav_odom == nav_odom`）零 TF 快速路径；③ 精确时间戳 TF 失败时自动回退最新 TF（开关 `fallback_latest_tf`），超时等待由 `50 ms` 缩至 `20 ms`。 |
| `application/nav2_field_plugins/unlockable_static_layer.cpp` | ① 新增同坐标系零 TF 路径与 `fallback_latest_tf` 容错；② 增加时钟微偏移保护 `age_s >= -0.5`；③ 仅在栅格状态真实由 `LETHAL` 变为 `FREE_SPACE` 时才扩大脏矩形边界，避免每周期触发全局 `InflationLayer` 重复膨胀。 |
| `application/nav2_field_plugins/path_policy_bt.cpp` | `CanReusePath` 新增 `skip_start_distance_m` 输入端口与 `goal_changed` 输出端口；支持 `shortcut_period_s <= 0` 关闭后台重规划探测；在 `resetProbe()` 中递增 `probe_seq_` 彻底消除过期异步回调竞争。 |
| `navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid.xml` | 启用 `CanReusePath`（前瞻 `[0.65 m, 12.0 m]`、冷却 `2.5 s`）；新增 `KeepActivePathOnTransientPlanFailure` 防止周期重规划瞬时失败时硬刹车；`RecoveryNode` 提至 `8` 次重试 + `0.4 s` 快速恢复。 |
| `navigation_agent/src/dog_nav_bringup/launch/grid_nav.launch.py` | 新增 `bt_xml` 启动参数，默认加载 v3 `navigate_on_grid.xml`，传 `navigate_on_grid_v2.xml` 可免编译秒切回 v2 行为树。 |
| *(新增)* `navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid_v2.xml` | 同学 v2 原始行为树副本，供 `bt_xml` 参数运行时随时回切。 |
| *(新增)* `tests/test_nav_smooth_v3.py` | 4 项自动化回归测试（噪点滤波/细杆保留/开关、后腿自滤/高叶过滤、`field_profile` v3/v2 切换、BT XML 结构校验）。 |

---

## 三、效率、死锁、死循环与线程安全审查

对全部 11 个修改文件逐行审计结果如下：

1. **死锁 / 锁顺序安全（PASS）**：
   - `SnapshotObstacleLayer` 与 `UnlockableStaticLayer` 严格遵守“**短锁拷贝 `cloud_` 指针 → 释放 `cloud_mutex_` → 无锁执行 TF 查询 → 再加 `*getMutex()` 更新栅格**”的三段式协议，绝不同时持有两把锁，也绝不在持锁期间调用 TF 或 ROS 回调。
   - `FootprintCostCritic`、`LateralDampingCritic`、`DynamicOmniConstraintCritic` 运行在 MPPI 单线程评分回调中，无新增锁。
2. **死循环与有界终止（PASS）**：
   - 所有 C++ 循环均严格由有限数组维度（`batch`、`columns`、`size_x_`、`size_y_`、`marked_indices_.size()`、`active_unlocked_.size()`）或严格递增索引控制；`CanReusePath` 所有 `while` 循环均有 `start_idx + 1 < path.poses.size()` 与 `++idx` 严格单调递增保证。
   - BT 中 `RecoveryNode` 有明确上限 `number_of_retries="8"`，绝不会陷入无限恢复死循环；`KeepActivePathOnTransientPlanFailure` 仅在 `goal_changed == false && has_path == true && force_replan == false` 时触发，若前方真堵死则会由 `FollowPath` 超时进入恢复并置 `force_replan := true`，不会死锁在失效路径上。
3. **冗余判断与零浪费优化（PASS）**：
   - 消除了 `SnapshotObstacleLayer` 在 `local_costmap` 上 20 Hz 的无意义同系 TF 查询和 `global_costmap` 上 6.36M 栅格全图 `memset`。
   - 消除了 `FootprintCostCritic` 在空旷区域对 30,400 个轨迹点逐一调用 `cos/sin` 的开销。
   - 消除了 `UnlockableStaticLayer` 对已解锁栅格每周期重复触发全局膨胀重算的开销。
   - 消除了 `navigate_on_grid.xml` 中无效的 `ClearEntireCostmap` 调用（因 `SnapshotObstacleLayer::isClearable() == false`）。

---

## 四、Jetson Thor 实测验证结果

所有测试均在 Thor 实机编译后运行（`outdoor_nav2_field_plugins`、`outdoor_navigation`、`dog_nav_bringup` 全部零警告编过）：

| 验证项 | 优化前（`nav_v2`） | 优化后（`nav_smooth_v3`） | 结论 |
|---|---:|---:|---|
| 单元测试（同学 6 项 + 新增 4 项） | 6/6 PASS | **10/10 PASS** (`0.49 s`) | 零回归，开关与边界全覆盖 |
| BT XML 解析与端口校验（BTCPP v4） | `v2` 通过 | **`v3` + `v2` 双通过** | 无缺失端口或语法错误 |
| `NavfnPlanner` 80 m 规划（`3303×1926` 真实图幅） | `110.22 ms` (Dijkstra) | **`15.27 ms`** (A\*) | **7.2× 加速** |
| `FootprintCostCritic`（`1600×19=30,400` 姿态，空旷路） | `1.617 ms` | **`0.181 ms`** (SAT) | **8.94× 加速，0/30,400 比特误差** |
| `FootprintCostCritic`（密集碰撞 `8,892` 碰撞姿态） | `2.104 ms` | **`1.438 ms`** (SAT) | **1.46× 加速，0/30,400 比特误差** |
| `SnapshotObstacleLayer` 清除（`6.36M` 全局图） | `0.209 ms` (全图 memset) | **`0.0030 ms`** (稀疏 O(K)) | **70–87× 加速，零缓存抖动** |
| 真实下午 JT128 包 `bag_1.mcap`（50 帧）2.5D 耗时 | `11.71 ms` | **`9.94~11.32 ms`** | 稳定远低于 100 ms (10 Hz) 预算 |
| 真实下午 JT128 包 `bag_1.mcap` 孤立单点噪点 | `29.5` 格/帧 | **`3.4` 格/帧** | **-88.5%**（仅保留真实多击中细杆） |

---

## 五、运行时开关与一键回退指南

### 5.1 运行时免编译开关（推荐现场 A/B 对比）
1. **一键切换全部规划/平滑/膨胀/MPPI 参数**：
   编辑 `/home/zhaolab/outdoor_navigation/application/config/lite3_field.yaml`：
   ```yaml
   nav_smooth_v3: false   # true = v3 流畅直行优化版；false = 同学原版 v2 参数
   ```
   （改完后重新执行 `colcon build --base-paths application --packages-select outdoor_navigation`，仅需 **1.3 秒**，或直接改已安装的 `install/outdoor_navigation/share/outdoor_navigation/config/lite3_field.yaml` 立即生效。）
2. **运行时切换行为树（免编译）**：
   启动 `grid_nav.launch.py` 时加参数切回同学 v2 行为树：
   ```bash
   bt_xml:=/home/zhaolab/outdoor_navigation/navigation_agent/install/dog_nav_bringup/share/dog_nav_bringup/behavior_trees/navigate_on_grid_v2.xml
   ```
3. **细粒度 ROS 参数开关**：
   - `local_traversability_25d`: `despeckle_obstacles`（默认 `true`）、`dyn_max_z`（默认 `0.75`）、`body_rear_m`（默认 `0.50`）
   - `FootprintCostCritic`: `use_sat_fast_path`（默认 `true`）
   - `SnapshotObstacleLayer`: `use_sparse_clear`（默认 `true`）、`fallback_latest_tf`（默认 `true`）
   - `UnlockableStaticLayer`: `fallback_latest_tf`（默认 `true`）

### 5.2 代码级一键完整回退到同学 `nav_v2`（已通过 `--dry-run` 验证）
- **备份目录**：`/home/zhaolab/outdoor_navigation/runs/backup_20261126_nav_v3_before/`
- **独立回退补丁**：`/home/zhaolab/outdoor_navigation/patches/nav_smooth_v3_20261126.patch`

如需完全撤销本次所有改动并还原至同学 03:12 PST 基线：
```bash
cd /home/zhaolab/outdoor_navigation
patch -R -p1 < patches/nav_smooth_v3_20261126.patch
rm -f navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid_v2.xml tests/test_nav_smooth_v3.py
source /opt/ros/jazzy/setup.bash
colcon build --base-paths application/nav2_field_plugins --packages-select outdoor_nav2_field_plugins --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --base-paths application --packages-select outdoor_navigation
cd navigation_agent && colcon build --packages-select dog_nav_bringup
```
