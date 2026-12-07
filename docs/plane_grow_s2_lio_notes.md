# JT128 LIO 预处理方案记录：`je1` 大平面生长 + 坡度地面 + 方案 2 叉积法向低区滤波

> **记录日期**：2026-11-25  
> **运行目录**：`/home/zhaolab/outdoor_navigation`（Jetson Thor ARM64，ROS 2 Jazzy）  
> **当前状态**：已集成到 `third_party/fast_livo` 并完成 Release 编译，**默认关闭（`enabled: false`）**，未改动 `third_party/fast_livo/config/jt128_lio.yaml` 默认配置；已通过 `bash tests/run_jt128_preprocess_equivalence.sh` **12/12 逐比特基线等价校验**。

---

## 一、选定方案与参数（当前基准：**G 组配置，保留 `seed_stride = 3`**）

算法在 `Preprocess::jt128_handler` 中读取全帧原始 JT128 `(x, y, z, ring)`（`128 × 900`）执行，零逐帧堆分配，共 4 个阶段：

1. **Stage 1：高精度多项式 `atan2` 距离图投影**
   - 使用八分象限归约 Hastings 多项式 `fast_atan2_accurate`（实采最大误差 `0.00067° ≪ 0.4°` 栅格宽度，无假空洞，投影耗时从 `std::atan2` 的 `2.49 ms` 降至 `1.75 ms`，纯离线基准 `1.06 ms`）。
2. **Stage 2 & 3：`je1` 2D 大平面区域生长（保留 `seed_stride = 3`）**
   - 稀疏种子扫描：`seed_stride = 3`（实测保留 `3` 而非 `4/5`，以避免损失远处/狭长墙体细节），`5×5` 移位双精度协方差 PCA，要求 `scat < 0.008`、`σ₃ < max(0.010, 0.35 * 0.006 * r)`，按 `λ₃` 升序排序（最平整墙面/路面中心优先发芽）。
   - 迭代显式 BFS（无递归）：**8 邻域 + 仅跳过 1 个空像素**（`jump_empty = true`），在 `N = 20 / 80 / 200` 时校验重拟合（`|n_new · n| > 0.90`）并于 `N = 200` 锁定法向。
   - **纯距离比例容差（无近距下限）**：`tol(r) = 0.006 * r`（`tol_min = 0.0`）。
   - **真实物理立体角面积验收**：$\sum r^2 d\Omega \ge 1.00\text{ m}^2$ 且点数 `>= 20`；失败试探仅写 `seed_tried[]` 不写 `owner[]`。
3. **Stage 4a：按列径向坡度地面追踪（`GroundSlope`，无平地硬假设）**
   - 扫描 `ring 0..10`（900 列），在水平平滑起步后沿列向上追踪，满足局部坡度 `|Δz| / Δr_xy <= 0.22`（~`12.4°`）且同线水平连续即标为地面，经 `±2` 列 `>= 3` 点平滑清理；耗时仅 **`0.03 ms`**。
4. **Stage 4b：低区叉积法向连续性曲面生长（`Scheme 2 med`，`z <= 2.0 m`）**
   - 覆盖 `z <= 2.0 m` 全部有效点，且将 `je1` 已命中平面格作为**已确认法向支撑（`norm_valid = 2`）**参与邻域计算与边界连接，保留汽车曲面、树干、立柱，过滤自行车与灌木等破碎点。
   - 参数：`s2_quad_cos = 0.82`（4 象限叉积法向一致性）、`s2_grow_cos = 0.90`（8 邻域法向连续性）、`s2_min_area = 0.15 m²`、`s2_min_pts = 12`（树干条带保护：`Δz >= 0.65 m, xy <= 0.65 m, coh >= 0.50`）。
5. **下游 LIO 实测配套参数（仅测试时通过 CLI 覆盖，未改默认 YAML）**
   - `preprocess.high_crop_enabled = false`
   - `preprocess.adaptive_target_points_per_second = 45000.0`（默认 `60000.0`）
   - `lio.max_iterations = 3`
   - `lio.max_points_num = 30`（默认 `50`）

---

## 二、代码改动位置与可复现测试命令

### 代码文件（均在 `third_party/fast_livo/`）
- 新增：`include/plane_grow_filter.h`、`src/plane_grow_filter.cpp`
- 接入：`CMakeLists.txt`、`include/preprocess.h`、`src/preprocess.cpp`、`src/LIVMapper.cpp`
- 隔离性：独立于 `foliage_filter`，默认 `preprocess.plane_grow_z2.enabled = false`；默认关闭路径逐比特等价于原基线。

### 测试启动参数（不改 YAML）
```bash
install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args \
  --params-file third_party/fast_livo/config/jt128_lio.yaml \
  -p preprocess.high_crop_enabled:=false \
  -p preprocess.foliage_filter.enabled:=false \
  -p preprocess.adaptive_target_points_per_second:=45000.0 \
  -p preprocess.plane_grow_z2.enabled:=true \
  -p preprocess.plane_grow_z2.tol_rel:=0.006 \
  -p preprocess.plane_grow_z2.min_area_m2:=1.00 \
  -p preprocess.plane_grow_z2.min_plane_pts:=20 \
  -p preprocess.plane_grow_z2.z_keep_below:=2.0 \
  -p preprocess.plane_grow_z2.jump_empty:=true \
  -p preprocess.plane_grow_z2.low_zone_mode:=2 \
  -p preprocess.plane_grow_z2.s2_quad_cos:=0.82 \
  -p preprocess.plane_grow_z2.s2_grow_cos:=0.90 \
  -p preprocess.plane_grow_z2.s2_min_area:=0.15 \
  -p preprocess.plane_grow_z2.s2_min_pts:=12 \
  -p preprocess.plane_grow_z2.log_stats:=true \
  -p lio.max_iterations:=3 \
  -p lio.max_points_num:=30
```

---

## 三、720 s 1× LIO-only 实测对照（`20261113_104031_698724_outdoor_walk`，7,153 帧）

| 组别 | 配置 | LIO 帧耗时 均值 / P95 / >50ms | 预处理耗时 | VG `leaf` | 有效特征 / 残差 | 两圈重访 `\|ΔZ\|` 均值 / 中位 / P95 / 最大 | 峰值 RSS | Thor 输出目录 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **D（现役基线）** | s4 / 60k / 50 + 高处裁剪 | 27.7 / 31.9 ms / 0.01% | — | 0.187 m | 3,949 / 3.11 cm | 2.02 / 2.09 / 4.55 / 4.76 m | 1,283 MiB | `tests/output/raw_720_20261113/lio_iter3_stride4_60k_crop_z10_a30` |
| **E** | `je1 + z≤2m` / 60k / 50 | 41.2 / 49.9 ms / 4.96% | 6.26 ms | 0.197 m | 4,644 / 2.93 cm | 0.22 / 0.05 / 1.14 / 1.46 m | 1,052 MiB | `tests/output/raw720_lio_je1_z2_20261125` |
| **F** | `je1 + Gnd + 方案2适中` / 60k / 50 | 34.2 / 42.8 ms / 0.87% | 8.59 ms | 0.153 m | 4,649 / 2.82 cm | 0.20 / 0.04 / 1.12 / 1.42 m | 951 MiB | `tests/output/raw720_lio_s2_med_20261125` |
| **G（当前选定）** | **`je1 + Gnd + 方案2适中` / 45k / 30 + 多项式 `atan2`** | **29.7 / 35.9 ms / 0.03%** | **8.45 ms** (`proj 1.75`) | **0.208 m** | **3,585 / 3.07 cm** | **0.19 / 0.07 / 0.84 / 1.00 m** | **736 MiB** | `tests/output/raw720_lio_s2_fast_20261125` |

- **离线 `seed_stride` 消融记录**（7 帧单线程基准，目录 `logs/lio_crop_viz_20261124/`）：`ss3 = 6.51 ms`（保留细节最全，当前采用），`ss4 = 5.21 ms`（`All_IoU 89.0%`），`ss5 = 4.71 ms`（`All_IoU 88.3%`），`ss6 = 4.23 ms`（远墙明显跌落）。

---

## 四、后续待办方向

1. **全栈在线建图验证**：在 RTAB-Map + SegFormer + RGB-D 全栈并发负载下复测 G 组实机帧耗时与建图/定位表现（重点观察 Thor 动态降频态下是否稳定 `< 100 ms`）。
2. **预处理并行加速（按需）**：若全栈并发下需进一步压低 `8.45 ms` 预处理，可在保持 `seed_stride = 3` 不变的前提下，对 Stage 1 投影、Stage 2 稀疏种子和 Stage 4 叉积法向加 OpenMP 4 线程并行（零结果变化，预计降至 `~3.5–4.0 ms`）。
3. **下游障碍栅格边界确认**：确认过滤掉自行车/灌木后的点云是仅用于 LIO 配准，还是与下游局部避障栅格共用（若共用需确认双目深度是否足够覆盖近处灌木与自行车）。

---

## 五、2026-11-25 零增核无损提速优化（目标 `< 30 ms`）

在**不增加任何 CPU 核心/线程数**（保持 `OMP_NUM_THREADS=4`、`plane_grow_filter` 纯单线程）、**不改动 `seed_stride = 3` 与保留点逻辑**、**不改动默认 `jt128_lio.yaml`** 的前提下，针对全链路热点实施了纯代码效率优化：

### 5.1 优化清单（均在 `third_party/fast_livo/`）
1. **`src/voxel_map.cpp` / `include/voxel_map.h`（核心提速项）**：
   - **去全局互斥锁**：`BuildResidualListOMP` 中将 `useful_ptpl_` 由位打包 `vector<bool>` 改为 `vector<uint8_t>`，移除 `std::mutex mylock`（消除每帧 ~13,500 次线程锁竞争）。
   - **零拷贝轻量残差匹配**：`build_single_residual` 与 `BuildResidualListOMP` 改为传递 24B `ResidualMatch`（仅存 `const VoxelPlane*` 指针与残差），消除每点两次 456B `PointToPlane`（含 288B `plane_var_`）结构体拷贝；跳过 `near_position == position` 的冗余二次查找；距离/方差检验改为平方比较，单匹配点跳过 `sqrt`/`log`/`exp`。
   - **状态估计预计算与寄存器直接累积**：将依赖 `state_propagat` 的 `point_imu`、`point_world_prop`、`var_prop` 提到 3 次迭代循环外只算一次；融合 `TransformLidar` 至 `pv_list_` 更新循环；取消 `Hsub / Hsub_T_R_inv` 大矩阵读写与稠密乘法，改在寄存器中直接累积 `6×6` 对称上三角正规方程与 `HTz`，并引入对称二次型内联计算（`symQuad3`/`symQuad6`）。
   - **精确闭式 `calcBodyCov` 恒等式**：用 $\Sigma = r^2\sin^2(\delta) I + (\sigma_r^2 - r^2\sin^2(\delta)) d d^T$ 替代逐点 `sin/pow/3次normalize/矩阵连乘`（数学等价至 `1e-16`）。
   - **建图加速与防 Rehash 尖峰**：`init_plane` 改用 `const auto &pv` + 闭式 `computeDirect` 特征求解 + 代数因式分解 `J·var·J^T`；`VOXEL_LOCATION` 哈希去掉两次 64 位取模 `% 1e10` 改用乘法异或位哈希；`VoxelOctoTree` 侵入式保存 `lru_it_` 消除每点 `lru_index_` 哈希查找，构造时预留 `lru_capacity + 8192` 桶防止建图期 rehash 尖峰。
2. **`src/plane_grow_filter.cpp` / `include/plane_grow_filter.h`（单线程提速）**：
   - Stage 1 仅对地面线束（`ring <= gnd_max_ring`）计算 `rxy` 开方，记录 `max_low_row` 缩小低区扫描范围；
   - Stage 2 采用中心移位 `float32` 5×5 协方差 + 闭式 Cardano 仅特征值快筛（约 80% 树冠窗口直接淘汰，仅对通过种子求法向）；
   - Stage 3/4b BFS 队列携带 `(cell, r, c)` 消除全部 `cell / 900` 整数除法，内列跳过 `wrap_col` 取模，展开 `jump_empty` 路径，Scheme 2 法向计算改纯标量运算。
   - 7 帧离线对照：均值 `6.70 ms → 5.31 ms`（`-20.7%`），点对点保留 **IoU = `99.81%`**。
3. **`src/LIVMapper.cpp`**：
   - 将 `UpdateVoxelMap` 前的 `R_ext` 旋转协方差项提到循环外；将 `RGBpointBodyToWorld` 与 `body_cloud` 坐标变换合并为单遍循环。

### 5.2 180 s 1× 实机回放对照（相同源时间窗，1,797 帧，`OMP_NUM_THREADS=4`）

| 阶段 | 优化前 Group G（均值 / P95） | 优化后（均值 / P95） | 变化 |
| :--- | :---: | :---: | :---: |
| `PLANE_GROW_Z2`（预处理） | 8.51 / 10.80 ms | **7.41 / 9.57 ms** | **-13.0%** |
| `LIO icp_ms` | 20.66 / 25.60 ms | **10.64 / 19.62 ms** | **-48.5%** |
| `LIO map_ms` | 6.11 / 10.91 ms | **4.45 / 8.44 ms** | **-27.0%** |
| `LIO total_ms` | 29.25 / 38.60 ms | **17.82 / 30.47 ms** | **-39.1%** |
| **总计（预处理 + LIO）** | **37.76 / 44.77 ms** | **25.23 / 35.62 ms** | **-33.2%** |
| 进程 CPU 占用（`%CPU`） | 115% | **87.4%** | **-24.0%（反降核耗）** |

- **等价性与精度校验**：
  - `bash tests/run_jt128_preprocess_equivalence.sh`：**12/12 逐比特通过**；
  - 180 s 连续室外步行轨迹（1,797 帧）与 Group G 对比：3D 位姿均差 `12.1 cm`（行进 >150 m，约 `0.08%`），`|ΔZ|` 均差 `9.1 cm`；
  - 输出目录：`tests/output/perf_opt_30ms_90s_20261125`。

### 5.3 溯源补丁与一键回退
- 独立补丁：`patches/fast_livo_perf_opt_30ms.patch`（已通过 `patch --dry-run -R -p1` 校验）。
- 回退命令：
  ```bash
  cd /home/zhaolab/outdoor_navigation/third_party/fast_livo
  patch -R -p1 < /home/zhaolab/outdoor_navigation/patches/fast_livo_perf_opt_30ms.patch
  cd /home/zhaolab/outdoor_navigation
  colcon build --base-paths third_party/fast_livo --packages-select fast_livo     --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  ```

---

## 2026-11-25 更新：已设为 `jt128_lio.yaml` 默认配置（叠加 `< 30 ms` 性能优化）

- 生效路径：
  - `third_party/fast_livo/config/jt128_lio.yaml`（`application/web_console/console_session.launch.py`、`application/launch/system.launch.py`、`application/launch/point_goal_inputs.launch.py` 共享读取）
  - `install/fast_livo/share/fast_livo/config/jt128_lio.yaml`（已同步一致）
- 相比旧默认（`stride 4 + high_crop + 60k/s + max_points_num=50`）的改动：
  - `preprocess.high_crop_enabled: true -> false`
  - `preprocess.adaptive_target_points_per_second: 60000.0 -> 45000.0`
  - 新增并开启 `preprocess.plane_grow_z2`（`enabled: true`, `low_zone_mode: 2`, `tol_rel: 0.006`, `min_area_m2: 1.00`, `min_plane_pts: 20`, `z_keep_below: 2.0`, `jump_empty: true`, `s2_quad_cos: 0.82`, `s2_grow_cos: 0.90`, `s2_min_area: 0.15`, `s2_min_pts: 12`, `stride: 1`, `log_stats: true`；C++ 保持 `seed_stride = 3`）
  - `lio.max_points_num: 50 -> 30`
  - 配套已编译 `< 30 ms` 性能优化版 `install/fast_livo/lib/fast_livo/fastlivo_mapping`（回退补丁 `patches/fast_livo_perf_opt_30ms.patch`）
- 720 s 1× 实测验证（`tests/output/raw720_lio_g_opt30ms_20261125`）：
  - `LIO_FRAME`: **17.76 ms**（P95 24.59 ms，Max 39.25 ms，`>50ms = 0`）
  - `PLANE_GROW_Z2`: **7.50 ms**；总计 **25.26 ms**，CPU `94.2%`，末尾 RSS `735 MiB`
  - 两圈重访高度漂移 `|ΔZ|`：mean `0.13 m` / p50 `0.09 m` / p95 `0.29 m` / max `0.35 m`
- 注意：`/lio/cloud_deskewed` 输出的即是 `plane_grow_z2` 去畸变后点云，RTAB-Map 建图与重定位均使用此话题；请用新建地图测试重定位，勿混用旧版 `stride 4 + high_crop` 数据库。
