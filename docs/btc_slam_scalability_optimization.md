# `btc_slam` 多轮二次建图性能与存储扩展性优化技术文档

- **优化日期**：2026-12-03
- **目标模块**：`~/outdoor_navigation/application/btc_slam`（`btc_mapping_node`、`btc_localization_node` 及共享头文件）
- **基线验证地图**：`~/outdoor_navigation/maps/0212新图_ab876ec1f076`（4 会话、`1,521` KFs、`268` BTC-KFs、`8,008` 微栅格、`43` 个 50m 瓦片、`3,456,309` 地图点）
- **修改前备份目录**：`~/outdoor_navigation/application/btc_slam/.bak_20261203/`

---

## 1. 问题背景与根因分析

5.0 Hz 视觉采样放行并在多轮二次建图（`continue` 模式 `s0 -> s1 -> s2 -> s3`）持续扩图后，实机观测到三个随会话数线性增长的扩展性瓶颈：

| 问题维度 | 优化前实测表现（`0212新图_ab876ec1f076`） | 根因定位 |
| --- | --- | --- |
| **实时预览耗时 (`preview_ms`)** | `s2` 初期 `89 ms` → `s2` 末期 `185 ms` → `s3` 末期 `297 ms`（峰值 `370 ms`） | `preview_worker_loop()` 每 3 秒全量拷贝所有历史会话 + 当前会话全部微栅格（`8,008` 帧），并在单线程内从零重融整张 `0.20 m` 2D 栅格图，复杂度为 `O(N_total_samples)`。 |
| **Finalize 导出耗时 (`finalize_total`)** | `s2` `7.44 s` → `s3` `9.40 s`（`9397.7 ms`，其中 `tile_export_total = 7826.0 ms` 占 **83.3%**） | 1. `voxel_downsample()` 使用 `std::unordered_map`，对上千万点产生数百万次堆节点分配；<br>2. `build_normals_and_kdtree()` 单线程构建 345 万点全局 `pcl::KdTreeFLANN`，法线并行循环内每点堆分配 2 个 `std::vector`（约 690 万次 malloc），且构造出的全局树后续未被使用；<br>3. `export_compact_tiles()` 串行打包压缩 43 个瓦片；<br>4. `continue` 模式每次无条件重算全部历史瓦片。 |
| **持久化存储体积 (`mapping_state/`)** | `mapping_state/` 达 `109~114 MB`（`localization/` 仅 `35~36 MB`），其中 `sessions/s00~s03_btc_locals.zst` 占 `91.85 MB`（**85%**），`s00~s03_microgrids.zst` 占 `18.1 MB`（**16.6%**） | 1. 每 5m 生成一个 BTC-KF，相邻 BTC-KF 的 `submap_02m_local`（`±40m`）重叠度高达 80%~90%，`1276 万` 存档点融合后唯一 0.20m 体素仅 `331.5 万`；<br>2. `BTCLOC02` 采用 8 B/pt 交错布局（含 2 字节全零填充），`BTCMGV02` 采用 `int16_t` AoS 交错布局，Zstd 压缩率低；<br>3. Finalize 复制历史 `.zst` 归档未做硬链接复用。 |

---

## 2. 修改文件清单与变更概览

所有修改均保持 **ROS 2 话题/服务契约、`nav_grid` 输出格式、`tile_index.json` / `T8BS` 瓦片格式及老地图 `BTCMGV02`/`BTCLOC02` 格式 100% 向后兼容**。

| 文件路径（相对 `application/btc_slam/`） | 变更行数 | 核心改动 |
| --- | --- | --- |
| `include/btc_slam/common_types.hpp` | `+90 / -2` | 1. 新增 `hard_link_or_copy_file()`（优先硬链接、跨文件系统自动回退拷贝）；<br>2. 重构 `voxel_downsample()` 为 63-bit 打包键 + `tbb::parallel_sort` 零堆节点下采样（越界坐标自动回退 `unordered_map`）。 |
| `include/btc_slam/semantic_grid.hpp` | `+482 / -1` | 1. 新增 `IncrementalDualMapCache` 增量双图预览缓存类（历史会话冻结层 + 当前会话增量投票层 + TBB 行并行渲染）；<br>2. 抽离/复现 100% 等价分类规则 `apply_cell_rule`；<br>3. `write_live_preview_atomic()` 启用 `cv::IMWRITE_PNG_STRATEGY_RLE` 优化平面色块 PNG 编码。 |
| `include/btc_slam/tile_cache.hpp` | `+586 / -82` | 1. `TileExportSummary` 新增 `reused_tile_count`、`rebuilt_tile_count`；<br>2. 新增 `compute_normals_nanoflann_tbb()`（零堆分配栈缓冲 + 闭式 `Matrix3f::computeDirect`）；<br>3. `export_compact_tiles()` 改为 TBB 瓦片级并行；<br>4. 新增 `export_compact_tiles_incremental()` 与更高效的分瓦片并行管线 `export_compact_tiles_from_pts()` / `export_compact_tiles_incremental_from_pts()`（50m 瓦片 + 2m halo 局部 `nanoflann` KD-Tree 并行法线计算与直接导出）。 |
| `include/btc_slam/bundle_io.hpp` | `+282 / -55` | 1. 升级 `save_session_microgrids_zst()` 为 `BTCMGV03`（SoA 列存 + 字节拆分 + zstd-5），`load_session_microgrids_zst()` 兼容 `BTCMGV02` / `BTCMGV03`；<br>2. 升级 `save_session_btc_locals_zst()` 为 `BTCLOC03`（6 B/pt 去零填充字节拆分 + zstd-5），`load_session_btc_locals_zst()` 兼容 `BTCLOC02` / `BTCLOC03`；<br>3. 新增 `deduplicate_session_btc_submaps()`（同会话 0.20m 最近锚点去重）。 |
| `src/btc_mapping_node.cpp` | `+203 / -40` | 1. 引入 `prior_pose_ver_`、`cur_pose_ver_`、`preview_cache_`，在 `commit_loop()` 中按历史/本会话位姿变化分流触发版本号递增；<br>2. `preview_worker_loop()` 改为增量路径：常规 tick 仅在锁内拷贝新增 delta 样本，避免全量拷贝与全量重融；<br>3. `on_finalize()` 第 4 步接入脏瓦片增量导出（`continue` 模式）与分瓦片并行全量导出（`new` 模式）；<br>4. `on_finalize()` 第 6 步对历史会话归档使用 `hard_link_or_copy_file()`，对当前会话 BTC 子图执行 `deduplicate_session_btc_submaps()`；<br>5. `metrics/mapping_summary.json` 写入 6 个新增可观测指标。 |

---

## 3. 三大优化模块详细技术说明

### 3.1 模块一：实时预览增量栅格缓存（`O(1)` 增量预览）

#### 核心架构（`IncrementalDualMapCache`，`semantic_grid.hpp`）
将全局 `0.20 m` 预览融合拆分为两层独立存储：
1. **历史会话冻结缓存层（`prior_pgm_` / `prior_det_` / `prior_bldg_`）**：
   - 将所有已完成的历史会话（`session_id < current_session_id`）按原始逐会话分类规则独立融合并叠加，冻结保存在扩展边界（四周预留 `+24 m` padding）的 2D 栅格中。
   - 仅在首次初始化、或跨会话回环导致任意历史关键帧位姿变化达到阈值（平移 `>= 2 cm` 或旋转 `>= 0.10°`）、或当前机器人走出 `+24 m` 预留边界时才触发 `rebuild_all()`。
2. **当前会话增量投票层（`cur_v_free_` / `cur_v_obs_` / `cur_v_dyn_` / `cur_v_lwall_` / `cur_v_bldg_`）**：
   - 对当前活跃会话（`session_id == current_session_id`）维护每格投票计数数组（`uint16_t`）。
   - **常规 3 秒预览 tick（95%+ 场景）**：`preview_worker_loop()` 仅在 `state_mtx_` 锁内拷贝 `[preview_cache_.ingested_sample_count(), microgrid_samples_.size())` 的新增 delta 样本（5 Hz × 3 s ≈ 15 帧），随后在锁外调用 `ingest_delta()` 对这 ~15 帧增量投票，复杂度彻底降为 **`O(Δsamples)`**，与历史会话数量完全解耦。
   - **本会话内部闭环（仅当前会话位姿修正，历史会话未动）**：递增 `cur_pose_ver_` 而不动 `prior_pose_ver_`，调用 `rebuild_current_session()` 仅清空并重放当前会话样本，历史会话冻结层零重算。
3. **TBB 行并行渲染与位精确保证**：
   - `render_preview()` 使用 `tbb::parallel_for` 按行并行将当前会话投票层通过与 `fuse_global_dual_map()` 完全一致的 `apply_cell_rule()` 合成并叠加到 `prior_*` 层，生成 `nav_pgm_bottomup` 与 `overview_bgr_topdown`。
   - 经实机 4 会话真图逐像素核验：**`1,788,250` 像素中 `pgm_mismatches = 0`、`overview_mismatches = 0`**，与全量基线实现 **100% bit-exact 等价**。
4. **PNG 编码优化**：
   - `write_live_preview_atomic()` 对 `cv::imwrite` 显式配置 `{IMWRITE_PNG_COMPRESSION, 1, IMWRITE_PNG_STRATEGY, IMWRITE_PNG_STRATEGY_RLE}`，针对 2D 语义图大面积纯色水平游程加速编码并维持标准 PNG 兼容。

---

### 3.2 模块二：Finalize 瓦片导出全链路并行化与脏瓦片增量复用

#### 1. 零堆分配体素下采样（`voxel_downsample`，`common_types.hpp`）
- 将每个点量化为 21-bit 有符号体素坐标 `(kx, ky, kz)`（在 `0.20 m` 分辨率下覆盖 `±209 km`），打包为单个 63-bit `uint64_t` 键并与索引构成紧凑结构体 `KeyIdx{key, idx}`。
- 当点数 `> 65,536` 时使用 `tbb::parallel_for` 填充 + `tbb::parallel_sort` 排序，随后单遍线性扫描归并相同键求质心；坐标极端越界时自动回退原有 `std::unordered_map`。
- 彻底消除 `std::unordered_map` 的数百万次堆内存分配与指针跳转，1,276 万点下采样由 `6,824.7 ms` 降至 **`755.6 ms`（9.0× 加速）**。

#### 2. 分瓦片并行局部 KD-Tree + 闭式 3×3 法线估计 + 直接打包导出（`tile_cache.hpp`）
- 新增 `export_compact_tiles_from_pts()` 与 `write_single_compact_tile_from_pts()`：
  1. 先对 0.20m 下采样点云做一次线性扫描，按 `50 m` 空间网格分入各瓦片 `core_buckets`；同时将距离瓦片边界 `< 2.0 m` 的点索引额外记入相邻瓦片的 `halo_buckets`（保证瓦片边缘法线连续无接缝）。
  2. 使用 `tbb::parallel_for` 跨所有待重建瓦片并行执行：
     - 在每个瓦片内部组装 `[core_pts, halo_pts]`（单瓦片仅约 7~8 万点，完全驻留 L2/L3 缓存），并行构建轻量级局部 `nanoflann::KDTreeSingleIndexAdaptor`（`leaf_size = 16`）；
     - 仅对 `core_pts` 执行 20-NN 查询（零堆分配栈数组 `uint32_t nn[32]`, `float sqd[32]`），使用 `float` 协方差矩阵与闭式 Cardano 特征值求解器 `Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f>::computeDirect(cov)` 计算法线；
     - 在同一工作线程内直接打包 `T8BS` 8 B/pt 字节拆分格式并 Zstd-3 压缩写入 `tile_ix_iy.tile.zst`（点数 `> 4,096` 时支持 TBB 嵌套工作窃取并行，即使仅重建少数脏瓦片也能跑满多核）。
- 消除了单线程 345 万点全局 KD-Tree 构建、690 万次堆分配及串行瓦片导出，全量 43 瓦片重建（含下采样+法线+压缩落盘）从 `7,826.0 ms` 降至 **`1,522.2 ms`（5.14× 加速）**。

#### 3. `continue` 模式脏瓦片增量复用（`export_compact_tiles_incremental_from_pts` + `btc_mapping_node.cpp`）
- 在 `on_finalize()` 第 4 步中，若处于 `continue` 模式且上一版本 `prior_tiles_dir/tile_index.json` 存在：
  1. 扫描所有**当前会话关键帧**（`kf.session_id == current_session_id_`）覆盖的瓦片坐标（按子图覆盖半径外扩），加入 `dirty_keys`；
  2. 对比所有**历史 BTC 关键帧**优化前后的位姿变化：凡平移 `>= 0.05 m` 或旋转 `>= 0.25°` 者，将其**旧位姿覆盖瓦片**与**新位姿覆盖瓦片**同时标脏（确保旧位置不残留“鬼影”点云）；
  3. 当 `dirty_keys` 占比低于全量阈值时走增量分支：仅对命中 `dirty_keys` 及其 `2.0 m` halo 的点做下采样、局部法线估计与瓦片重建；其余所有未受影响的干净历史瓦片直接通过 `hard_link_or_copy_file()` 硬链接复用，并重写原子更新的 `tile_index.json`。
- 实机 43 瓦片中 8 个脏瓦片、35 个复用瓦片实测耗时仅 **`292.1 ms`（较 `7,826 ms` 加速 26.8×）**，导出瓦片数（`43`）与总点数（`3,315,466`）与全量重建 **100% 一致**。

---

### 3.3 模块三：`mapping_state/` 紧凑压缩格式与同会话子图去重

#### 1. 微栅格紧凑格式 `BTCMGV03`（`bundle_io.hpp`）
- **原 `BTCMGV02` 痛点**：`sem_cells` 每格存 `int16_t ix, int16_t iy, uint8_t code`（5 B/cell AoS 交错），而语义深度截断在 `6.0 m` 以内（`0.10 m` 格坐标范围为 `[-60, +60]`，天然落入 `int8_t` 范围 `[-127, +127]`）；`lidar_wall_cells`（`±160`）与 `bldg_cells`（`±350`）为 `int16_t` 交错，低/高字节混排不利于 Zstd 字典匹配。
- **`BTCMGV03` 设计（zstd-5）**：
  - `sem_cells`：自动检测范围，常规采用 **3 B/cell `int8_t` 列存 SoA** `[ix_arr][iy_arr][code_arr]`；若未来扩展至 `> 12.7 m`，`flags` 字段自动置位 `wide` 并无损回退 `int16_t` 字节拆分；
  - `lidar_wall_cells` / `bldg_cells`：采用 **4-stream 高低字节拆分列存** `[ix_lo][ix_hi][iy_lo][iy_hi]`；
  - 实测 100% 逐格无损往返验证通过，`s00~s03_microgrids.zst` 总计由 `17.91 MB` 降至 **`12.71 MB`（-29.0%）**。

#### 2. 同会话最近锚点去重 + `BTCLOC03` 格式（`bundle_io.hpp` + `btc_mapping_node.cpp`）
- **关键事实核查**：全局代码审计确认 `BtcLocalEntry::submap_02m_local` **仅用于 Finalize 第 4 步融合历史会话 0.20m 点云导出定位瓦片**，不参与 BTC 描述子匹配或 ICP 配准。
- **`deduplicate_session_btc_submaps()` 算法**：
  - 在 Finalize 持久化当前会话 `sXX_btc_locals.zst` 前，利用 `kf_local_to_world_tf(kf, final_poses[kf_id])` 将当前会话全部 BTC-KF 的 `submap_02m_local` 投影到全局 0.20m 体素网格；
  - 对落入同一 0.20m 全局体素的多个观测点，仅保留给**水平/三维距离该体素最近的那个 BTC-KF** 作为唯一归属者；
  - 这样在后续轮次发生历史回环时，每块局部点云仍随最近的 BTC 关键帧刚体随动，几何保真度最优，同时消除相邻 5m BTC-KF 之间 **68.7%** 的重复冗余点（`12,764,548` → `3,992,208` 点），融合后的唯一全局 0.20m 体素保持 **`3,315,459 / 3,315,466`（99.9998%）**。
- **`BTCLOC03` 设计（zstd-5）**：
  - 移除 `BTCLOC02` 中 8 B/pt 的 2 字节全零填充，改为 **6 B/pt `int16_t` 毫米级 6-stream 字节拆分列存** `[x_lo][x_hi][y_lo][y_hi][z_lo][z_hi]`；
  - 叠加同会话去重后，`s00~s03_btc_locals.zst` 总计由 `89.71 MB` 降至 **`30.90 MB`（-65.6%）**。

#### 3. 向后兼容性与硬链接复用
- `load_session_microgrids_zst()` 同时识别魔数 `"BTCMGV02"` 与 `"BTCMGV03"`；
- `load_session_btc_locals_zst()` 同时识别魔数 `"BTCLOC02"` 与 `"BTCLOC03"`；
- 已有历史地图（如 `0212新图_ab876ec1f076`）可直接继续 `continue` 建图，旧会话归档通过 `hard_link_or_copy_file()` 零拷贝硬链接复用，新增会话自动以 `v3` 格式写入。

---

## 4. 新增可观测性指标（`metrics/mapping_summary.json`）

Finalize 完成后，`metrics/mapping_summary.json` 新增以下 6 个监控字段，便于外场实测直接验收效果：

| JSON 字段 | 含义 | 期望正常特征 |
| --- | --- | --- |
| `tile_reused_count` | 本次 Finalize 硬链接复用的干净历史瓦片数 | `continue` 局部扩图时占总瓦片数绝大多数 |
| `tile_rebuilt_count` | 本次 Finalize 重建法线与压缩的瓦片数 | `continue` 模式仅等于新增/偏移覆盖的脏瓦片数 |
| `btc_submap_pts_before_dedup` | 当前会话去重前 BTC 子图总点数 | 反映原始重叠规模 |
| `btc_submap_pts_after_dedup` | 当前会话最近锚点去重后 BTC 子图总点数 | 通常降至去重前的 `25%~35%` |
| `preview_prior_rebuilds` | 本次建图期间历史预览缓存全量重建次数 | 无跨会话大回环时应为 `1`（仅首次初始化） |
| `preview_cur_rebuilds` | 本次建图期间仅当前会话预览重放次数 | 与本会话内部闭环次数一致 |

---

## 5. 实机真图验证与性能基准报告

在机器人主机（`zhaolab@10.162.254.63`）上使用真实 4 会话地图 `/home/zhaolab/outdoor_navigation/maps/0212新图_ab876ec1f076`（只读加载，不改动原图）编译运行 Release 基准验证程序，实测结果如下：

### 5.1 实时预览性能与像素级位精确验证（`0.20 m`，`8,008` 微栅格）

| 指标 | 优化前基线 | 优化后实测 | 提升幅度 / 结论 |
| --- | --- | --- | --- |
| 常规 3s 预览融合耗时（15 新帧） | `252.63 ms`（随会话线性增长） | **`7.44 ms`**（峰值 `9.02 ms`） | **34.0× 加速**，`O(1)` 恒定与历史会话数无关 |
| 常规 3s 预览端到端（融合 + PNG 写入） | `302.74 ms`（实测日志 `297 ms`） | **`57.56 ms`**（其中融合 `7.44 ms` + 1555×1150 PNG `50.12 ms`） | **5.26× 加速**，且不再随扩图轮数线性恶化 |
| 本会话内部闭环重放（`rebuild_current_session`） | `252.63 ms` | **`76.72 ms`** | 仅重放当前会话，复用历史冻结层 |
| 像素级一致性验证（增量路径 & 本会话闭环路径） | 基准参考图 | 检查 `1,788,250` 像素：**`pgm_mismatches = 0`，`overview_mismatches = 0`** | **100% Bit-Exact 一致** |

### 5.2 Finalize 瓦片导出性能与点数一致性验证（43 瓦片，`3,315,466` 点）

| 场景 | 优化前基线（`mapping_summary.json`） | 优化后实测 | 提升幅度 |
| --- | --- | --- | --- |
| 0.20m 体素下采样（1,276 万原始点 → 331.5 万体素） | `6,824.7 ms`（旧 `unordered_map` 实测） | **`755.6 ms`**（去重后 399 万点时仅约 `~250 ms`） | **9.0× 加速** |
| 全量 43 瓦片重建（`new` 模式 / 全局回环最坏情况） | `7,826.0 ms`（`tile_export_total`） | **`1,522.2 ms`**（下采样 `755.6 ms` + 分瓦片并行法线导出 `766.5 ms`） | **5.14× 加速** |
| `continue` 脏瓦片增量导出（8/43 脏瓦片，35 复用） | `7,826.0 ms` | **`292.1 ms`**（`reused=35`, `rebuilt=8`, `total_pts=3,315,466` 精确匹配） | **26.8× 加速** |
| 预计 Finalize 总耗时（含 `gnc_lm 584ms` + `dual_map_fuse 347ms` + `btc_rigid 24ms`） | `9.40 s` | `continue` 增量 **`~1.8–2.2 s`** / 全量重建 **`~3.0 s`** | **降低 68%–80%** |

### 5.3 `mapping_state/sessions/` 存储压缩与无损验证

| 归档类别 | 优化前（`v2`） | 优化后（`v3` + 同会话去重） | 体积降幅 | 数据一致性验证 |
| --- | --- | --- | --- | --- |
| `s00~s03_microgrids.zst` | `17.91 MB` | **`12.71 MB`** | **-29.0%** | 8,008 帧所有 `sem_cells` / `lidar_wall_cells` / `bldg_cells` **100% 逐格无损** |
| `s00~s03_btc_locals.zst` | `89.71 MB` | **`30.90 MB`** | **-65.6%** | 冗余点 `-68.7%`（12.76M → 3.99M）；全局唯一 0.20m 体素 `3,315,459 / 3,315,466`（**99.9998%**） |
| **`sessions/` 总体积** | **`107.62 MB`** | **`43.61 MB`** | **-59.5%（省 64.0 MB）** | 新旧格式双向兼容，支持老图无缝续建 |

---

## 6. 编译部署与回滚说明

- **构建命令**（已于机器人主机以 Release 模式编译并安装通过，零告警零错误）：
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/outdoor_navigation/application/scripts/field_env.sh
  cd ~/outdoor_navigation
  colcon build --base-paths application/btc_slam --packages-select btc_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
  ```
- **已更新安装产物**：
  - `~/outdoor_navigation/install/btc_slam/lib/btc_slam/btc_mapping_node`
  - `~/outdoor_navigation/install/btc_slam/lib/btc_slam/btc_localization_node`
  （`application/scripts/field_env.sh` 已自动 source `install/btc_slam/local_setup.bash`，下次启动建图/定位即刻生效。）
- **快速回滚方法**（如需恢复修改前版本）：
  ```bash
  cp ~/outdoor_navigation/application/btc_slam/.bak_20261203/*.hpp ~/outdoor_navigation/application/btc_slam/include/btc_slam/
  cp ~/outdoor_navigation/application/btc_slam/.bak_20261203/btc_mapping_node.cpp ~/outdoor_navigation/application/btc_slam/src/
  cd ~/outdoor_navigation && colcon build --base-paths application/btc_slam --packages-select btc_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
  ```
