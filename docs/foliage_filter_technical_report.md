# JT128 点云去树叶优化：技术方案与代码改动清单

> **主工作区**：`/home/zhaolab/outdoor_navigation`（远端 Thor：`zhaolab@10.162.254.63`）  
> **日期**：2026-11-25  
> **设计原则**：**可溯源**（独立增量补丁）、**可回退**（单命令还原 + 默认关闭零回归）、**可配置开关**（YAML / Launch / ROS CLI 三层接口，4 个通道可独立启停）。

---

## 一、核心技术方案：四通道有序区域生长滤波

### 1.1 为什么选在 `Preprocess::jt128_handler` 阶段执行

FAST-LIVO2 现役链路中，原始 Hesai JT128 `PointCloud2`（`128 × 900 = 115,200` 点/帧）进入 `Preprocess::jt128_handler` 后会立即做 `stride=4` 抽样并丢弃 `ring` 线束号；如果等到下游 `LIVMapper` 再过滤，既失去了距离图邻接拓扑，又失去了原始角分辨率。

因此，本方案直接嵌入 `Preprocess::jt128_handler`：
- **关闭时（默认 `enabled: false`）**：完全走 `outdoor_navigation` 原有的零拷贝按步长字节读取路径，**逐点逐比特等价于原基线**。
- **开启时（`enabled: true`）**：直接从 `msg->data` 零拷贝读取完整帧 `(x, y, z, ring)`，投影到 `128 × 900` 有序距离图，依次执行 **4 个结构化通道**，仅保留被明确识别为结构或目标物体的点，并保留原始 `timestamp` 计算 `curvature` 排序，严格维持下游 `sync_packages` 与 IMU 去畸变契约。

### 1.2 整体数据流

```mermaid
flowchart TD
    A["JT128 原始 PointCloud2 (128x900, 115,200 pts)"] --> B{"preprocess.foliage_filter.enabled?"}
    B -- "false (默认)" --> C["原基线零拷贝 stride=4 路径 (逐比特不变)"]
    B -- "true" --> D["零拷贝读取全帧 (x,y,z,ring) -> 128x900 距离图"]
    D --> E["通道 0: 路面/地面平面提取 (Ground)"]
    E --> F["通道 1: 2D 锁定法向大平面区域生长 (Wall/Fence/Far Building/Car Panel)"]
    F --> G["通道 2: 1D 孤立性守卫竖直柱体生长 (Tree Trunk/Lamp Post/Pole)"]
    G --> H["通道 3: 低区接地实心物体保护 (Cars/E-Bikes)"]
    H --> I["丢弃所有未命中点 (树叶/树冠/薄底皮/多孔灌木)"]
    I --> J["按 foliage_filter.stride 输出并按 curvature 排序 -> 下游 LIO & Adaptive VG"]
```

### 1.3 四通道核心机理与难点突破

| 通道 | 开关参数 | 保留目标 | 核心算法与防漏网机理 |
| --- | --- | --- | --- |
| **通道 0：路面/地面** | `enable_ground` | 马路、广场、微坡地面 | JT128 仅 `ring 0–4`（`-4.62°` ~ `-0.56°`）指向水平以下，径向间距可达 `5–27 m`。采用低线束（`ring <= 12`）高度直方图众数 + 两轮 IRLS 拟合主导地面平面，距离自适应容差 $\max(0.12\text{ m},\; 0.012r)$，解决开阔广场稀疏地面掉点问题（地面保留率 **89%–97%**）。 |
| **通道 1：2D 大平面区域生长** | `enable_planes` | 建筑墙面、墙角、围挡、远方高楼、车身大平面 | ① `3×4` 稀疏发芽 + `5×5` 种子局部 PCA（移位双精度协方差防远距精度丢失）+ 3D 平面内点实心度筛种；<br>② 沿距离图 8 邻域（含单像素遮挡桥接，跨过树枝遮挡连回远楼）按 $\max(0.048\text{ m},\; 0.0042r)$ BFS 扩张；<br>③ **锁定法向防漂移**：仅在 `N = 25, 80, 180` 时检验法向偏移（$\cos \ge 0.95$）后永久锁定，杜绝平面顺弯曲树冠底皮拐弯；<br>④ **三档分区 + 内聚度验收**（`cohesion = accepted / (accepted + near_violations)`）：竖直墙面（$|n_z| \le 0.35$）低区 `≥ 0.32 m²`、近高区 `≥ 0.90 m²`、远楼 `≥ 0.40 m²`；低处非竖直面（车身）`≥ 0.18 m²`；**高处非竖直面（树冠底皮重灾区）要求 `≥ 3.2 m²`、`RMS ≤ 2.8 cm`、`cohesion ≥ 0.74`**，彻底消灭茂密树冠不透光薄底皮。 |
| **通道 2：1D 竖直柱体生长** | `enable_trunks` | 树干、灯杆、路牌杆、立柱 | 仅在未分配低区（$z \le z_{\text{gnd}} + 2.4\text{ m}$）起种，沿距离图追踪竖直轴线（垂直半径约束 $R_{\max} = 0.28\text{ m}$）。加入两项关键防伪机制：<br>① **外部环带孤立性守卫**（`trunk_min_isolation = 0.62`）：统计低干段因超半径被拒的近邻点，防止在灌木/竹丛/树冠里“饼干模具式”切出假圆柱；<br>② **顶部树冠膨胀截断**：按 `0.30 m` 高度切片检测水平跨度，超 `0.52 m` 立即截停，防止从树干蔓延进树冠；最终按高度 $\Delta z \ge 0.90\text{ m}$、竖直度 $|u_z| \ge 0.87$、细度 $\sigma_2 \le 0.14\text{ m}$、线性度 $\lambda_1/\lambda_2 \ge 6.0$ 验收。 |
| **通道 3：低区接地实心物体** | `enable_low_objects` | 停放电动车、自行车、汽车曲面（翼子板/车头/车轮） | 纯“平面 + 圆柱”会误删无大平面的电动车和弯曲车身。该通道仅扫描 $z \le z_{\text{gnd}} + 2.10\text{ m}$ 剩余点，要求**接地（$z_{\min} \le z_{\text{gnd}} + 0.60\text{ m}$）或紧邻通道 1 车身平面**（天然过滤所有悬浮低垂树枝），并用 4 邻域平滑连接比（`smooth_ratio >= 0.58`）区分实心车身/电动车与多孔灌木丛。 |

---

## 二、修改与新增的全部文件清单

### 2.1 主工作区：`/home/zhaolab/outdoor_navigation`

#### A. 核心算法与 FAST-LIVO2 源码改动（已编译安装）

| 文件路径（相对 `/home/zhaolab/outdoor_navigation`） | 操作 | 改动内容说明 |
| --- | :---: | --- |
| `third_party/fast_livo/include/foliage_filter.h` | **新增** | 纯 C++20 滤波器接口定义：`FoliageLabel`（0~4）、`FoliagePoint`、`FoliageFilterConfig`、`FoliageFilterStats`、`FoliageFilter` 类（零 ROS/PCL 依赖，无逐帧堆分配）。 |
| `third_party/fast_livo/src/foliage_filter.cpp` | **新增** | 四通道有序区域生长完整实现（含 JT128 128 线名义仰角表、移位双精度 3×3 闭式特征求解、四通道算法与分通道微秒计时）。 |
| `third_party/fast_livo/CMakeLists.txt` | 修改（1 行） | 将 `src/foliage_filter.cpp` 加入 `add_library(pre ...)` 目标。 |
| `third_party/fast_livo/include/preprocess.h` | 修改 | 引入 `foliage_filter.h`，增加 `foliage_filter`、`last_foliage_stats`、`foliage_filter_stride`、`foliage_filter_log_stats`、复用缓冲及 `setFoliageFilter(...)` 接口。 |
| `third_party/fast_livo/src/preprocess.cpp` | 修改 | 实现 `Preprocess::setFoliageFilter(...)`；在 `jt128_handler` 中增加开关分支：`enabled=false` 保持原零拷贝路径一字未改，`enabled=true` 零拷贝读取全帧 `(x,y,z,ring)` 运行滤波并可选打印 `[FOLIAGE_FILTER]` 统计。 |
| `third_party/fast_livo/src/LIVMapper.cpp` | 修改 | 在 `LIVMapper::readParameters` 中声明并读取全部 `preprocess.foliage_filter.*` ROS 2 参数，下发给 `p_pre->setFoliageFilter(...)`。 |
| `third_party/fast_livo/config/jt128_lio.yaml` | 修改 | 在 `preprocess:` 下追加 `foliage_filter:` 配置块（默认 `enabled: false`），全系统所有启动入口共用。 |
| `application/launch/system.launch.py` | 修改 | 新增 6 个可选启动参数覆盖接口（默认空字符串不改 YAML）：`foliage_filter_enabled`、`foliage_filter_low_objects`、`foliage_filter_trunks`、`foliage_filter_stride`、`foliage_filter_log_stats`、`high_crop_enabled`。 |

#### B. 可溯源与一键回退补丁

| 文件路径 | 说明 |
| --- | --- |
| `patches/fast_livo_foliage_filter.patch` | `third_party/fast_livo/` 下上述 7 个文件的严格隔离增量补丁（53 KB，已通过 `patch --dry-run -R -p1` 验证）。 |
| `patches/system_launch_foliage_filter.patch` | `application/launch/system.launch.py` 的严格隔离增量补丁（2.9 KB，已通过 `patch --dry-run -R -p1` 验证）。 |

#### C. 离线评测、集成单测、导出点云与可视化工具

| 文件路径 | 说明 |
| --- | --- |
| `tests/foliage_filter/foliage_filter.h` / `.cpp` | 与生产源码同源的离线测试副本。 |
| `tests/foliage_filter/bench_foliage_filter.cpp` / `bench_foliage_filter` | 7 帧实采 JT128 数据评测程序（测 5 次均值耗时、分通道点数、`z>6m` 滤除率及模拟 Adaptive VoxelGrid `leaf`）。 |
| `tests/foliage_filter/test_preprocess_foliage.cpp` / `test_preprocess_foliage` | 链接真实 `build/fast_livo/libpre.a` 的集成单测（验证关闭时逐比特一致、开启时时间戳排序与各通道开关）。 |
| `tests/foliage_filter/export_clouds_and_viewer.py` | 将 7 帧滤波结果批量导出为 `.ply`/`.pcd` 标准点云和零依赖 3D WebGL 网页查看器。 |
| `tests/foliage_filter/viz_foliage_filter.py` | 生成 7 帧全高 BEV 与近地/侧视剖面对比 PNG 图。 |
| `tests/foliage_filter/view_open3d.py` | Open3D 交互式 3D 查看脚本（供安装了 Open3D 的环境使用）。 |
| `tests/foliage_filter/clouds/` | **验证产物**：7 帧共 28 个 `.ply` + 21 个 `.pcd` 标准点云 + `foliage_3d_viewer.html`（4.3 MB）。 |
| `tests/foliage_filter/out/` | 7 帧标签掩码 `.bin` 与对比图 `viz_full_bev_7frames_v2.png`、`viz_detail_7frames_v2.png`。 |
| `tests/foliage_filter/REPORT.md` | 简明实验与操作记录。 |
| `docs/foliage_filter_technical_report.md` | 本文档在远端仓库中的归档副本。 |

> [!NOTE]
> **关于 `/home/zhaolab/hydra_navigation`**：此前最初在 `hydra_navigation` 写入的同名文件与补丁（`patches/fast_livo_foliage_filter.patch`、`patches/odometry_launch_foliage_filter.patch`、`tests/foliage_filter/`）目前保持默认 `enabled: false` 且未做删除操作；如需清空还原，执行该目录 `patches/README.md` 中的 `patch -R` 命令即可一键恢复。

---

## 三、7 帧实测效果与验证结论

数据源：`/home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124/raw_{60,120,200,280,360,500,620}s.bin`（Jetson Thor ARM64 单线程 C++，5 次均值）：

| 帧 | 典型场景 | 原始有效点 | 全 4 通道保留点 (%) | 地面 | 平面 | 树干/杆 | 车/电动车 | `z>6m` 滤除率 | 模拟 VG `leaf` | Thor 耗时 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `60s` | 林荫路 + 电动车 + 密冠 | 95,677 | 19,750 (20.6%) | 2,491 | 11,303 | 1,706 | 4,250 | **96.8%** | `0.14 m` | **6.73 ms** |
| `120s` | 开阔广场 + 远白楼 + 汽车 | 28,410 | 11,233 (39.5%) | 1,477 | 4,534 | 1,826 | 3,396 | 67.7%（留高楼） | `0.12 m` | **3.38 ms** |
| `200s` | 林荫路 + 树后远高楼 | 83,293 | 15,523 (18.6%) | 1,399 | 10,168 | 1,336 | 2,620 | **93.7%**（留远楼） | `0.22 m` | **5.80 ms** |
| `280s` | 近黑 SUV + 围挡 + 高楼 | 48,313 | 21,664 (44.8%) | 1,863 | 14,338 | 819 | 4,644 | 46.2%（留高楼） | `0.28 m` | **4.90 ms** |
| `360s` | 近绿 SUV + 围挡 + 顶冠 | 59,912 | 19,263 (32.2%) | 3,073 | 9,253 | 760 | 6,177 | **90.8%** | `0.16 m` | **5.72 ms** |
| `500s` | 重度顶冠(70%) + 远楼 | 86,955 | 19,362 (22.3%) | 2,351 | 11,761 | 857 | 4,393 | **93.4%**（留远楼） | `0.22 m` | **5.98 ms** |
| `620s` | 成排电动车 + 密冠 + 墙 | 81,002 | 15,936 (19.7%) | 2,317 | 8,691 | 882 | 4,046 | **91.4%** | `0.16 m` | **6.23 ms** |

### 自动化回归验证
1. **编译安装**：`colcon build --base-paths third_party application --packages-select fast_livo outdoor_navigation`（Release）通过。
2. **既有零拷贝等价测试**：`bash tests/run_jt128_preprocess_equivalence.sh` **12/12 逐比特通过**。
3. **新增预处理集成单测**：`tests/foliage_filter/test_preprocess_foliage` **4/4 项通过**（默认关闭逐比特一致、开启后时间戳严格升序、通道/步长开关有效）。
4. **导出点云完整性**：28 个 `.ply` + 21 个 `.pcd` 字节长度与头信息全部校验通过。
5. **补丁可回退验证**：两份补丁 `patch --dry-run -R -p1` 全部干净通过。

---

## 四、开关接口与回退操作手册

### 4.1 开关方式

- **方式 1：YAML 持久配置**（`third_party/fast_livo/config/jt128_lio.yaml`）：
  ```yaml
  preprocess:
    foliage_filter:
      enabled: false             # true 开启 / false 关闭（默认）
      stride: 1                  # 开启后对保留点的步长
      log_stats: false           # true 打印逐帧 [FOLIAGE_FILTER] 耗时与点数
      enable_ground: true        # 通道 0：路面/地面
      enable_planes: true        # 通道 1：墙面/围挡/远楼/车身大面
      enable_trunks: true        # 通道 2：树干/灯杆/立柱
      enable_low_objects: true   # 通道 3：汽车/电动车低区实心曲面
  ```
- **方式 2：`system.launch.py` 启动参数动态覆盖（无需改 YAML）**：
  ```bash
  ros2 launch outdoor_navigation system.launch.py \
    foliage_filter_enabled:=true \
    foliage_filter_low_objects:=true \
    foliage_filter_log_stats:=true \
    high_crop_enabled:=false
  ```
- **方式 3：独立启动 `fastlivo_mapping` 时覆盖 ROS 参数**：
  ```bash
  install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args \
    --params-file third_party/fast_livo/config/jt128_lio.yaml \
    -p preprocess.foliage_filter.enabled:=true \
    -p preprocess.high_crop_enabled:=false
  ```

### 4.2 一键回退

- **仅停用（零代码改动）**：保持 `preprocess.foliage_filter.enabled: false`（默认）。
- **彻底还原代码到修改前**：
  ```bash
  cd /home/zhaolab/outdoor_navigation/third_party/fast_livo
  patch -R -p1 < /home/zhaolab/outdoor_navigation/patches/fast_livo_foliage_filter.patch
  rm -f include/foliage_filter.h src/foliage_filter.cpp

  cd /home/zhaolab/outdoor_navigation
  patch -R -p1 < /home/zhaolab/outdoor_navigation/patches/system_launch_foliage_filter.patch
  colcon build --base-paths third_party application \
    --packages-select fast_livo outdoor_navigation \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  ```
