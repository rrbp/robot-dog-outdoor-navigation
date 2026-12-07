# JT128 多通道有序区域生长去树叶滤波器（`outdoor_navigation` / FAST-LIVO2）

> 日期：2026-11-25  
> 工作区：`/home/zhaolab/outdoor_navigation`  
> 目标：在不破坏现役 LIO 基线与零拷贝预处理优化的前提下，在 JT128 预处理阶段滤除树叶与茂密树冠薄底皮，保留路面、建筑墙面/墙角/远楼、树干/灯杆以及汽车与电动车；全部代码可溯源、可一键回退、可通过 YAML 与启动参数自由开关。

---

## 1. 算法架构（四通道有序区域生长）

模块文件：`third_party/fast_livo/include/foliage_filter.h`、`third_party/fast_livo/src/foliage_filter.cpp`（纯 C++20 + Eigen3，无 ROS/PCL 依赖，无逐帧堆分配）。

在 `Preprocess::jt128_handler` 中：
- **默认关闭 (`enabled: false`)**：完全走原有零拷贝按步长字节读取路径，与现役基线逐比特等价（已通过既有 `tests/run_jt128_preprocess_equivalence.sh` 验证）。
- **开启后 (`enabled: true`)**：零拷贝直接从 `PointCloud2` 字节流读取完整 `128 × 900` 帧的 `(x, y, z, ring)`，依次执行 4 个可独立开关的通道，再对保留的结构点按 `foliage_filter.stride` 输出并按 `curvature` 排序：
  1. **通道 0 — 路面/地面平面提取 (`enable_ground`)**：低线束直方图众数 + 两轮 IRLS 拟合，距离自适应容差 $\max(0.12\text{ m}, 0.012r)$，地面保留率 `89%–97%`。
  2. **通道 1 — 2D 大平面区域生长 (`enable_planes`)**：`3×4` 稀疏发芽 + `5×5` PCA + 3D 内点实心度筛种；沿 8 邻域（含单像素遮挡桥接）按 $\max(0.048\text{ m}, 0.0042r)$ BFS 扩张并在 `N=25, 80, 180` 锁定法向（$\cos \ge 0.95$）；按竖直墙面/远楼、低处车身面、高处非竖直面（`area >= 3.2 m²`, `rms <= 2.8 cm`, `cohesion >= 0.74` 专杀树冠薄底皮）三档验收。
  3. **通道 2 — 1D 竖直柱体/树干生长 (`enable_trunks`)**：低区起种、竖直轴线追踪（$R_{\max} = 0.28\text{ m}$）、外部环带孤立性守卫（`trunk_min_isolation = 0.62`，防灌木/树冠内切出假圆柱）+ `0.30 m` 切片树冠膨胀截断（超 `0.52 m` 截停）。
  4. **通道 3 — 低区接地实心物体保护 (`enable_low_objects`)**：专保停放汽车曲面与电动车，要求接地（$z_{\min} \le z_{\text{gnd}} + 0.60\text{ m}$）或紧邻通道 1 车身平面，并通过 4 邻域平滑连接比（`smooth_ratio >= 0.58`）排斥多孔灌木。

---

## 2. 7 帧实测结果（Jetson Thor ARM64，单线程 C++，5 次均值）

数据源：`logs/lio_crop_viz_20261124/raw_{60,120,200,280,360,500,620}s.bin`（115,200 点/帧）。

| 帧 | 原始有效点 | `v2_full` 保留点 (%) | 地面 | 平面 | 树干/杆 | 汽车/电动车 | `z>6m` 滤除率 | 模拟 Adaptive VG `leaf` | Thor 耗时 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `60s` | 95,677 | 19,750 (20.6%) | 2,491 | 11,303 | 1,706 | 4,250 | **96.82%** | `0.14 m` | **6.72 ms** |
| `120s` (广场) | 28,410 | 11,233 (39.5%) | 1,477 | 4,534 | 1,826 | 3,396 | 67.68% (留高楼) | `0.12 m` | **3.38 ms** |
| `200s` (林荫+远楼) | 83,293 | 15,523 (18.6%) | 1,399 | 10,168 | 1,336 | 2,620 | **93.71%** (留远楼) | `0.22 m` | **5.79 ms** |
| `280s` (近SUV+高楼) | 48,313 | 21,664 (44.8%) | 1,863 | 14,338 | 819 | 4,644 | 46.16% (留高楼) | `0.28 m` | **4.88 ms** |
| `360s` (近车+围挡) | 59,912 | 19,263 (32.2%) | 3,073 | 9,253 | 760 | 6,177 | **90.77%** | `0.16 m` | **5.73 ms** |
| `500s` (重树冠70%) | 86,955 | 19,362 (22.3%) | 2,351 | 11,761 | 857 | 4,393 | **93.41%** (留远楼) | `0.22 m` | **5.99 ms** |
| `620s` (电动车+密冠) | 81,002 | 15,936 (19.7%) | 2,317 | 8,691 | 882 | 4,046 | **91.44%** | `0.16 m` | **6.22 ms** |

可视化与 3D 查看工具均位于 `tests/foliage_filter/`：
- `out/viz_full_bev_7frames_v2.png`（7 帧全高 BEV 对比）
- `out/viz_detail_7frames_v2.png`（7 帧近地细节 + 侧视剖面对比）
- `view_open3d.py`（交互式 Open3D 3D 查看器，支持按键 `1/2/3/C/Z/D/N/P`）

---

## 3. 可配置接口（默认关闭，零破坏）

### 方式一：共享 YAML（`third_party/fast_livo/config/jt128_lio.yaml`）
`system.launch.py`、`point_goal_inputs.launch.py`、`console_session.launch.py` 及回放脚本均共用此文件：
```yaml
preprocess:
  foliage_filter:
    enabled: false             # 总开关：false 时与原基线逐比特等价
    stride: 1                  # 开启后对保留结构点的抽样步长（建议 1）
    log_stats: false           # 是否打印逐帧 [FOLIAGE_FILTER] 统计与耗时
    enable_ground: true        # 通道 0：路面/地面
    enable_planes: true        # 通道 1：墙面/围挡/远楼/车身大面
    enable_trunks: true        # 通道 2：树干/灯杆/立柱
    enable_low_objects: true   # 通道 3：汽车与电动车低区实心曲面保护
```

### 方式二：`system.launch.py` 启动参数动态覆盖（无需改 YAML）
```bash
# 启用完整 4 通道去树叶（建议配合 high_crop_enabled:=false 以完整保留远方高楼）
ros2 launch outdoor_navigation system.launch.py \
  foliage_filter_enabled:=true \
  foliage_filter_low_objects:=true \
  foliage_filter_log_stats:=true \
  high_crop_enabled:=false

# 仅启用“地面 + 平面 + 树干/柱体”模式对照
ros2 launch outdoor_navigation system.launch.py \
  foliage_filter_enabled:=true \
  foliage_filter_low_objects:=false
```

### 方式三：独立运行 `fastlivo_mapping` 时直接传 ROS 参数
```bash
install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args \
  --params-file third_party/fast_livo/config/jt128_lio.yaml \
  -p preprocess.foliage_filter.enabled:=true \
  -p preprocess.high_crop_enabled:=false
```

---

## 4. 溯源补丁与一键回退

独立隔离补丁（均已通过 `patch --dry-run -R -p1` 验证）：
- `patches/fast_livo_foliage_filter.patch`（`third_party/fast_livo/` 下的全部新增与修改）
- `patches/system_launch_foliage_filter.patch`（`application/launch/system.launch.py` 的可选参数接口）

### 运行时即时关闭（无需重编）
保持 `preprocess.foliage_filter.enabled: false`（默认）或传 `foliage_filter_enabled:=false`。

### 完全代码级回退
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
