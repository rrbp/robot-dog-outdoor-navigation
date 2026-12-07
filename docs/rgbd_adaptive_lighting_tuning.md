# Orbbec Gemini 336L 强光抗噪与昼夜自适应感光改造说明

**更新日期**：2026-12-02  
**适用设备**：Orbbec Gemini 336L（序列号 `CP82841000GE`，已升级至官方正式版固件 **`1.8.10`**，匹配机器狗 `pyorbbecsdk2 2.1.2` / OrbbecSDK C++ `2.9.3`）  
**改动边界**：仅修改 RGB-D 相机采集桥与独立配置文件，**不修改**机器狗任何避障、导航规划、建图、里程计及底盘运动控制模块，原有 ROS 2 话题契约与坐标帧 100% 保持不变。

---

## 一、背景与解决的核心问题

1. **白天强光（太阳光/车灯）误报障碍**
   - 此前相机固件停留在旧版 `1.3.70`，缺少芯片级硬件去噪（`OB_PROP_HW_NOISE_REMOVE_FILTER`）和 `FalsePositiveFilter`（含无纹理天空过滤）；
   - 此前 `nonmotion_camera_bridge.py` 在 `pipeline.start()` 之后调用 `load_preset()`，在固件 `1.8.10` 下触发 `Cannot switch depth work mode while any stream is started`，导致 `AMR with IR-Pass` 预设并未实际加载；
   - 此前默认红外自动曝光目标亮度 `Mean Intensity Set Point = 60`（旧配置 `45`），强光直射下红外过曝导致开放天空/眩光区域产生大面积近/中距虚假深度块；而在 Orbbec Viewer 实测压低到 **`25`** 后可彻底消除大块强光假障碍，但该设置在断电拔插后会重置，必须由机器狗启动代码自动下发。
2. **夜晚低照度建图深度稀疏**
   - 如果夜间依然套用白天强光参数（`ir_brightness = 25`、`ir_ae_max_exposure_us = 4500`、强去噪），夜间暗沥青路面反光弱，会导致深度有效点稀疏、建图扇形边缘易出现空洞；
   - 同时夜间又可能突然遭遇迎面车灯或强射灯，需要在短时间内临时切入防强光模式，待强光消失后再自动恢复夜间高灵敏度模式。

---

## 二、修改与新增文件清单

| 文件路径 | 变更类型 | 说明 |
|---|---|---|
| `application/config/camera_strong_light.json` | 修改 | 升级为双模式配置（`profiles.day` / `profiles.night` + `adaptive_lighting` 状态机参数 + `FalsePositiveFilter` 三子滤波开关 + 上半区防闪烁参数） |
| `application/live/camera_lighting_controller.py` | **新增** | 独立、无 ROS 依赖的模块化核心：含光照物理指标计算 `measure_color_lighting`、昼夜/突发强光迟滞状态机 `AdaptiveLightingStateMachine`、高效深度后处理 `DepthPostProcessor`、以及硬件/SDK 调度器 `GeminiCameraTuner` |
| `application/live/nonmotion_camera_bridge.py` | 修改 | 重构相机打开流程（`BridgeCamera` 在 `pipeline.start()` **之前**加载 `AMR with IR-Pass` 预设），接入昼夜自适应感光切换与深度滤波链，并将实时模式/光照指标写入 `camera_live.json` |
| `application/live/nonmotion_camera_bridge.py.bak_20261130` | 保留备份 | 改造前的原始相机桥备份文件 |
| `tests/camera_runtime/test_camera_lighting.py` | **新增** | 确定性单元测试：覆盖配置加载、回退开关、昼夜/车灯/隧道状态机全流程、迟滞防抖、斑点剔除及上半区移动容差防闪烁 |
| `docs/rgbd_adaptive_lighting_tuning.md` | **新增** | 本文档 |

---

## 三、接口入口与运维控制方式

### 1. 正常启动入口（与原系统完全一致，无需改动）
- Launch 启动：`application/launch/live_sensors.launch.py`
- Web Console 启动：`application/web_console/workflow.py`
- 两者均自动调用 `.venv_camera/bin/python -u application/live/nonmotion_camera_bridge.py`，无需重新 `colcon build`。

### 2. 配置文件入口
- 默认配置路径：`~/outdoor_navigation/application/config/camera_strong_light.json`
- 可通过环境变量覆盖：`CAMERA_STRONG_LIGHT_CONFIG=/path/to/custom.json`

### 3. 环境变量快速开关（无需改代码）
| 环境变量 | 可选值 | 作用 |
|---|---|---|
| `CAMERA_STRONG_LIGHT_TUNING` | `1`（默认）/ `0` | 设为 `0` 时**一键完全回退**到裸采集模式（不加载预设、不改曝光、不开滤波） |
| `CAMERA_LIGHTING_MODE` | `auto`（默认）/ `day` / `night` | `auto` 启用昼夜自适应；`day` 或 `night` 可强制锁定单模式便于现场对照测试 |
| `CAMERA_STRONG_LIGHT_CONFIG` | 文件路径 | 指定自定义 JSON 配置文件路径 |

### 4. ROS 2 对外话题（完全不变）
- `/camera/color/image_raw`（`sensor_msgs/Image`, `rgb8`, 640×480 @ 15Hz）
- `/camera/aligned_depth_to_color/image_raw`（`sensor_msgs/Image`, `32FC1` 米制, 640×480 @ 15Hz）
- `/camera/color/camera_info`（`sensor_msgs/CameraInfo`, `camera_color_optical_frame`）

### 5. 运行状态监控接口
- 心跳文件：`camera_live.json`（位于当前运行输出目录下），新增 `strong_light_tuning` 字段，实时汇报：
  - `firmware`、`preset_applied`（确认是否为 `"AMR with IR-Pass"`）
  - `properties_applied`、`sdk_filters_applied`
  - `lighting.active_mode`（`"day"` / `"night"`）、`lighting.in_temporary_glare`、`lighting.last_reason`、`lighting.switch_count`
  - `lighting.metrics`（实时 `lux_index`、`smoothed_lux_index`、`mean_luma`、`sat_ratio`、`color_exp`、`color_gain`、`glare_detected`）

---

## 四、总体算法与架构设计

### 1. 相机初始化修复（固件 `1.8.10` 兼容）
- `BridgeCamera.__init__` 在 `pipeline.start(stream_cfg)` **之前**调用 `tuner.apply_preset_before_start(device)` 加载 `AMR with IR-Pass`（回退顺序：`High Accuracy` → `Default`），彻底修复固件 `1.8.10` 启动后无法切 Preset 的问题；
- 启动流之后通过 `depth_sensor.get_recommended_filters()` 安全缓存官方后处理滤波器，避免直接构造私有扩展滤波器引发的底层崩溃；
- USB 断线重连后会自动重新执行完整 Preset 与模式加载。

### 2. 感知与执行解耦：物理场景亮度指标 `lux_index`
直接用 RGB 像素均值判断白天/黑夜会被相机的自动曝光（AE）欺骗；若用 Depth/IR 曝光来判断，则在切换 `ir_brightness` 时会形成自激震荡。  
本方案**完全采用彩色相机（Color）的硬件 AE 帧元数据 + 4× 降采样 RGB 亮度**来感知环境，与深度/红外执行端完全解耦（零反馈震荡，单次评估耗时 `< 0.2 ms`）：

$$\text{effective\_exposure} = \max(\text{color\_exp}, 1) \times \frac{\max(\text{color\_gain}, 16)}{16.0}, \qquad \text{lux\_index} = \frac{\text{mean\_luma}}{\text{effective\_exposure}}$$

典型实测物理分离度（跨度超过 100 倍）：
- **白天室外强光 / 晴天**：`lux_index ≈ 13 ~ 65`
- **白天阴天 / 明亮室内实验室**（实测 `exp=57, gain=16, luma=127.5`）：`lux_index ≈ 2.2 ~ 11`
- **夜间路灯 / 暗路室外**：`lux_index ≈ 0.002 ~ 0.35`

同时计算饱和眩光占比 `sat_ratio`（三通道均 `>= 246` 的过曝白斑像素占比，及画面上方 65% 区域的 `upper_sat_ratio`），用于快速捕捉夜间迎面车灯/手电筒等局部极亮光源。

### 3. 昼夜 + 夜间突发强光迟滞状态机（`AdaptiveLightingStateMachine`）

默认开机进入 **`day` 模式**（安全起步），状态转换带施密特迟滞区间（`0.45 ~ 0.90` 防黄昏抖动）与持续时间门限：

| 当前状态 | 触发条件 | 持续时间门限 | 目标状态 | 切换原因标记 |
|---|---|---|---|---|
| `day`（常规） | `smoothed_lux < 0.45` 且无强光眩光 | 连续 **`20.0 s`** | `night` | `sustained_dark_enter_night` |
| `night` | **突发车灯/强光**：`sat_ratio >= 1.5%` 或 `upper_sat_ratio >= 2.0%` 或 (`lux >= 1.2` 且 `p98_luma >= 235`) | 连续 **`1.0 s`** | `day`（临时强光） | `sudden_glare_temp_day` |
| `night` | **进入白天**（如走出地下室/隧道）：`smoothed_lux > 0.90` | 连续 **`3.0 s`** | `day`（常规） | `sustained_bright_enter_day` |
| `day`（临时强光） | 强光消失且 `smoothed_lux < 0.45` | 连续 **`20.0 s`** | `night` | `glare_cleared_return_night` |
| `day`（临时强光） | 若实为进入白天（`smoothed_lux > 0.90` 且无局部过曝） | 即时确认 | `day`（常规） | `ambient_daylight_confirmed` |

> 所有模式切换均在不断流的情况下热更新设备属性与滤波开关，实测单次切换耗时仅 **`8 ~ 18 ms`**，**零掉帧**。

### 4. 白天模式 vs. 黑夜模式参数对比

| 模块/参数 | `day`（白天 / 强光防误报模式） | `night`（黑夜 / 高填充模式） | 设计意图 |
|---|---|---|---|
| `Preset` | `AMR with IR-Pass` | `AMR with IR-Pass` | 启动前加载，发挥 336L 850nm 滤光片抗眩光能力 |
| `ir_brightness` | **`25`**（实测消除太阳假块） | **`65`**（恢复暗沥青深度填充） | 白天压过曝，黑夜保暗路面有效点 |
| `ir_ae_max_exposure_us` | `4500` | `15000` | 白天防过曝拖影，黑夜允许充分曝光 |
| `laser_control / energy` | `1 / 6` | `1 / 6` | 全程保留主动 850nm 散斑投影 |
| 软斑点去噪 (`max_diff / max_size`) | `128 / 250` | `256 / 80` | 白天严格滤飞点，黑夜温和不伤路面边缘 |
| 芯片级硬件去噪 (`HW Noise Remove`) | 开启，阈值 `0.25` | 开启，阈值 `0.12` | MX6800 ASIC 零 CPU 开销去噪，黑夜轻度抑制路缘抖动 |
| `ThresholdFilter` | `200 ~ 8000 mm` | `200 ~ 8000 mm` | 屏蔽极近镜头眩光与超距无效点 |
| `SpatialModerateFilter` | 开（`disp_diff=128, r=5`） | 开（`disp_diff=160, r=5`） | 平滑深度抖动（减少夜间平路误判路缘黑点） |
| `TemporalFilter` | 开（`diff_scale=0.1, w=0.4`） | 开（`diff_scale=0.1, w=0.45`） | 抑制帧间深度抖动与闪点 |
| `FalsePositiveFilter` | **开启三子开关**（上方 45% 纹理稀疏 `<=1300px` + 边缘溢出 + 歧义模式） | **关闭** | 白天精准打击无纹理天空与强光误匹配；黑夜关闭省 CPU 且保填充率 |
| `post_speckle_guard`（连通域去飞点） | 开（`< 100 px`, `jump=0.20 m`） | 开（`< 35 px`, `jump=0.25 m`） | 仅在有效深度跳变处切分，不损伤真实障碍外轮廓 |
| `upper_flicker_guard`（上半区防闪烁） | **开启**（上方 45%，`7×7` 邻域容差，`±0.35 m`，连续 2 帧确认） | **关闭** | 白天过滤天空偶发单帧闪点，且对机器狗行走/转弯时的像素位移容错；下半 55% 零延迟直通 |

---

## 五、实机与单元测试验证结果

1. **确定性单元测试（`tests/camera_runtime/test_camera_lighting.py`）**：**全部通过（`ALL_UNIT_TESTS_PASSED`）**
   - 验证了配置加载、`CAMERA_STRONG_LIGHT_TUNING=0` 一键回退；
   - 验证了状态机完整生命周期：默认 `day` → 持续暗光 `20 s` 切 `night` → 黄昏迟滞区间 `0.65` 零抖动 → 夜间车灯强光 `1.0 s` 快速切入临时 `day` → 强光消失持续暗光 `20 s` 自动切回 `night` → 走出隧道亮光 `3.0 s` 切入常规 `day`；
   - 验证了 `DepthPostProcessor` 在 Jetson ARM64 上的向量化优化耗时仅 **`7.67 ms`**（清除孤立飞点与上半区单帧天空闪点，完整保留移动中的高处真实障碍与下半区突发障碍）。
2. **板端实机端到端验证（`ROS_DOMAIN_ID=86`, 真实 Gemini 336L `SN: CP82841000GE`, 固件 `1.8.10`）**：
   - **默认 `auto`（白天模式起步）实测 12 秒**：
     - `preset_applied`：**`"AMR with IR-Pass"`**（零警告，启动前成功加载）；
     - 硬件参数：`ir_brightness=25`, `ir_ae_max_exposure_us=4500`, `hw_noise_remove_enable=True (0.25)`, `noise_removal (128/250)` 全部成功写入；
     - SDK 滤波器：`ThresholdFilter` + `SpatialModerateFilter` + `TemporalFilter` + `FalsePositiveFilter`（三子滤波全开）全部生效；
     - 帧率与稳定性：`rgb = 14.987 Hz`、`depth = 14.987 Hz`，`gaps = 0`，`bad_global = 0`，`reconnects = 0`；
     - 实测光照指标（明亮室内实验室）：`color_exp=57`, `color_gain=16`, `mean_luma=126.99`, `lux_index=2.228`, `sat_ratio=0.42%`, `glare_detected=false`。
   - **强制夜间模式（`CAMERA_LIGHTING_MODE=night`）实测**：
     - 成功加载 `AMR with IR-Pass` 与夜间参数（`ir_brightness=65`, `ir_ae_max_exposure_us=15000`, `hw_noise_remove_threshold=0.12`，`FalsePositiveFilter` 自动关闭），流控正常无警告退出。
   - **不断流热切换延迟实测**：`day → night` 仅 **`8.52 ms`**，`night → day` 仅 **`18.42 ms`**，远小于 15 fps 帧周期（`66.7 ms`）。

---

## 六、现场微调建议

1. **想直接验证夜间/白天效果差异**：无需改代码，启动前设置 `CAMERA_LIGHTING_MODE=night` 或 `CAMERA_LIGHTING_MODE=day` 即可强制锁定单模式对比。
2. **如果黑夜进入太慢/太快**：在 `camera_strong_light.json` 中调整 `night_enter_hold_s`（默认 `20.0`）和 `night_enter_lux`（默认 `0.45`）；现场可查看 `camera_live.json` 中的 `lighting.metrics.smoothed_lux_index` 直接标定。
3. **如果夜间路灯误触发车灯保护，或远光灯触发偏慢**：查看 `camera_live.json` 中的 `sat_ratio` 与 `upper_sat_ratio`，相应调高或调低 `glare_sat_ratio_enter`（默认 `0.015`）及 `glare_trigger_s`（默认 `1.0`）。
4. **单元测试复跑命令**：
   ```bash
   cd ~/outdoor_navigation && .venv_camera/bin/python tests/camera_runtime/test_camera_lighting.py
   ```
