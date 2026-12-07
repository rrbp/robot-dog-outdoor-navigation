<div align="center">

# 🐕 室外四足机器狗自主建图、定位与语音导航系统
### Outdoor Quadruped Robot Autonomous SLAM, Relocalization & Language Navigation

**简体中文** | [English](README_EN.md)

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Platform](https://img.shields.io/badge/Platform-Jetson%20AGX%20Thor%20(ARM64)-76B900?logo=nvidia&logoColor=white)](https://www.nvidia.com/)
[![Robot](https://img.shields.io/badge/Robot-DeepRobotics%20Lite3-0A66C2)](https://www.deeprobotics.cn/)
[![LiDAR](https://img.shields.io/badge/LiDAR-Hesai%20JT128%20(128--beam)-orange)](https://www.hesaitech.com/)

一套面向校园/园区室外复杂环境的四足机器狗全栈自主导航系统，集成 **去树叶定制 FAST-LIVO2 里程计**、**跨昼夜 BTC 3D 激光建图与零先验重定位**、**语义去动态 0.10 m 导航地图与多会话续建**、**2.5D 实时动态避障（Nav2 Theta\* + MPPI）**，以及 **全本地部署的流式语音 + Qwen 大模型自然语言导航控制台**。

</div>

---

## 🎬 实机室外效果展示

> 以下片段截取自校园傍晚实测视频（弱光路灯、对向机动车、行人/骑行者、路边停放车辆共存场景）。

<table>
  <tr>
    <td align="center" width="33%">
      <img src="docs/images/demo_dusk_vehicle.gif" width="100%" alt="傍晚道路自主导航与会车"/><br/>
      <sub><b>傍晚弱光巡航与对向会车</b><br/>顺畅绕行来车并保持车道居中</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/images/demo_dynamic_avoid.gif" width="100%" alt="动态骑行者与违停车辆避障"/><br/>
      <sub><b>动态骑行者 & 停放车辆避障</b><br/>2.5D 实时可通行性栅格 + MPPI 局部规划</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/images/demo_campus_arrival.gif" width="100%" alt="园区路口通行与平滑到点"/><br/>
      <sub><b>园区路口通行与平滑到点</b><br/>复杂车流与弱光环境下稳定抵达目标</sub>
    </td>
  </tr>
</table>

<!-- 如需在 GitHub 网页端内嵌带声音的完整原视频播放器，编辑此文件并将压缩后的 <=10MB MP4 直接拖放到下方即可：
https://github.com/user-attachments/assets/YOUR_VIDEO_ASSET_ID
-->

### 多会话园区建图实测成果（BTC SLAM + 语义去动态）

实机经过 **5 次跨时段续建（`v1 → v5`）** 覆盖 **311 m × 229 m** 园区三个完整街区：**1,615 个关键帧、274 个 BTC 关键帧、166 条确认回环、5,864 m² 可通行路面、自动剔除 999 m² 动态人车占地区域**，整张地图 339 万点的 Zstd 分块点云仅占 **20.1 MB**，封版耗时仅 **3.0 s**。

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/campus_btc_overview_map.jpg" width="100%" alt="园区彩色总览图"/><br/>
      <sub><b>彩色语义总览图（0.10 m 分辨率）</b><br/>白=可通行道路 / 蓝=激光建筑立面 / 橙红=路缘与静态障碍</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/campus_btc_nav_grid.jpg" width="100%" alt="园区 0.10m 导航占据栅格"/><br/>
      <sub><b>Nav2 静态导航栅格（3110 × 2290 @ 0.10 m）</b><br/>自动剔除动态车辆/行人，直接供全局路径规划使用</sub>
    </td>
  </tr>
</table>

---

## 🛠️ 硬件平台与传感器配置

<div align="center">
  <img src="docs/images/robot_hardware.jpg" width="76%" alt="DeepRobotics Lite3 硬件搭载实物图"/>
  <br/>
  <sub>自右向左：Orbbec Gemini 336L RGB-D 相机 → Hesai JT128 128 线激光雷达 → 麦克风阵列语音模块 → NVIDIA Jetson AGX Thor 机载算力</sub>
</div>

<br/>

| 硬件模块 | 型号 / 规格 | 接入方式与作用 |
|---|---|---|
| **四足载体** | **云深处 DeepRobotics Lite3** | 有线以太网 + UDP 运动控制桥接（`dog_nav_base`，默认安全解锁态，遥控器最高优先级接管） |
| **机载计算** | **NVIDIA Jetson AGX Thor**（Ubuntu 24.04 ARM64 / ROS 2 Jazzy / CUDA） | 单机承载全部 SLAM、语义分割、Nav2 导航、Web 控制台与本地 LLM / 语音推理 |
| **3D 激光雷达** | **禾赛 Hesai JT128**（128 线 360°，10 Hz） | PTP/PHC 硬件时间同步，提供高精度 LIO 里程计、BTC 建图/重定位与 360° 避障点云 |
| **机身 IMU** | **Lite3 机身内置 IMU**（200 Hz） | 通过 `build_bench` + 仿射时钟同步接入 FAST-LIVO2 紧耦合滤波 |
| **RGB-D 相机** | **奥比中光 Orbbec Gemini 336L**（640×480 @ 15 Hz） | SDK 深度-彩色对齐（D2C）+ 自适应昼夜曝光控制，用于语义地面/路缘建图与近距 2.5D 避障 |
| **语音交互** | **USB 全向麦克风阵列 / 扬声器** | 全双工本地流式语音指令输入与语音播报 |

---

## 🧠 核心技术栈与系统架构

```text
Hesai JT128 (10Hz) + Body IMU (200Hz)           Orbbec Gemini 336L (RGB-D 15Hz)
               │                                               │
               ▼                                               ▼
   FAST-LIVO2 (plane_grow_z2 滤树叶)              自适应昼夜曝光 + SegFormer-B0 (semantic6)
      │                       │                                │
      │ odom → base_link      │ 去畸变点云                      │ 语义掩码 + 对齐深度
      ▼                       ▼                                ▼
┌───────────────────────────────────────────────────────────────────────────┐
│                      btc_slam (C++17 / ROS 2 Jazzy)                       │
│  • 建图 (btc_mapping_node): BTC 激光回环 + GTSAM (iSAM2/GNC-LM)            │
│    + 0.10m 2.5D 语义去动态微栅格 + 多会话续建 + Zstd 瓦片持久化 (map_bundle.v2) │
│  • 定位 (btc_localization_node): 跨昼夜零先验双锁重定位 + TileCache 精 ICP    │
└────────────────────────────────────┬──────────────────────────────────────┘
                                     │ map → odom + 0.10m /map
                                     ▼
┌────────────────────────────────────┴──────────────────────────────────────┐
│                   实时避障与语言导航执行层 (Nav2 + Agent)                     │
│  • 局部感知: local_traversability_25d (LiDAR+RGB-D 10m×10m@0.10m 2.5D 栅格) │
│  • 规划控制: Nav2 Theta* 全局规划 + MPPI 控制器 + 自定义切线平滑插件          │
│  • 语音交互: Silero VAD → Sherpa-ONNX ASR → Qwen3.5-4B (vLLM) → CosyVoice3 │
│  • 控制台  : Web Workbench (:8770) 一键建图 / 续建 / 标点 / 重定位 / 语音导航 │
└───────────────────────────────────────────────────────────────────────────┘
```

### 核心算法与模型一览

| 子系统 | 采用的算法 / 模型 | 关键工程优化与实测表现 |
|---|---|---|
| **前端 LIO 里程计** | **FAST-LIVO2**（纯 LIO 模式，0.5 m 体素 + 60k LRU 滑窗） | 自研 **`plane_grow_z2`** 距离图几何预处理（`je1` 大平面生长 + 径向坡度地面追踪 + 低区 `z ≤ 2 m` 法向平滑），滤除 ~80%–86% 室外树叶杂点，720 s 两圈 Z 轴漂移由 ~5.2 m 降至 **0.35–0.46 m**，单帧均值 **~11–25 ms**。 |
| **建图与位姿图后端** | **BTC (`btc_compact_p0`) + GTSAM (`iSAM2` + `GNC-LM`)** | 彻底替代传统 RTAB-Map 视觉建图；采用 Z-up 投影 + 5 m/60° 空间去重，支持**多会话二次续建（Continue Mapping）**与旧地标自动跟随位姿图迁移。 |
| **2D 语义导航栅格** | **SegFormer-B0**（`nvidia/segformer-b0-finetuned-cityscapes-1024-1024`）+ 2.5D 分距微栅格 | 独立 CUDA IPC 服务（`semantic6` 六分类），自动区分动态行人/车辆、路面、路缘与静态建筑；跨会话双向语义投票，导出 **0.10 m** `nav_grid.pgm` 仅需 **~3 s**。 |
| **跨天/昼夜重定位** | **BTC 零先验双锁 + 分块瓦片 Point-to-Plane ICP** | 免疫光照与季节变化（实测跨 17 天白天→傍晚回访，移动 ~3.4 m / **7.6 s** 完成双锁，30 cm 重合度 **93.3%**、RMSE **11.5 cm**，图外 500 帧 **0 误锁**）；含退化度特征值检测（`deg_lambda_min`）。 |
| **局部避障与运动控制** | **`local_traversability_25d` + Nav2 (`Theta*` + `MPPI`)** | 融合 10 Hz LiDAR 与 15 Hz RGB-D 生成 `10 m × 10 m @ 0.10 m` 滚动 2.5D 可通行性地图；配合自研 `forward_tangent_smoother` 与 `lite3_base_bridge`（遥控优先接管、倾角/看门狗急停）。 |
| **语音与语言导航** | **Silero VAD + Sherpa-ONNX + Qwen3.5-4B + Fun-CosyVoice3-0.5B** | 全离线本地运行；支持中文/双语流式语音唤醒、打断、意图解析与防幻觉 Guard 校验，基于人工标注的语义地标（`annotations.yaml` / `semantic_places.json`）完成自然语言指点导航。 |

---

## ✅ 当前已实现的功能

- **一键在线建图与多会话增量续建**：通过浏览器 8770 控制台启动建图，实时预览建图进展；可在已有地图上先自动双锁重定位再增量扩展新街区（`v1 → v2 → ... → v5`），自动保留并更新历史地标标注。
- **全天候跨天零先验重定位**：无需手动在地图上点初始位置，开机移动 2–4 米即可通过纯 3D 激光 BTC + 瓦片 ICP 完成厘米级双锁定位；亦支持语音/UI 触发三阶段安全自动重定位（`auto_relocalizer.py`）。
- **浏览器端地图标注与管理**：在 Web 控制台内直接查看地图、编辑命名地标（位置 + 到达朝向）、管理多套地图包（`map_bundle.v2`）。
- **室外复杂场景自主导航与动态避障**：支持点击目标点或语音下达目的地，自动完成全局路径规划与近距动态行人、骑行者、车辆及路缘实时绕障。
- **全本地语音对话与安全控制**：支持语音指令导航、急停/暂停、查询可去地点、播报状态；建图与本地 LLM 推理通过互斥策略安全共享 Thor GPU 显存。
- **兼容保留的工程工具链**：完整保留了原始传感器同步录制工具（`external/build_bench`）、离线回放与精度评测脚本（`tests/`）以及所有上游魔改补丁（`patches/`）。

---

## 🚀 工程部署与运行说明

### 1. 运行环境要求
- **硬件**：NVIDIA Jetson AGX Thor（或其他 Ubuntu 24.04 ARM64 + CUDA 平台）
- **系统与中间件**：Ubuntu 24.04 + **ROS 2 Jazzy** + Fast DDS（配置见 `application/config/field_fastdds.xml`）
- **C++ / 系统依赖**：
  ```bash
  sudo apt update && sudo apt install -y \
    build-essential cmake git python3-venv python3-colcon-common-extensions \
    libeigen3-dev libpcl-dev libopencv-dev libceres-dev libtbb-dev \
    libyaml-cpp-dev libgtsam-dev libzstd-dev libnanoflann-dev \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-tf2-ros \
    ros-jazzy-cv-bridge ros-jazzy-pcl-conversions
  ```

### 2. 编译 ROS 2 工作空间
> 建议将仓库放到 `/home/zhaolab/outdoor_navigation`（与默认配置一致；传感器桥接已兼容仓库内置的 `external/build_bench/`）。

```bash
source /opt/ros/jazzy/setup.bash
cd outdoor_navigation

# 1) 先编译导航 Agent 接口与节点
cd navigation_agent
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd ..

# 2) 编译第三方改造包与主应用（含 fast_livo、hesai_sdk、btc_slam、nav2_field_plugins）
colcon build --symlink-install \
  --base-paths third_party/fast_livo third_party/hesai_sdk third_party/rpg_vikit \
               third_party/ros2_numpy third_party/topic_tools \
               application application/btc_slam application/nav2_field_plugins \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 3) 编译原生 LiDAR 桥接节点（nonmotion_lidar_bridge）
cmake -S application/native_sensors -B build/native_sensors -DCMAKE_BUILD_TYPE=Release
cmake --build build/native_sensors -j$(nproc)
```

### 3. 配置 Python 虚拟环境
```bash
# 语义分割与 GPU 推理环境 (.venv_gpu)
python3 -m venv .venv_gpu && .venv_gpu/bin/pip install -r application/requirements_gpu.txt

# 奥比中光相机桥接环境 (.venv_camera)
python3 -m venv .venv_camera && .venv_camera/bin/pip install -r application/config/camera_requirements.txt

# 本地流式语音环境 (.venv_voice)
python3 -m venv .venv_voice && .venv_voice/bin/pip install -r application/voice/requirements.lock.txt
```

### 4. 下载模型权重（未随仓库上传）
按如下目录存放对应开源权重即可开箱即用：
- `models/segformer_b0/`：[`nvidia/segformer-b0-finetuned-cityscapes-1024-1024`](https://huggingface.co/nvidia/segformer-b0-finetuned-cityscapes-1024-1024)（BTC 语义建图必需）
- `models/voice/`：Silero VAD (`silero_vad.onnx`)、Sherpa-ONNX Streaming Zipformer/Paraformer ASR、Fun-CosyVoice3-0.5B
- `/home/zhaolab/models/Qwen3.5-4B/`（或按 `application/web_console/model_runtime.py` 配置）：Qwen3.5-4B 权重，供 vLLM 容器加载

### 5. 启动机器狗 Web 控制台（推荐入口）
```bash
# （可选）首次配置 PTP/Chrony 硬件时间同步服务
bash application/scripts/install_time_sync_service.sh

# 启动 8770 Web 控制台（自动加载 field_fastdds.xml 与独立 ROS_DOMAIN_ID）
bash application/web_console/run.sh
```
随后通过 SSH 端口转发或局域网浏览器访问 `http://<thor-ip>:8770`，即可在网页端完成：
**传感器自检 → 新建/续建地图 → 标注地标 → 加载地图并移动完成 BTC 双锁重定位 → 选点或语音启动自主导航**。

---

## 📂 仓库目录结构

```text
.
├── application/                  # 核心应用层
│   ├── btc_slam/                 # C++17 BTC 激光建图、多会话续建与瓦片重定位 ROS 2 包
│   ├── web_console/              # 8770 浏览器控制台（工作流、模型互斥、语音桥接、自动重定位）
│   ├── live/                     # 实时传感器桥接（自适应昼夜相机、IMU、PTP 时钟同步）
│   ├── native_sensors/           # 原生 Hesai JT128 LiDAR ROS 2 桥接
│   ├── native_nav/               # SegFormer-B0 CUDA IPC 语义分割服务（semantic6 / scheme_a）
│   ├── nav2_field_plugins/       # Nav2 室外切线平滑等定制 C++ 插件
│   ├── outdoor_navigation/       # 2.5D 局部可通行性避障、定位健康状态机、安全策略与地图管理
│   ├── voice/                    # 本地流式 VAD + ASR + CosyVoice3 TTS 语音引擎
│   ├── config/ & launch/         # 外参、Fast DDS、Nav2、相机与系统启动配置
├── navigation_agent/             # 语言导航 Agent（Qwen 工具调用、Guard 校验、Lite3 底座桥接与 Nav2 配置）
├── third_party/                  # 经过深度改造的上游依赖源码（fast_livo、hesai_sdk、CosyVoice 等）
├── external/build_bench/         # 原始传感器同步采集脚本、IMU/PTP 时钟同步库与默认传感器配置
├── patches/                      # 所有上游改造的独立可溯源补丁与提交记录
├── docs/                         # 架构原理、交接手册、LIO 滤波报告与演示媒体资源
└── tests/                        # 离线回放、标定审计、避障仿真与单元测试脚本
```

---

## 📖 延伸文档

- [系统目录与文件职责 (`structure.md`)](structure.md) · [接口契约 (`api.md`)](api.md) · [开发规范 (`AGENTS.md`)](AGENTS.md)
- [Web 控制台操作指南 (`application/web_console/README.md`)](application/web_console/README.md)
- [JT128 `plane_grow_z2` LIO 滤波说明 (`docs/plane_grow_s2_lio_notes.md`)](docs/plane_grow_s2_lio_notes.md)
- [语音交互与流式合成设计 (`docs/voice_interaction_design.md`)](docs/voice_interaction_design.md)
- [语言导航 Agent 交接手册 (`docs/机器狗语言导航 Agent：开发交接手册.md`)](docs/机器狗语言导航%20Agent：开发交接手册.md)
