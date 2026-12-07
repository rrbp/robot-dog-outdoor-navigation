<div align="center">

# 🐕 Outdoor Quadruped Robot Autonomous SLAM, Relocalization & Language Navigation
### 室外四足机器狗自主建图、定位与语音导航系统

[简体中文](README.md) | **English**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Platform](https://img.shields.io/badge/Platform-Jetson%20AGX%20Thor%20(ARM64)-76B900?logo=nvidia&logoColor=white)](https://www.nvidia.com/)
[![Robot](https://img.shields.io/badge/Robot-DeepRobotics%20Lite3-0A66C2)](https://www.deeprobotics.cn/)
[![LiDAR](https://img.shields.io/badge/LiDAR-Hesai%20JT128%20(128--beam)-orange)](https://www.hesaitech.com/)

A full-stack autonomous outdoor navigation system for quadruped robots in complex campus/park environments. It integrates **foliage-filtered FAST-LIVO2 odometry**, **illumination-invariant BTC 3D LiDAR mapping & zero-prior relocalization**, **semantic dynamic-filtered 0.10 m mapping with multi-session continuation**, **real-time 2.5D obstacle avoidance (Nav2 Theta\* + MPPI)**, and a **fully local streaming voice + Qwen LLM navigation workbench**.

</div>

---

## 🎬 Outdoor Field Demonstrations

> Clips captured during dusk campus field trials featuring low-light streetlights, oncoming cars, cyclists, pedestrians, and roadside parked vehicles.

<table>
  <tr>
    <td align="center" width="33%">
      <img src="docs/images/demo_dusk_vehicle.gif" width="100%" alt="Dusk navigation passing oncoming vehicle"/><br/>
      <sub><b>Dusk Cruising & Oncoming Vehicle</b><br/>Smoothly passes oncoming headlights while staying centered</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/images/demo_dynamic_avoid.gif" width="100%" alt="Dynamic cyclist and parked car avoidance"/><br/>
      <sub><b>Dynamic Cyclist & Parked-Car Avoidance</b><br/>Real-time 2.5D traversability grid + MPPI local control</sub>
    </td>
    <td align="center" width="33%">
      <img src="docs/images/demo_campus_arrival.gif" width="100%" alt="Campus intersection traversal and arrival"/><br/>
      <sub><b>Intersection Traversal & Smooth Arrival</b><br/>Reliable goal arrival in mixed dusk traffic</sub>
    </td>
  </tr>
</table>

<!-- To embed a native GitHub HTML5 video player with audio without bloating Git, edit this file on GitHub and drag-and-drop a <=10MB MP4 below:
https://github.com/user-attachments/assets/YOUR_VIDEO_ASSET_ID
-->

### Multi-Session Campus Mapping Results (BTC SLAM + Semantic Dynamic Filtering)

Across **5 incremental mapping sessions (`v1 → v5`)**, the system mapped **311 m × 229 m** covering three full campus blocks: **1,615 keyframes, 274 BTC keyframes, 166 confirmed loop closures, 5,864 m² of traversable road, and 999 m² of dynamic vehicles/pedestrians automatically removed**. The entire 3.39M-point Zstd-compressed tile map takes only **20.1 MB** and finalizes in **3.0 s**.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/campus_btc_overview_map.jpg" width="100%" alt="Color semantic overview map"/><br/>
      <sub><b>Semantic Overview Map (0.10 m resolution)</b><br/>White = traversable road / Cyan = LiDAR facades / Orange-Red = curbs & static obstacles</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/campus_btc_nav_grid.jpg" width="100%" alt="0.10m Nav2 occupancy grid"/><br/>
      <sub><b>Nav2 Static Navigation Grid (3110 × 2290 @ 0.10 m)</b><br/>Dynamic vehicles & pedestrians stripped for clean global planning</sub>
    </td>
  </tr>
</table>

---

## 🛠️ Hardware Platform & Sensor Suite

<div align="center">
  <img src="docs/images/robot_hardware.jpg" width="76%" alt="DeepRobotics Lite3 hardware payload"/>
  <br/>
  <sub>Right to Left: Orbbec Gemini 336L RGB-D Camera → Hesai JT128 128-beam LiDAR → USB Mic-Array Voice Module → NVIDIA Jetson AGX Thor</sub>
</div>

<br/>

| Component | Model / Spec | Role & Integration |
|---|---|---|
| **Quadruped Base** | **DeepRobotics Lite3** | Wired Ethernet + UDP base bridge (`dog_nav_base`, disarmed by default with strict RC takeover priority) |
| **Onboard Compute** | **NVIDIA Jetson AGX Thor** (Ubuntu 24.04 ARM64 / ROS 2 Jazzy / CUDA) | Runs the entire SLAM, segmentation, Nav2, Web Console, local LLM, and streaming voice stack onboard |
| **3D LiDAR** | **Hesai JT128** (128-beam 360°, 10 Hz) | PTP/PHC hardware time sync; feeds LIO odometry, BTC mapping/relocalization, and 360° obstacle detection |
| **Body IMU** | **Lite3 Onboard IMU** (200 Hz) | Affine host-clock synchronized via `build_bench` for tightly-coupled FAST-LIVO2 |
| **RGB-D Camera** | **Orbbec Gemini 336L** (640×480 @ 15 Hz) | Official SDK D2C alignment + adaptive day/night exposure control for semantic road/curb mapping & 2.5D avoidance |
| **Voice I/O** | **USB Conference Mic Array / Speaker** | Full-duplex local streaming voice command input & speech feedback |

---

## 🧠 System Architecture & Core Algorithms

```text
Hesai JT128 (10Hz) + Body IMU (200Hz)           Orbbec Gemini 336L (RGB-D 15Hz)
               │                                               │
               ▼                                               ▼
  FAST-LIVO2 (plane_grow_z2 foliage filter)     Adaptive Day/Night + SegFormer-B0 (semantic6)
      │                       │                                │
      │ odom → base_link      │ deskewed cloud                 │ semantic mask + aligned depth
      ▼                       ▼                                ▼
┌───────────────────────────────────────────────────────────────────────────┐
│                      btc_slam (C++17 / ROS 2 Jazzy)                       │
│  • Mapping (btc_mapping_node): BTC LiDAR LCD + GTSAM (iSAM2/GNC-LM)       │
│    + 0.10m 2.5D semantic micro-grid + multi-session continue + Zstd tiles │
│  • Localization (btc_localization_node): Zero-prior double-lock + Tile ICP│
└────────────────────────────────────┬──────────────────────────────────────┘
                                     │ map → odom + 0.10m /map
                                     ▼
┌────────────────────────────────────┴──────────────────────────────────────┐
│              Real-Time Avoidance & Language Navigation Stack              │
│  • Local Perception: local_traversability_25d (10m×10m @ 0.10m 2.5D grid) │
│  • Planning/Control: Nav2 Theta* + MPPI + custom forward-tangent smoother │
│  • Voice Agent     : Silero VAD → Sherpa-ONNX → Qwen3.5-4B → CosyVoice3   │
│  • Web Workbench   : Browser UI (:8770) for mapping, annotation & nav     │
└───────────────────────────────────────────────────────────────────────────┘
```

### Key Algorithms & Models

| Subsystem | Algorithm / Model | Engineering Highlights & Measured Results |
|---|---|---|
| **Continuous LIO Frontend** | **FAST-LIVO2** (LIO-only, 0.5 m voxels + 60k LRU window) | Custom **`plane_grow_z2`** range-image preprocessing (2D large-plane region growing + radial-slope ground tracing + low-zone smooth-normal filtering) removes ~80–86% foliage clutter, reducing 720 s two-lap Z-drift from ~5.2 m to **0.35–0.46 m** at **~11–25 ms/frame**. |
| **Mapping & Pose-Graph Backend** | **BTC (`btc_compact_p0`) + GTSAM (`iSAM2` + `GNC-LM`)** | Replaces visual RTAB-Map; Z-up ground projection + 5 m/60° spatial deduplication, supporting **multi-session Continue Mapping** with automatic landmark migration. |
| **2D Semantic Navigation Grid** | **SegFormer-B0** (`nvidia/segformer-b0-finetuned-cityscapes-1024-1024`) + 2.5D Micro-Grid | Dedicated CUDA IPC service (`semantic6`) separates dynamic pedestrians/vehicles, roads, curbs, and static structures; cross-session bidirectional voting exports **0.10 m** `nav_grid.pgm` in **~3 s**. |
| **Cross-Day / Day-to-Night Relocalization** | **BTC Zero-Prior Double-Lock + Tiled Point-to-Plane ICP** | Illumination- and viewpoint-invariant: across a **17-day daytime-to-dusk** shift, achieves double-lock in **~7.6 s** (~3.4 m travel) with **93.3%** 30 cm overlap, **11.5 cm** RMSE, and **0 false locks** over 500 out-of-map frames, guarded by degeneracy checks (`deg_lambda_min`). |
| **Local Avoidance & Control** | **`local_traversability_25d` + Nav2 (`Theta*` + `MPPI`)** | Fuses 10 Hz LiDAR + 15 Hz RGB-D into a `10 m × 10 m @ 0.10 m` rolling 2.5D grid; paired with custom `forward_tangent_smoother` and safety-hardened `lite3_base_bridge` (RC override, IMU tilt & watchdog guards). |
| **Voice & Language Agent** | **Silero VAD + Sherpa-ONNX + Qwen3.5-4B + Fun-CosyVoice3-0.5B** | 100% local onboard inference; supports streaming bilingual ASR, barge-in interruption, tool-calling with hallucination guard over named semantic landmarks (`annotations.yaml` / `semantic_places.json`). |

---

## ✅ Implemented Capabilities

- **One-Click Online Mapping & Multi-Session Continuation**: Launch mapping from the browser `:8770` workbench with live preview; seamlessly expand existing maps (`v1 → v5`) after BTC double-lock while preserving and adjusting saved landmarks.
- **All-Weather Zero-Prior Relocalization**: No manual initial pose needed — walk 2–4 m to achieve centimeter-level double-lock day or night, with an optional safety-guarded 3-stage voice/UI `auto_relocalizer.py`.
- **Browser-Based Map Annotation & Management**: Inspect maps, place named destinations (position + arrival yaw), and switch compact `map_bundle.v2` packages directly in the browser.
- **Autonomous Outdoor Navigation & Dynamic Avoidance**: Navigate by map click or natural-language voice command with real-time avoidance of curbs, parked cars, cyclists, pedestrians, and oncoming traffic.
- **Fully Local Voice Interaction & Resource Safety**: Voice-guided navigation, urgent pause/stop, place lookup, and status speech; GPU memory is safely arbitrated via mutual exclusion between mapping and local LLM serving.
- **Reproducible Capture & Evaluation Tooling**: Includes synchronized raw-sensor capture utilities (`external/build_bench`), offline replay/benchmark suites (`tests/`), and complete upstream diffs (`patches/`).

---

## 🚀 Engineering Deployment Guide

### 1. Environment Prerequisites
- **Hardware**: NVIDIA Jetson AGX Thor (or Ubuntu 24.04 ARM64 + CUDA host)
- **OS & Middleware**: Ubuntu 24.04 + **ROS 2 Jazzy** + Fast DDS (`application/config/field_fastdds.xml`)
- **System & C++ Dependencies**:
  ```bash
  sudo apt update && sudo apt install -y \
    build-essential cmake git python3-venv python3-colcon-common-extensions \
    libeigen3-dev libpcl-dev libopencv-dev libceres-dev libtbb-dev \
    libyaml-cpp-dev libgtsam-dev libzstd-dev libnanoflann-dev \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-tf2-ros \
    ros-jazzy-cv-bridge ros-jazzy-pcl-conversions
  ```

### 2. Build ROS 2 Packages & Native Bridges
> Placing the repo at `/home/zhaolab/outdoor_navigation` matches default configs; live sensor bridges automatically fall back to the bundled `external/build_bench/` on fresh machines.

```bash
source /opt/ros/jazzy/setup.bash
cd outdoor_navigation

# 1) Build navigation agent interfaces & packages
cd navigation_agent
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd ..

# 2) Build modified third-party repos & core application packages (fast_livo, hesai_sdk, btc_slam, nav2_field_plugins)
colcon build --symlink-install \
  --base-paths third_party/fast_livo third_party/hesai_sdk third_party/rpg_vikit \
               third_party/ros2_numpy third_party/topic_tools \
               application application/btc_slam application/nav2_field_plugins \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 3) Build native Hesai JT128 LiDAR bridge (nonmotion_lidar_bridge)
cmake -S application/native_sensors -B build/native_sensors -DCMAKE_BUILD_TYPE=Release
cmake --build build/native_sensors -j$(nproc)
```

### 3. Set Up Python Virtual Environments
```bash
# Semantic segmentation & GPU runtime (.venv_gpu)
python3 -m venv .venv_gpu && .venv_gpu/bin/pip install -r application/requirements_gpu.txt

# Orbbec RGB-D camera bridge (.venv_camera)
python3 -m venv .venv_camera && .venv_camera/bin/pip install -r application/config/camera_requirements.txt

# Local streaming voice stack (.venv_voice)
python3 -m venv .venv_voice && .venv_voice/bin/pip install -r application/voice/requirements.lock.txt
```

### 4. Download Model Weights (Excluded from Git)
Place the required open-source weights in the following paths:
- `models/segformer_b0/`: [`nvidia/segformer-b0-finetuned-cityscapes-1024-1024`](https://huggingface.co/nvidia/segformer-b0-finetuned-cityscapes-1024-1024) (required for BTC semantic mapping)
- `models/voice/`: Silero VAD (`silero_vad.onnx`), Sherpa-ONNX Streaming Zipformer/Paraformer ASR, Fun-CosyVoice3-0.5B
- `/home/zhaolab/models/Qwen3.5-4B/` (or path configured in `application/web_console/model_runtime.py`): Qwen3.5-4B weights for vLLM

### 5. Launch the Web Workbench (`:8770`)
```bash
# (Optional) One-time hardware PTP/Chrony time synchronization setup
bash application/scripts/install_time_sync_service.sh

# Launch the 8770 Web Console (loads field_fastdds.xml and isolated ROS_DOMAIN_ID)
bash application/web_console/run.sh
```
Open `http://<thor-ip>:8770` via SSH tunnel or trusted LAN to run:
**Sensor Check → New / Continue Mapping → Landmark Annotation → Load Map & BTC Double-Lock Relocalization → Point-Goal or Voice Navigation**.

---

## 📂 Repository Structure

```text
.
├── application/                  # Core robotic application stack
│   ├── btc_slam/                 # C++17 BTC mapping, continue-mapping & tiled relocalization
│   ├── web_console/              # :8770 browser console (workflow, GPU mutex, voice, auto-reloc)
│   ├── live/                     # Live sensor bridges (adaptive day/night RGB-D, IMU, PTP sync)
│   ├── native_sensors/           # Native Hesai JT128 LiDAR ROS 2 bridge
│   ├── native_nav/               # SegFormer-B0 CUDA IPC semantic service (semantic6 / scheme_a)
│   ├── nav2_field_plugins/       # Custom C++ Nav2 field plugins (forward tangent smoother)
│   ├── outdoor_navigation/       # 2.5D local traversability, localization state, safety & maps
│   ├── voice/                    # Streaming VAD + Sherpa-ONNX ASR + CosyVoice3 TTS runtime
│   ├── config/ & launch/         # Extrinsics, Fast DDS, Nav2, camera & system launch files
├── navigation_agent/             # Language navigation agent (Qwen tools, guard, Lite3 base bridge)
├── third_party/                  # Modified upstream packages (fast_livo, hesai_sdk, CosyVoice, etc.)
├── external/build_bench/         # Synchronized raw-capture utilities, IMU/PTP sync & sensor config
├── patches/                      # Traceable upstream patches & provenance records
├── docs/                         # Technical docs, architecture guides & README media assets
└── tests/                        # Offline replay, calibration audit, avoidance & unit test scripts
```

---

## 📖 Further Documentation

- [Directory Responsibilities (`structure.md`)](structure.md) · [Interface Contracts (`api.md`)](api.md) · [Working Rules (`AGENTS.md`)](AGENTS.md)
- [Web Console Guide (`application/web_console/README.md`)](application/web_console/README.md)
- [JT128 `plane_grow_z2` LIO Filtering Notes (`docs/plane_grow_s2_lio_notes.md`)](docs/plane_grow_s2_lio_notes.md)
- [Voice Interaction Design (`docs/voice_interaction_design.md`)](docs/voice_interaction_design.md)
- [Language Navigation Agent Handoff (`docs/机器狗语言导航 Agent：开发交接手册.md`)](docs/机器狗语言导航%20Agent：开发交接手册.md)
