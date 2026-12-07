# GPU and terrain: current implementation and evidence

Workspace: `/home/zhaolab/outdoor_navigation`. Evidence below is from saved indoor data and isolated mechanism checks. It does not establish live-sensor integration, terrain/semantic accuracy or robot feasibility.

## Environment and source

- Ubuntu24.04 ARM64; ROS2 Jazzy, RTAB-Map0.23.13, grid_map_pcl2.2.2.
- `.venv_gpu`: NumPy1.26.4, cupy-cuda13x13.6.0, torch2.13.0+cu130, CUDA wheels13.0.3, transformers4.57.3. Exact runtime lock: `application/requirements_gpu.txt`; cached wheel/source manifests and model weights are retained. SegFormer-B0 revision and hashes: `patches/segformer_source.json`.
- `third_party/elevation_mapping_cupy`: independent Git baseline `upstream-v2.2.0` for official `f618dd8b2eb49db511601c0db780d073434859e2`; modified commit `50c4bf58869bd88dfe88aab1400170c464457241`. Official MEM classification source is `20a8a26b67a995b43eb44c23568854d1fed82a52`. Complete diff, hashes and copied-file provenance remain in `patches/elevation_mapping_cupy_mem.patch` and `elevation_sources.json`.
- `ros2_numpy` is the official Box-Robotics Jazzy source recorded in that manifest. GPU libraries are selected by `application/scripts/gpu_env.sh`; no GPU-driver change is part of this application.
- The original installation encountered an unrequested board reboot during dpkg; the cause was not established and package configuration later completed. Installation/debug logs have been removed under `tests/cleanup_manifest.json`; this historical limitation is retained here.

## Current operations

```bash
cd /home/zhaolab/outdoor_navigation
bash application/scripts/build_elevation.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source application/scripts/gpu_env.sh
```

The build script builds `elevation_map_msgs`, `ros2_numpy` and `elevation_mapping_cupy` and restores the native entry script's executable bit before symlink installation. The application launch supplies the actual test-only or accepted external transforms; `application/config/extrinsics.yaml` remains intentionally absent. Current offline replay and save commands are in `tests/README.md` and `application/README.md`.

The apt RTAB binary has native `RTABMAP_GRIDMAP` disabled. `application/launch/global_elevation.launch.py` instead uses actual `grid_map_pcl_loader_node` on optimized `global_ground.pcd`, saves its native bag, and publishes the native and derived GridMaps. Installed defaults are0.1m, at least4 points/cell and lowest point-cluster mean. The simplified raster remains a separately named analysis product.

## Retained final evidence

- `tests/output/rtab_full192_stack_v3`: final192s run,936 local-map messages. End-of-probe six class layers each have6107 finite cells. Later native local MCAP saves have23606 finite height cells and6649 finite cells per class. These are different save times; source data and summaries are retained.
- `maps/rtab_full192_frozen_v3`: final RTAB/semantic snapshot and actual native global grid,53820 total cells and7890 finite height cells at0.1m. The directory retains native bag, numerical arrays, summaries and rendered elevation.
- `tests/output/rtab_relocalization_tail_stack_ack_v3`: final same-recording localization with local height/class fusion enabled. This is an interface demonstration, not cross-session localization accuracy.
- `tests/elevation_mem_smoke.py` and `tests/output/elevation_mem`: retained isolated two-point mechanism evidence for official class averaging, unchanged height/variance during classification, measured-height rejection, map shifts, unknown cells and probability export. It is not a dataset accuracy result.
- Earlier CUDA/NVRTC, cv_bridge and saved-frame SegFormer checks succeeded during installation. Their one-off scripts/logs and earlier short replay outputs were removed after the final full stack superseded their operational role. No test was rerun during cleanup.

## Limits

Class updates require valid observed height within0.15m; they do not re-fuse depth into geometry. Exact acquisition-time TF is required; absent transforms skip observations. The map executor is serial and the official TF listener has its own node/thread. Native height variance still omits LIO pose covariance; RTAB's graph variances are fixed assumptions. Neural traversability and Cityscapes probabilities are unvalidated estimates. NVIDIA OpenCV4.8 development files coexist with ROS OpenCV4.6 runtime; successful prior execution does not establish ABI consistency. Physical camera mounting extrinsics remain unaccepted. The full result and timing boundaries are in `logs/map_integration/REPORT.md`.
