# Offline workflows and evidence

Use a dedicated ROS domain and new output directory for explicitly authorized replay. Keep original indexed data in `/home/zhaolab/Data/benchmark_data` read-only. Do not start sensors, motion, or shared services from these workflows.

## Reuse and conversion

| Recording | Reusable directory below `tests/output` | Scan index |
|---|---|---|
| 192 s | `outdoor_walk01_full_v2/` | `decoded/scans.csv` |
| 300 s | `lite3_300s_input/` | `corrected_scans.csv` |
| 480 s | `lite3_480s_input/` | `decoded/scans.csv` |

Each directory contains the converted bag. Decode or convert only if a needed input is missing:

- `rebuild_recording_timing.py` produces integer-UTC-ns CSVs keyed by original row/packet index. Use the [timing report](output/recording_timing/REPORT.md) to select the matching corrections.
- `convert_recording.py` reads `DATASET`, `RUN_NAME`, `START_UTC_NS`, `DURATION_SECONDS` and optional `IMU_TIMING_CSV`, `RGB_TIMING_CSV`, `DEPTH_TIMING_CSV`, `LIDAR_TIMING_CSV`. Use a new run name. `DECODE_ONLY=true` emits decoded LiDAR; `DECODE_PCAP=false` reuses decoded input. The window and message headers use measurement time. Bag scheduling uses the recorder's host monotonic receive time for IMU and camera, shifted to approximate UTC using the first IMU row's host UTC-minus-monotonic offset. Same-stream ties retain CSV order; equal or backward measurement stamps still reach subscribers in receive order. LiDAR schedules at scan end as a proxy, not a recovered PCAP receive time; its header still denotes scan start.
- The Hesai `outdoor_decode` target comes from the pinned SDK and complete patch in `../patches/hesai_sdk_source.json` and `../patches/hesai_sdk.patch`. `decoded/scans.csv` indexes packed 26-byte little-endian points: x/y/z/intensity float32, UTC seconds float64, ring uint16. `complete_scan=0` marks partial edge scans.
- `inspect_recording_bag.py` checks actual saved message fields and timestamps. Camera depth uses the rectified color grid, `32FC1` meters and zero for missing depth. Intrinsics/internal alignment are device calibration; body-to-camera candidates are separately estimated.

## Replay and export

### LIO: raw-input streaming replay

`run_lio_replay.sh` now reads an original recording, not a decoded bag:

```bash
cd /home/zhaolab/outdoor_navigation
LIO_DATASET=/home/zhaolab/Data/benchmark_data/20261113_104031_698724_outdoor_walk \
LIO_PLAY_RATE=1 bash tests/run_lio_replay.sh
```

The current 720 s recording is also the script's default. It starts FAST with the unchanged JT128 YAML (including IMU500), the **existing** `build/native_sensors/nonmotion_lidar_bridge`, a probe and `replay_lio_inputs.py`. No physical sensors, PTP control, RTAB, models or motion are started. Default isolation is ROS domain 73 and loopback UDP `127.0.0.1:23680`; `LIO_BAG_PATH` is rejected rather than silently selecting the old path.

The shared JT128 production default is now max3 / stride4 / adaptive60k / LRU60k, with z>8 m AND elevation>30° cropping and IMU500. An experiment can override the cap with `LIO_MAX_ITERATIONS=5`; the runner writes and launches `effective_parameters.yaml` without editing production. Omit overrides to use current shared defaults. Historical run snapshots retain their original settings.

Point-budget experiments additionally accept `LIO_POINT_STRIDE=6` and `LIO_TARGET_POINTS_PER_SECOND=40000.0`; these modify only the effective test YAML. `observe_run.py` records the overrides. After manually interrupting an experiment, verify that its sender children as well as its ROS processes have exited before reusing the domain/UDP port; the 2026-11-13 cancellation exposed orphaned senders, which were explicitly cleaned before the valid run.

ONLY_LIO spatial cropping defaults to enabled at 8 m / 30°. Each override is independent: `LIO_HIGH_CROP_ENABLED=false` disables cropping; `LIO_HIGH_CROP_MIN_Z=10.0` restores the completed crop experiment's height; `LIO_HIGH_CROP_MIN_ELEVATION_DEG` changes its angle. The runner replaces existing keys rather than appending duplicates. Cropping deletes points satisfying **both** geometric conditions in raw LiDAR coordinates, after native scan-end/IMU synchronization and before deskew. Source scan times, retained-point order and native timing gates are unchanged. `[LIO_CROP]` logs counts and separate crop/IMU time. This is an explicit user-selected spatial filter, not a data-quality admission rule. The observer records the shared parameter snapshot plus environment overrides; its `algorithms_modified` flag denotes whether this project spatial filter is enabled, including via defaults.

- LiDAR: existing recorder `PcapReader`/Ethernet parser extracts recorded UDP2368 payloads in numeric PCAP-part/record order. A separate sender process paces them using PCAP capture timestamps, then the same live SDK socket, parser, scan assembly, corrections and ROS publisher run online. Payloads, duplicate/late packets and missing-packet gaps are not repaired. PTP packets are not replayed. There is no predecoded point-cloud input or custom EOF partial-cloud flush.
- IMU: a separate publisher merges saved probe replies and raw-payload rows by recorded host monotonic receive order. It calls the **same current `ImuClock`** as live, using only probe history already received at that point. Stored `mapped_utc_ns` is logged for comparison, not used as the header; no future-anchor interpolation or timing sidecar is applied. Device fits start from the first saved measurement because the original pre-recording warm-up measurements are unavailable. Units and `base_link` match the existing live bridge.
- A third process (the controller) publishes `/clock` from replay wall elapsed time, independently of input backlog. Late scheduled events are delivered without changing the original schedule. No source-time crop, quality admission or subscriber-ack gate is introduced. Independent IMU/LiDAR processes avoid an IMU DDS stall artificially pausing LiDAR input.
- `LIO_RUN_OUTPUT` defaults to a new timestamped directory under `tests/output`. It contains `raw_replay.json`, sender counts/scheduling lateness, `imu_input.csv` (raw tick, saved/replayed header and reception time), SDK/LIO logs and the existing trajectory probe. Input completion is not LIO acceptance. `LIO_DRAIN_SECONDS` defaults to 20 after both input streams finish; this finite drain does not prove every queued observation was consumed.

The 2026-11-13 LIO-only 1× run of the complete latest 720 s capture finished normally. [Machine-readable results and exact native errors](output/raw_720_20261113/lio_only_streaming/summary.json) · [XY/Z](output/raw_720_20261113/lio_only_streaming/trajectory.png) · [Timing/freshness](output/raw_720_20261113/lio_only_streaming/timing_freshness.png) · [CPU/RSS](output/raw_720_20261113/lio_only_streaming/cpu_rss.png).

| Measurement | Result |
|---|---|
| Input | 3,232,151 original UDP packets sent; 144,090 raw IMU samples published; no predecoded clouds |
| Pose continuity | 7,153 finite, strictly increasing poses; max source interval 105.89 ms |
| FAST `handleLIO` time | Mean 62.64 ms; P95 78.56 ms; max 119.26 ms; 4/7,153 frames >100 ms; 93.42% >50 ms; excludes input preprocessing and IMU propagation/deskew |
| Observed odometry source age | Mean 53.90 ms; P95 67.67 ms; max 285.68 ms, then recovered; not pure queue delay |
| FAST process | CPU mean 156.2% of one core; RSS peak 1,339.2 MiB; OMP=4, no CPU affinity restriction |
| Native rejection logs | Five nonfatal `imu loop back` errors; timing/size matches duplicate raw ticks or a 1 ms raw-tick reversal; no gate changes |

`raw_720/observe_run.py` wraps the runner with source-age and `/proc` sampling; `raw_720/analyze_lio.py` generates the figures and statistics. Resource-tree sums include input senders and observers, and RSS sums double-count shared mappings. There is no ground truth, so trajectory continuity is not an accuracy result. Sent UDP count is not an SDK packet-reception audit. Loopback cannot recreate original NIC/CPU/DDS scheduling, and replay does not calibrate cross-sensor accuracy.

The LIO+RTAB raw720 test below has now run. Its camera input adapter is `raw_720/rgbd_geometry.py` / `replay_rgbd.py`: it reconstructs SDK frames from raw PNG plus saved calibration, runs the **same installed Orbbec AlignFilter** as the live camera, then applies the same RGB-linear/depth-nearest rectification. The timed publisher processed all 10,794 framesets through the native SDK and emitted both image streams; no hardware was opened. It does not use the offline converter's hand-written depth projection. Recorded global timestamps remain ROS source stamps, while recorded common reception times reconstruct framesets and schedule arrivals; USB transport, camera exposure and the SDK's original clock-estimator state cannot be replayed from PNG/CSV.

#### 500 s freshness transient: existing-log audit

`raw_720/analyze_spike.py` joins adaptive-sampling, native iteration, frame-stage, LRU and input/output observations. [Plot](output/raw_720_20261113/lio_only_streaming/spike_500s.png) · [Window statistics and limitations](output/raw_720_20261113/lio_only_streaming/spike_analysis.json) · [Per-frame table](output/raw_720_20261113/lio_only_streaming/frame_details.csv).

- At source 503.082 s, reported odometry age peaks at 285.684 ms. Incoming LiDAR age remains approximately 100–106 ms because its header is scan **start**; odometry is stamped at scan **end**. Compare changes, not their absolute values. IMU dispatch lateness at 500–504 s is at most 1.166 ms. No native IMU rejection occurs during this peak; the next one is at replay 519.240 s.
- During 502–503 s, input scan interval averages 100.308 ms while observed odometry output interval averages 109.839 ms: about 9.53 ms of age accumulates per scan. `handleLIO` averages 98.745 ms, including 61.796 ms estimation and 24.910 ms map update; LRU adds only 2.409 ms within the total. The source-age peak is a temporary multi-frame backlog, not one 286 ms algorithm frame. Work falls after 503 s and the backlog recovers around 505 s.
- `LIVMapper.cpp:698–719` executes callbacks/preprocessing, synchronization, `processImu()`, then `handleLIO()`. Its timer starts at line 440; odometry publishes at line 534, before map update/LRU/cloud publication. Inter-output intervals minus the previous timed suffix/current prefix leave about 11.07 ms at 502–503 s. This is an **untimed-gap proxy** including scheduling/observer jitter, not a measured IMU-stage duration.
- Spatially retained points stay near 6,000 (6,013 at 502–503 s); the peak is not an explosion of retained points. At 495–500 s the sampling leaf saturates at its 0.5 m maximum and retains about 6,304 points. Upstream stride/blind-filtered points remain about 22–23k, so the 6k matching target does not bound earlier deskew work or dense publication.
- Native estimation runs five iterations in 6,758/7,153 frames (94.48%). `voxel_map.cpp:399–529` repeats transforms, covariances, plane association and weighted Jacobian assembly; existing stop thresholds are 0.01 degrees and 0.15 mm. Per-point shared locks remain unchanged as requested. Candidate follow-ups are invariant per-point computation caching, measured matrix/plane-update simplification, then separate native max-iteration and point-budget experiments. No algorithm changes or new runs were performed for this audit.
- Whole-machine CPU is about 26% and swap is unused during the peak, but there is no per-thread, CPU-frequency or internal-search profile. A few brief read-only SDK inspections occurred during the original run. Extra traversal/plane fitting, lock/cache effects and scheduling are unresolved contributors to the increased stage cost; do not claim scene complexity or hardware isolation as established fact.

#### Maximum iterations 5 versus 3

Full 720 s 1× raw-stream replay with only the cap overridden completed with 7,153 exact-source-time-matched poses and five native nonfatal IMU rejections. Mean/P95 native `handleLIO` time fell 62.64/78.56 → **48.15/61.83 ms**; observed age peak fell 285.68 → **77.54 ms**. FAST CPU mean fell 156.2% → 129.8% of one core; RSS peak stayed near 1.31 GiB. No timed frame exceeded 100 ms, but 36.84% still exceeded 50 ms; the timer excludes callbacks and IMU deskew.

This is **not a verified lossless change**: a localized 14–20 s divergence leaves about 3.4° heading disagreement; paired XY separation peaks at 9.30 m and ends at 2.80 m. Height disagreement peaks at 0.449 m. Baseline max-5 is not ground truth. At that experiment time production stayed at 5; the user subsequently selected 3 as the shared default. No algorithm repair was made during that comparison. [Report, exact setup and next diagnostic](output/raw_720_20261113/iteration_comparison/REPORT.md) · [XY/Z](output/raw_720_20261113/iteration_comparison/trajectories.png) · [500 s timing](output/raw_720_20261113/iteration_comparison/timing_500s.png) · [Early divergence](output/raw_720_20261113/iteration_comparison/early_divergence.png).

`raw_720/analyze_lio.py` accepts `LIO_ANALYSIS_OUTPUT`; `raw_720/compare_iterations.py` compares the two top-level configured run directories, including per-iteration residuals, source-time pairing, initial-only alignment, body-relative increments and the early divergence. Synthetic identity/yaw/translation matching checks pass. Actual state increments are not logged; residual changes alone do not prove convergence.

#### Point budget at max 3: stride4/60k versus stride6/40k

The full clean run `lio_iter3_stride6_40k_clean` produced 7,153 continuous poses and five native nonfatal IMU rejections. Native mean frame time fell **48.15 → 41.90 ms**, but P95 rose **61.83 → 68.23 ms**. Actual retained rate was **45,893 points/source-s**, not 40k: 44.30% of frames hit the unchanged 0.5 m leaf limit. Best planar shape fit gives XY P95 0.114 m separation, while unfitted relative-height disagreement reaches **1.993 m**. These are differences from the max-3 reference, not truth errors.

A new output-delay tail starts around 673 s, peaks at **2.909 s**, and also appears in body-cloud delivery despite all native frame times below 100 ms. Source continuity passes, but timing outside the measured stage/delivery remains unresolved; no algorithm fix/default change was made. [Report](output/raw_720_20261113/sampling_comparison/REPORT.md) · [XY/Z](output/raw_720_20261113/sampling_comparison/trajectories.png) · [Actual point budget](output/raw_720_20261113/sampling_comparison/points.png) · [Late delivery](output/raw_720_20261113/sampling_comparison/late_delay.png). `raw_720/compare_sampling.py` reuses native-log parsing and distinguishes initial alignment from whole-path planar shape fitting.

#### Raw720 LIO + RTAB online mapping with current defaults

`raw_720/run_mapping.sh`, wrapped by `observe_run.py`, uses the workbench launch and online overlay with raw SDK LiDAR/IMU plus `replay_rgbd.py`. Full 1× completed input, 7,153 continuous LIO poses, 4,301 classified-once nodes (3,619 intermediate), 387 online formal-grid publications and one identical final/save raster. Mean/P95 LIO frame 64.15/83.07 ms; peak source age 153.32 ms. Streaming map gap peaked 5.72 s, held-map age 10.05 s. The 20 s post-input drain is excluded from online-lag statistics. RTAB peak RSS 15.33 GiB. Model was explicitly stopped; independent Hydra compilation overlapped the beginning.

Finalization and SQLite quick_check passed, but RTAB shutdown repeated `double free or corruption (fasttop)` / exit -6; the status relay also raised `ExternalShutdownException`. Runner exit 3 deliberately prevents package registration. No algorithm fix/replay retry was made. All owned processes exited and replay UDP port is free. [Report and XY/Z/maps](output/raw_720_20261113/lio_rtab_crop8_online/REPORT.md). `analyze_mapping.py` provides combined figures; `analyze_lio.py` also accepts launch-prefixed native errors.

#### RTAB shutdown dependency diagnosis

`shutdown_library_probe.py` preserves the pre-fix mixed-OctoMap reproduction. Thor now builds the online wrapper with matching 1.9.7 libraries/headers; load-only exit passes. `shutdown_lifecycle_probe.py` verifies the real workbench RTAB group with empty isolated databases and no data input: all three nodes exit normally, and native external-context shutdown returns cleanly. Raw720 shutdown sends SIGINT to launch supervisors, not their whole groups (avoids duplicate signals interrupting cleanup). Launch now records native child start/exit outcomes, registration consumes those outcomes, shutdown waits are bounded, observer propagates runner failure, and overlay load failure stops immediately. `test_shutdown_integration.py` passes 11 mocked/no-node tests; no ROS/data run during active Hydra. Full-data replay has not been repeated. [Diagnosis, deployed fix and minimal acceptance](output/rtab_shutdown_audit/REPORT.md).

#### Joint height and elevation crop at max3/stride4/60k

The full720 raw-stream run `lio_iter3_stride4_60k_crop_z10_a30` preserved all 7,153 baseline source stamps and pre-crop point counts. Mean/P95 `handleLIO` was **27.73/31.88 ms**, versus uncropped max3 **48.15/61.83 ms**; crop itself averaged **0.065 ms** and removed 12.21% of points by count. Source age peaked at 68.76 ms, with five expected native nonfatal IMU rejections. Early heading disagreement of about 4.8° and max 1.44 m Z difference prevent a lossless-accuracy claim. A pre-existing resident model/background-load difference was recorded; no isolated same-binary rerun was made. This experiment used **10 m**, whereas the subsequently selected production default uses **8 m**; the latter subsequently ran in the combined LIO+RTAB test above (different workload, not a matched LIO-only timing comparison).

`raw_720/compare_height_crop.py` reuses the existing parsers and source-time comparison. `raw_720/plot_lio_runs.py` evolves the previous three-group plot into a four-group comparison. [Report](output/raw_720_20261113/height_angle_comparison/REPORT.md) · [Four-group XY/Z](output/raw_720_20261113/four_run_comparison/trajectories.png) · [Four-group performance](output/raw_720_20261113/four_run_comparison/performance.png) · [Crop selection](output/raw_720_20261113/height_angle_comparison/crop_clouds.png).

#### LIO versus unaided IMU: only these two methods

User-selected scope is existing LIO versus pure IMU; **RGB-D visual odometry and RTAB were not run**. `raw_720/compare_imu.py` reads all 144,090 raw IMU rows and the causal source timestamps already used by the LIO replay. First 500 samples (2.494 s) initialize gravity direction/magnitude and a fixed gyro bias; initial velocity/position are zero. It then propagates midpoint gyro on SO(3), removes gravity and integrates acceleration/velocity by the trapezoidal rule. No vendor RPY updates, LiDAR, images, zero-velocity updates or endpoint corrections are used. Seven backward timestamp steps remain signed integration steps; no input reorder, rejection or timing repair is performed.

Only starting translation/yaw are aligned at the common first LIO pose; no path fitting or scale adjustment. The 7,153 common poses span 717.476 s. This is an independent unaided integration baseline, **not** an exact FAST source-code ablation: unlike native FAST's zero initial gyro bias, it estimates a fixed bias from the initialization window. Small timing anomalies and unknown sensor bias/calibration remain input limitations, not automatically repaired data.

| Time from common start | Horizontal separation from LIO |
|---|---:|
| 30 s | 21.23 m |
| 60 s | 114.79 m |
| 120 s | 589.72 m |
| End (717.48 s) | 35,221.66 m |

Final relative height is −583.90 m for pure IMU versus −3.17 m for LIO. This establishes that this raw unaided IMU baseline is not a usable replacement, not that FAST/LiDAR is the only possible odometry source. Robot proprioceptive position/velocity odometry was not recorded and has not been evaluated. Differences are not absolute ground-truth errors.

[XY/Z comparison](output/raw_720_20261113/imu_only/comparison_xy_z.png) · [First 60 s](output/raw_720_20261113/imu_only/comparison_first60s.png) · [Setup/results](output/raw_720_20261113/imu_only/summary.json) · [Analytic self-tests](output/raw_720_20261113/imu_only/validation.json). `raw_720/validate_imu.py` tests the actual integration block on stationary, tilted-stationary, constant-acceleration and yaw-rotation inputs. Offline Python integration took 3.86 s; this excludes IO/plots and is not a 1× live latency benchmark. Original IMU SHA256 remains `db728b44c014ad56ce5eed4f8ade88326dce548f4ca68b0d310be76548c26743`.

### Historical bag mapping and export

`run_map_replay.sh` retains the historical predecoded-bag mapping experiment: it starts the application and replays five source topics, without replaying derived depth points. Set `MAP_BAG`, `MAP_RUN_OUTPUT`, `MAP_DIRECTORY`, `ROS_DOMAIN_ID`, `MAP_RATE` and `MAP_IMU_INIT_SAMPLES` as needed. The map runner defaults to 500 real samples and five seconds of drain after EOF; use recording-specific settings from the report. `analyze_map_replay.py` joins outputs to the corresponding `MAP_SCANS` index. `export_test_map.sh` uses the same domain and run directory; set a fresh `FROZEN_MAP` and `MAP_TEST_ANNOTATIONS=false` for empty labels. Historical `map_policy`/adaptive harnesses remain evidence-specific and do not automatically switch to the new raw-input path.

Use `application/scripts/export_global_navigation.sh` for formal grid export, not an old experiment harness. Historical links under tests may resolve to formal map packages. Do not overwrite their targets or rerun fixed-output harnesses without reviewing paths.

## Evidence index

### Road / sidewalk boundary: raw720 three-frame diagnosis

`native_gap_diagnosis/run_curb_samples.py` reuses the existing native classifier on nodes 1546, 2510 and 3008 (about 190/330/470 s). It reads the saved database without writing it, uses raw odometry tilt for classification and optimized poses for map overlays. All six ground/obstacle totals match the original online `node_nav.csv`. `plot_curb_samples.py` creates the [RGB/depth/labels overview](output/curb_geometry_720/rgb_depth_labels.png) and [focused curb evidence](output/curb_geometry_720/curb_evidence.png); no semantic inference, full replay or parameter change.

In node 2510, manually selected upper/lower patches contain 140/70 native-ground voxels and share native flat cluster 0. Their leveled-height medians differ by 0.143 m (nearby patch comparison, not calibrated curb truth). The selected vertical face contains 27 obstacle voxels and 1 ground voxel, yet all three projected 0.30 m cells are Free in the saved map. Each cell also contains ground evidence. Thus this example is not solely a missing-obstacle classification failure: coarse XY projection and the existing weak-hit/stronger-free fusion policy cannot preserve this crossing boundary. A semantic correction should distinguish surface class from cross-surface reachability, rather than treating road and sidewalk as interchangeable ground. Three frames do not establish map-wide error rates or isolate every frame's fusion contribution. Machine-readable details: `output/curb_geometry_720/curb_face_evidence.json` and `online_count_comparison.json`.


| Question | Report |
|---|---|
| Does the repaired online wrapper work at 1×, including middle nodes and final save? | [Current 480 s replay](output/online_grid_replay_480/REPORT.md): updates work; 54.5 s input/map pause and OctoMap teardown abort remain |
| What failed in the latest native online grid field session? | [Field diagnosis](output/online_grid_latest/REPORT.md) |
| When did saved-map localization find an anchor in the field? | [Field localization audit](output/field_localization_latest/REPORT.md) |
| What do the 480 s online controls establish? | [Stride 2](output/online_stride2_480/REPORT.md) · [Middle-node workload](output/online_middle_480/REPORT.md) |
| Which geometric settings produce the current grid? | [Obstacle/grid comparison](output/navigation_obstacles/REPORT.md) · [C bundle report](../maps/lite3_480s_stride4/REPORT.md) |
| What controls FAST processing load and map cleanup? | [Adaptive sampling](output/adaptive_lio/REPORT.md) · [Map retention](output/map_policy/REPORT.md) · [480 s stride 4](output/map_policy/480s_stride4/REPORT.md) |
| How does offline localization vary by revisit/viewpoint? | [Cross-recording](output/cross_session_480map_300query/REPORT.md) · [Held-out windows](output/heldout_localization/REPORT.md) |
| What are the limits of camera-to-body candidates? | [Static audit](output/camera_extrinsic_joint_audit/REPORT.md) · [Dynamic audit](output/camera_extrinsic_dynamic_audit/REPORT.md) |
| How were early offline results produced? | [192 s implementation](../IMPLEMENTATION_REPORT.md) · [300/480 s replay](../logs/new_recordings/REPORT.md) |
| How do native terrain sampling and fill behave? | [Sampling](output/terrain_sampling/REPORT.md) · [Inpainting](output/terrain_inpainting/REPORT.md) |
| What did the static NavFn preview test? | [Route preview](output/route_preview/REPORT.md) |

Individual reports own settings, results and limitations. Preserve reusable input bags, source/provenance records, final artifacts and compact evidence; do not create another run merely to replace an index.
