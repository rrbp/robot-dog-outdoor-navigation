# Project structure

Board: `/home/zhaolab/outdoor_navigation`. The Windows mirror contains application source, patches, downloaded upstream sources and selected evidence, not every installed dependency or large map database.

```text
outdoor_navigation/
  AGENTS.md, README.md, api.md, structure.md   Rules, entry points, contracts, file index
  IMPLEMENTATION_REPORT.md                   Initial offline implementation and calibration
  lio_notes.md                               FAST-LIVO2 integration and provenance
  docs/
    map_package.md                           Persistent map bundle and consumers
    global_navigation.md                     Native geometry/fusion and localization
    rtabmap_default_comparison.md            Explicit options vs upstream defaults
    system_principles.md                     RTAB retrieval, registration, pose graph and storage
    system_principles_review.md              Source and evidence audit for the principles
    saved_map_structure.md                   Historical frozen database/terrain walkthrough
    downstream_annotation_plan.md             Earlier route/label integration study
    web_annotation_editor.md                 Legacy 8769 operations
    manual_annotation_editor.md              RViz offline annotation
    visualization.md                         8768 frozen views, RViz and DatabaseViewer
    lio_backlog_analysis.md                  Workload and timing analysis
  application/
    package.xml, setup.py                    ROS package and installed resources
    capture/                                 Direct board recording guide and shared time-sync client
    voice/                                   Standalone Zipformer → Qwen SSE → CosyVoice3 chat, no ROS/motion
      run.sh, install.sh, requirements*.txt    Foreground launcher, private offline environment and lock
      config.py, __main__.py                   Editable device/model settings and cancelable turn lifecycle
      asr.py, audio.py, tts.py                 Native recognizer/VAD, PortAudio/SoXR and dual-stream adapter
      README.md                               Commands, deployment checks and unverified hardware/runtime scope
    web_console/
      run.sh, server.py, static/              Workbench launcher, HTTP endpoints and browser UI
      workflow.py, console_session.launch.py Session ownership and ROS setup
      map_store.py                           Map catalog, raster and annotation revisions
      ros_bridge.py                          ROS grid, state, planning and finalization interface
      field_agent.py, planner_agent.py       Field handoff and preview/Agent calls
      model_runtime.py                       Explicit model lifecycle
    launch/
      system.launch.py                       Mode, feature switches, IMU and extrinsics
      mapping.launch.py                      RTAB, RGB-D sync, point cloud and local elevation
      saved_map_localization.launch.py       Map server and read-only saved-map localization
      global_planner.launch.py               Static NavFn entry
      annotation_editor.launch.py            Independent map and RViz editor
      global_elevation.launch.py             Native global height and derived layers
    outdoor_navigation/
      localization_state.py                  Native match events, alignment heartbeat and web TF
      launch_outcome.py                      Native launch child start/exit journal and map-registration outcome check
      navigation_startup.py                  Nav2 startup coordination
      annotations.py, map_catalog.py         Annotation source and semantic catalog export
      semantic_mapping.py                    Inference, keyframe snapshots and optimized placement
      terrain_layers.py, export_map.py       Derived local terrain and offline map exports
    config/
      rtabmap_b.yaml, nav_grid.yaml           Generic generation templates
      rtabmap.yaml                           Legacy RTAB profile
      extrinsics.example.yaml                Calibration format
      elevation*.yaml, sensors/              Local elevation and sensor inputs
    native_nav/
      online_navigation_map.cpp/.hpp         Native online local-grid cache, fusion and save
      export_nav_grid.cpp                    Offline native grid from fixed optimized graph
      export_optimized_graph.cpp             Read-only optimized graph export
      bind_nav_graph.cpp                     Bind fixed poses to derived DB's cache
      opencv_rtabmap.cmake                    Project-scoped OpenCV link selection
    native_sensors/                          Receiver-side hardware bridge
    scripts/
      field_env.sh, gpu_env.sh                Runtime environments
      build*.sh, install*.sh                 Application, wrapper, sensors and dependency builds
      run_saved_map_localization.sh          Standalone localization
      export_global_navigation.sh            Native offline grid and package finalization
      finalize_navigation_map.py             Grid/graph/DB binding and metadata
      request_global_path.py                 Explicit NavFn request and persisted result
      export.sh, freeze_map.py               Offline graph, semantic and terrain snapshot
      serve_annotation_editor.py             Legacy B annotation HTTP
      export_saved_viewer*, serve_saved_map.sh, view_*  Frozen visualizations
    rviz/, viewer/                           Display presets and legacy page templates
  maps/
    lite3_480s_b/                            B bundle used by legacy 8769
    lite3_480s_stride4/                      C bundle used by the outdoor field entry
    *_working/, *_frozen/                    Earlier map and terrain artifacts
    browser_index/                           Frozen visualization publication directory
    .web_console_staging/                    In-progress or failed workbench candidates
  runs/
    web_console/                             Runtime workbench session evidence
    planning/                                Explicit planning requests and results
  navigation_agent/                          Board-side field navigation stack
  tests/                                     Offline workflows, diagnostics and reports
    run_lio_replay.sh                         Original-recording LIO entry; owns only its replay processes
    replay_lio_inputs.py                      PCAP-paced UDP, causal IMU conversion and independent /clock
    lio_probe.py                             Trajectory/TF/cloud evidence from the selected LIO run
    shutdown_library_probe.py              Dependency-only OctoMap/RTAB shutdown reproduction; no nodes or map input
    shutdown_lifecycle_probe.py            Empty workbench node startup/exit and native ROS external-shutdown acceptance
    test_shutdown_integration.py           No-node tests for exit propagation, map registration, bounded stops and overlay failure
    raw_720/                                Raw-stream observer; LIO-only/comparison analysis; run_mapping.sh + analyze_mapping.py for raw SDK LIO/RTAB online test; SDK RGB-D replay
  patches/                                   Upstream version manifests and complete diffs
  third_party/                               Board-side upstream repositories
  upstream/, downloads/, tools/              Local upstream/download tooling and cache
  models/, .venv_gpu/, .downloads/           Model and board dependency artifacts
  build/, install/, log/, logs/              Build outputs and runtime evidence
```

The workbench mapping wrapper alone uses `install/online_mapping`. It is built from the pinned `third_party/rtabmap_ros_online/rtabmap_slam` source with the project patch; the system RTAB core is unchanged. `build/native_navigation` and `build/native_sensors` contain the regular native binaries. Some older test paths link to formal maps: resolve links before cleanup. See [tests/README.md](tests/README.md) for reusable data and evidence.

Voice assets: `third_party/CosyVoice` includes pinned Matcha-TTS; `models/voice` holds speech weights; `downloads/voice` holds local-first offline packages and transfer archives. `patches/cosyvoice_voice_source.json`, `cosyvoice_voice_cancel.patch`, `cosyvoice_voice_latency.patch` (after cancellation), `cosyvoice_voice_timing.patch` (after latency), `cosyvoice_voice_token.patch` (after timing; backbone-only speech decoding and linear-size effective masks), `cosyvoice_voice_hift.patch` (after token; bounded acoustic context and per-turn source state), `cosyvoice_voice_eos.patch` (model-specific EOS mask index), `qwen_voice_stream.patch`, and `voice_models.json` record provenance. `tools/prepare_voice_assets.py` prepares Windows-side assets; `tools/inspect_voice_dependencies.py` is import-only inspection (run with `env -u onnx_path`). Installation and inspection evidence is under `logs/voice_setup_20261113/`.

Temporary Thor voice test: `tests/voice_web/{server.py,run.sh,index.html,app.js}` provides loopback HTTP/WebSocket with a JSON-only monitor. `inference_process.py` owns the 8782 model/ASR worker and relays the existing protocol; `board_audio.py` attaches shared `Mic/Playback` in the separate 8781 device process (native low buffers); `check_board_audio.py` verifies the transport without devices. `segmentation.py` retains lossless native contexts/hops, and `flow_steps.py` applies per-reply first-4×6 then 10 steps; `check_flow_steps.py` verifies cross-context and cancellation reset. `diagnostics.py` saves synthesized-only PCM, text/speech tokens and stage timing; artifacts remain under `diagnostics/<session>/turn_NNNN/`. Existing fake protocol/timing/token/HiFT/diagnostic checks remain; `check_browser.cjs` now tests the monitor without WebAudio. `capture.js` is an unused historical asset. Current deployment, backups and configuration are under `logs/voice_board_flow_20261116/`; historical A/B evidence remains. `README.md` contains current operation, protocol and test scope.

Independent fixed-poem diagnostics: `tests/voice_ab/` contains `synthesize_ab.py` (three text entries and same-mel HiFT replay), `probe_b.py` (fixed-token full Flow and HiFT stage isolation), `transcribe_ab.py` (existing Zipformer offline WAV recognition), `summarize_ab.py`, the fixed poem and runtime wrapper. `README.md` consolidates the two-seed evidence; `results/` retains source/config snapshots, raw logs, token/mel traces and WAV files. `service_before.json` / `service_after.json` record the authorized 8781 stop/restore and unchanged Qwen identity. Production modules do not import this test.

Controlled voice follow-up: `synthesize_ab.py --blank-ab` projects native blank-only normalization onto original delta slots; `--blank-ab-archived-prompt` explicitly freezes archived speaker token conditioning for a paired test. `replay_hift_phase.py` compares old/candidate/native same-mel HiFT and its F0/source/decode stages; historical `probe_b.py` pins its old oscillator method to the initial source snapshot. New evidence is under `tests/voice_ab/results/{blank_ab_20261114,blank_ab_archived_prompt_20261114,hift_phase_fix}`; the last directory includes the tested source and deployment audit. No test gate/fallback is imported by production.

Latest fixed-input voice studies: `tests/voice_ab/replay_saved_acoustics.py` isolates three acoustic paths; `replay_saved_lm_eof.py` compares baseline and isolated EOF methods (candidate rejected, archived under `logs/voice_fix_20261114/`). `replay_saved_segments.py` compares continuous and losslessly segmented native contexts with archived upstream arrivals/RNG; `check_saved_segments.py` has five model-free checks. `analyze_poem_coverage.py` preserves ordered ASR character alignments; `summarize_segments.py` aggregates timing, PCM seam energy and listening excerpts. `tests/voice_ab/results/context_segments_20261114/` contains the plan, full source snapshot, eight formal arms plus excluded warmup (PCM/token/stage traces), transcripts/alignments, `analysis.json`, listening clips and stop/restore receipts. `tests/voice_web/check_tts_sampling.py` checks native/candidate weights, RAS and seeded RNG; `patches/cosyvoice_voice_sampling.patch` is the deployed sampling delta. Current conclusions and reproduction commands are consolidated in `tests/voice_ab/README.md`; production does not import these experiments.

Early-hop concurrency study: `tests/voice_ab/replay_qwen_concurrency.py` runs fixed-arrival TTS with one bounded existing-Qwen SSE request or idle; `summarize_qwen_concurrency.py` derives supply and ideal playback budgets; `check_hop_schedule.py` exercises real native scheduling with fake tokens. Results/source snapshots/PCM and service receipts are under `tests/voice_ab/results/qwen_concurrency_hops{,_c,_first}_20261115/`. `patches/cosyvoice_voice_hop_schedule.patch` adds the optional native schedule; only browser `segmentation.FIRST_CONTEXT_HOPS` selects it for the first context. Deployment/backups/diff/checks are under `logs/voice_smooth_web_20261115/`.

GPU-sharing study: `tests/voice_ab/replay_qwen_mps.py` reuses fixed-arrival context replay, `mps_worker.py` observes actual vLLM worker SM count, and `summarize_qwen_mps.py` aggregates without models. `tests/voice_ab/results/qwen_mps_20261115/` preserves measurements, startup failures, per-stage supervisor snapshots, kernel errors, source snapshots and lifecycle receipts; acoustic noise/WAVs remain on Thor. Historical results/lifecycle are in its `REPORT.md`. The current 4B MPS55 web trial is provisioned by `tests/voice_web/mps_trial.py`; isolated launch/worker/HTTP/source evidence lives in `logs/voice_qwen4b_mps55_20261115/`.

Audio deadline evidence: `tests/voice_ab/probe_audio_deadlines.py` and `results/audio_deadlines_20261116/REPORT.md` compare same/separate processes, actual TTS, deterministic GIL holds, and high/low device buffers, without microphone capture or Qwen requests.
