# Application entry points

Run board commands from `/home/zhaolab/outdoor_navigation`. Use the indicated entry for the job rather than mixing session owners.

| Job | Entry |
|---|---|
| Web map workbench | [web_console/run.sh and operator guide](web_console/README.md): browse, annotate, build and seal a new grid, or localize against a saved map. |
| Standalone saved-map localization | `scripts/run_saved_map_localization.sh`: edit MAP_META/LIO/USE_SIM_TIME at the top. External sensors or bag provide inputs; no planning, controller or base bridge is started. |
| Native offline grid export | `scripts/export_global_navigation.sh` with an explicit target MAP_DIRECTORY and prepared DB/extrinsics/fixed graph. See [map package](../docs/map_package.md). |
| Offline elevation and semantic snapshot | `scripts/run.sh` with explicitly selected mode/config, then `scripts/export.sh` for a frozen snapshot. See [replay workflow](../tests/README.md). |
| Annotation only | Workbench input=off, [legacy 8769](../docs/web_annotation_editor.md), or [standalone RViz](../docs/manual_annotation_editor.md). |
| Frozen maps and database views | [8768, RViz, DatabaseViewer](../docs/visualization.md). |
| Static global path request | `global_planner.launch.py` with existing map/TF, then `scripts/request_global_path.py` with explicit start/goal. See [API](../api.md). |

## Builds and inputs

`scripts/build.sh` installs the application into the board workspace with colcon. `scripts/build_online_mapping.sh` builds the pinned native RTAB ROS mapping wrapper into the mapping-only overlay. `scripts/build_sensors.sh` and `scripts/build_elevation.sh` build independent dependencies. Use the established board environment; GPU semantics/elevation use the dedicated Python environment. Build commands do not authorize runtime device or service changes.

`system.launch.py` exposes separate switches for LIO, elevation, semantics, annotations and RViz. It loads the explicitly supplied extrinsics and keeps a snapshot for export. Do not substitute nominal optical geometry for a measured transform. Offline replay uses reliable transport and publishes the five raw inputs, not the derived depth cloud.

## Two independent save flows

- **Workbench grid:** finalize native 0.30 m grid and fixed graph → stop RTAB and confirm DB shutdown → bind the same optimized graph to the saved bundle → register it. The latest field failure is documented in the [diagnosis](../tests/output/online_grid_latest/REPORT.md).
- **Offline elevation/semantics:** pause RTAB → finalize inference against one complete optimized graph → export the ground/pose artifacts → backup and freeze the DB → generate native global elevation. The [192 s report](../logs/map_integration/REPORT.md) records the proven historical sequence.

[API and frames](../api.md) · [Current project index](../README.md)
