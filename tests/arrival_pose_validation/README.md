# Static arrival pose planning

Only map_server, native planner_server, static map→arrival_preview_base TF and lifecycle manager are launched. ROS_DOMAIN_ID=94, ROS_LOCALHOST_ONLY=1. Production Nav2 base/Lite3 parameters are retained; static/inflation-only global costmap uses 0.3m resolution. No sensor/controller/bridge/Agent or navigation goal.

Evidence/input directory: runs/arrival_pose_validation. requests.json contains explicit map-frame start and goals. preview.launch.py reads request.json for the isolated start TF. Source /opt/ros/jazzy/setup.bash; launch with ros2 launch tests/arrival_pose_validation/preview.launch.py. For i=0..3 run ARRIVAL_INDEX=$i PREVIEW_CASE=arrival_$i python3 tests/arrival_pose_validation/request_path.py. ComputePathToPose uses use_start=true, allow_unknown=false (launch default). Results retain native action paths and native costmap NPZ.

The initial goals preserve original point XY or polygon area centroid; initial yaw comes from nearest saved optimized trajectory. Initial start is first optimized trajectory XY. Native paths inform candidate terminal yaw only. These are static planning results, with no physical execution or clearance acceptance.

Formal verification: set ARRIVAL_FORMAL=1 and PREVIEW_CASE=final_$i; request_path.py reads load_grid(map_meta.yaml).places[i].approach_pose directly. final_summary.json checks native final XY/yaw against each explicit goal. Initial summary.json retains direction-selection provenance.

Final pose geometry: python3 tests/arrival_pose_validation/check_goal_geometry.py checks every touched static cell for configured padded Lite3 footprint and FrontStop (not whole path). goal_selection.json records candidate reference, native approach direction and .20m backoff for entrance/uphill; no extra artificial annotation margin was added. Protected original map/localization seven files match SHA/size/mtime before-after.
