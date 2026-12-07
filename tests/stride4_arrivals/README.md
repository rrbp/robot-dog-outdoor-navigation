# Stride4 arrivals: native static planning

Run from workspace after sourcing application/scripts/field_env.sh with ROS_DOMAIN_ID=90, ROS_LOCALHOST_ONLY=1, ROS_LOG_DIR=runs/stride4_arrivals/ros_logs, then python3 tests/stride4_arrivals/run.py.

Only map_server, native NavFn planner_server, static map-to-arrival_preview_base TF and lifecycle manager start. Base/Lite3 planner parameters are reused, global costmap contains static and inflation layers only. Map is explicitly maps/lite3_480s_stride4/map_meta.yaml. Each request directly reads load_grid(...).places[i].approach_pose, with use_start=true and allow_unknown=false. Start is the first Free saved optimized trajectory pose (id1), recorded in runs/stride4_arrivals/request.json.

Single six-goal run passed: six SUCCEEDED/error_code0, final XY error0m and maximum yaw error2.22e-16rad. Native lifecycle SHUTDOWN succeeded, parent-only SIGINT returned launch exit0 and four clean child exits. Summary, unmodified native paths, costmaps and launch log are in runs/stride4_arrivals/. This verifies static planning and exact final pose, without physical execution or whole-path footprint/terrain acceptance. Existing B evidence is unchanged.
