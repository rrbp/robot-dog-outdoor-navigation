# Outdoor Nav2 field plugins

`ForwardTangentSmoother` keeps the geometry produced by Nav2's SimpleSmoother,
assigns forward-tangent yaw along the path, and retains the requested arrival
orientation.

`DynamicOmniConstraintCritic` extends the installed Nav2 ConstraintCritic
and delegates scoring to the upstream implementation. Jazzy 1.3.13
initializes its signed speed bounds from the controller parameters once.
The optimizer registers those parameters first, so ParametersHandler keeps
the optimizer callbacks when the critic requests the same names. The field
plugin observes committed updates to `vx_max`, `vx_min` and `vy_max`,
then supplies the corresponding signed diagonal bounds before each stock
score call. The cost weight, power, and other MPPI critics follow the
field controller configuration. No Navigation2 source has been modified.

- Upstream references for the installed version
  [ConstraintCritic](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_mppi_controller/src/critics/constraint_critic.cpp)
  and [ParametersHandler](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_mppi_controller/include/nav2_mppi_controller/tools/parameters_handler.hpp).
- The native regression at `tests/high_speed_navigation/critic_score.cpp`
  compares scores against stock at fixed settings and checks committed
  increases, decreases, the reverse penalty and callback cleanup.
- Isolated velocity traces and the real device's pending qualification are
  summarized in `runs/high_speed_navigation/REPORT.md`.


CanReusePath is the outdoor_path_policy_bt_node behavior-tree condition.
The grid navigation tree validates the remaining route at 1 Hz using the
planner's is_path_valid service. A valid route is retained. A changed goal,
invalid route, unavailable validation, or controller/planning recovery requests
a replacement. Compute/smooth/validate use a candidate blackboard key; only a
valid candidate replaces the controller's reference. Recovery waits two seconds
and requests a fresh route without clearing the observed obstacles.

Every decision publishes JSON on /navigation/path_decision, including the
reason and reference path timestamp. Both field recording entry points include
this topic and /collision_monitor_state. Offline evidence and reproduction:
tests/south_gate_audit/field_fix_replay.py and
runs/field_navigation_fix/REPORT.md.

The default launch keeps obstacle classification enabled. The
classify_obstacles:=false launch argument is for isolated replay that supplies
already-classified historical observations; it prevents synthetic clearing rays
from being classified a second time.


Height policy (2026-11-13, LiDAR-relative upper bound): the live navigation
classifier uses frame_id=lidar, map_frame_id=odom, Grid/MapFrameProjection=false,
and Grid/MaxObstacleHeight=0.30. Its height zero follows the LiDAR origin;
roll/pitch level the vertical axis before clipping, without adding absolute
odometry altitude. Grid/MinGroundHeight=0 disables the lower cutoff. Ground
segmentation remains enabled. The output keeps the source cloud frame and stamp.

Both costmaps and CollisionMonitor consume /navigation/obstacles. Their own
height bounds remain negative/positive infinity to avoid a second cutoff in
absolute map/odom Z. Raw clearing rays are unchanged. Saved-map generation,
localization settings, and saved rasters are unchanged.

Verification: tests/output/nav_obstacle_height/validation.json and validate.py.
The installed native classifier passed level/tilted and altitude-translation
checks, retained below-LiDAR obstacles, and removed all points in the three
collision cells when given the recorded classified frame from 11:06:32.763.
This is isolated input testing, not a complete raw-sensor replay or field test.
The earlier disabled-height experiment remains archived under
runs/height_filter_disabled/verification.json; its unbounded classifier setting
has been superseded by this policy.


Navigation revision, 2026-11-17: field tracking uses ForwardSegmentController
with native Regulated Pure Pursuit. A transit pivot brakes once, checks its
remaining full-body rotation at the actual position, and continues through
small measured translation. Terminal pivots retain the original goal check.
Stale first pivots stop before requesting a new route from the stopped pose.

A lateral map-to-local correction over 0.10 m creates one body-checked,
tangent-continuous forward connector to the route approximately 2 m ahead.
The connector stays active; it is not rebuilt every control cycle. Blocked or
infeasible connectors enter the existing stop/replan path. The original goal,
forward-only command constraint and ordinary collision projection remain.
Actual controller references and correction events are recorded on
/navigation/controller_reference and /navigation/map_correction by both field
entry points.

The field Smac Lattice profile tries a complete start-turn / straight-forward /
goal-turn connection up to 120 m. Its entire body sweep is checked at 25 mm
translation and 0.02 rad rotation intervals with continuous heading. A blocked
connection falls back to the existing lattice A* search; no later partial
analytic shortcut is forced. The patch series is in patches/smac_source.json.
Regression evidence: runs/nav17_validated_fix_20261117/REPORT.zh.md.
