"""Generate the shared real-robot grid-navigation parameter files."""
from math import hypot
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def write_field_profile(directory):
    application = Path(get_package_share_directory("outdoor_navigation"))
    bringup = Path(get_package_share_directory("dog_nav_bringup")) / "config"
    profile_path = application / "config/lite3_field.yaml"
    controller_path = bringup / "nav2_params_lite3.yaml"
    nav2_path = bringup / "nav2_params.yaml"
    base_path = bringup / "lite3_base.yaml"
    profile = yaml.safe_load(profile_path.read_text())
    vx, vy, wz = (profile[key] for key in ("max_vx", "max_vy", "max_wz"))
    robot = yaml.safe_load(controller_path.read_text())
    controller = robot["controller_server"]["ros__parameters"]
    native = yaml.safe_load(nav2_path.read_text())["controller_server"]["ros__parameters"]["FollowPath"]
    horizon = native["time_steps"] * native["model_dt"]
    diagonal_speed = hypot(vx, vy)
    # Keep enough transformed path for the entire body-frame MPPI horizon.
    prune_distance = max(native["prune_distance"], horizon * diagonal_speed)
    smoother = robot["velocity_smoother"]["ros__parameters"]
    smoother["max_velocity"] = [vx, vy, wz]
    smoother["min_velocity"][1:] = [-vy, -wz]
    smoother["max_accel"][1] = 0.5
    smoother["max_decel"][1] = -0.8
    # Cover the candidate fast-mode prediction envelope (1.6 m/s forward,
    # 0.5 m/s lateral, 2.8 s) plus the body footprint when enabled later.
    robot["local_costmap"]["local_costmap"]["ros__parameters"].update(width=12, height=12)
    controller["min_y_velocity_threshold"] = 0.001
    robot["smoother_server"] = {"ros__parameters": {
        "route_smoother": {"plugin": "outdoor_navigation::LatticeIdentitySmoother"},
    }}
    controller["FollowPath"].update(
        motion_model="Omni", vx_max=vx, vy_max=vy, wz_max=wz,
        vx_std=profile["mppi_vx_std"], vy_std=0.2, ax_max=1.0, ax_min=-1.0,
        ay_max=1.0, ay_min=-1.0, az_max=1.0,
        prune_distance=prune_distance,
        # Stock 1.3.13 caches its initial velocity norm. Keep the same cost
        # function while tracking committed limits from the web speed control.
        critics=["DynamicOmniConstraintCritic" if name == "ConstraintCritic" else name
                 for name in native["critics"]] + ["LateralDampingCritic"],
        LateralDampingCritic={"cost_weight": 8.0, "response_delay": 0.35},
        DynamicOmniConstraintCritic=native["ConstraintCritic"].copy(),
        # Lattice poses retain footprint-checked body yaw, including lateral
        # translations. Score rollouts against those same poses.
        PathAlignCritic={"offset_from_furthest": 5, "use_path_orientations": True},
        # Avoid aiming at a lookahead point across a turn. GoalAngleCritic
        # handles the requested arrival yaw close to the actual goal.
        PathAngleCritic={"enabled": False},
    )
    # Every Nav2 consumer uses the same planar tree; original 3-D TF is untouched.
    for name in ("controller_server", "bt_navigator", "velocity_smoother"):
        robot.setdefault(name, {}).setdefault("ros__parameters", {})["odom_topic"] = "/navigation/odom"
    for name in ("bt_navigator", "behavior_server", "smoother_server"):
        robot.setdefault(name, {}).setdefault("ros__parameters", {})["robot_base_frame"] = "nav_base"
    robot["behavior_server"]["ros__parameters"]["local_frame"] = "nav_odom"
    for name in ("local_costmap", "global_costmap"):
        params = robot[name][name]["ros__parameters"]
        params["robot_base_frame"] = "nav_base"
        params["plugins"] = (["static_layer"] if name == "global_costmap" else []) + ["obstacle_layer", "terrain_layer", "inflation_layer"]
        params["terrain_layer"] = {"plugin": "outdoor_navigation::TerrainLayer"}
    robot["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] = "nav_odom"
    robot["collision_monitor"]["ros__parameters"].update(base_frame_id="nav_base", odom_frame_id="nav_odom")
    robot["planner_server"] = {"ros__parameters": {"GridBased": {
        "plugin": "nav2_smac_planner::SmacPlannerLattice",
        "lattice_filepath": str(application / "config/lite3_omni_lattice_30cm.json"),
        "allow_unknown": False, "tolerance": 0.25, "max_planning_time": 5.0,
        "allow_reverse_expansion": False, "smooth_path": False,
        "cache_obstacle_heuristic": False, "rotation_penalty": 5.0,
        "analytic_expansion_max_length": 0.0,
    }}}
    base = yaml.safe_load(base_path.read_text())
    bridge = base["lite3_base_bridge"]["ros__parameters"]
    bridge.update(max_vx=vx, max_vy=vy, max_vy_measured=vy, max_wz=wz,
                  fast_firmware=profile["fast_firmware"], fast_max_vx=profile["fast_max_vx"])
    robot_output = directory / "nav2_lite3_field.yaml"
    base_output = directory / "base_field.yaml"
    robot_output.write_text(yaml.safe_dump(robot, sort_keys=False))
    base_output.write_text(yaml.safe_dump(base, sort_keys=False))
    return (
        {"robot_params_file": str(robot_output), "base_params_file": str(base_output),
         "nominal_speed": str(vx)},
        {"max_vx_m_s": vx, "max_vy_m_s": vy, "max_wz_rad_s": wz, "motion_model": "Omni",
         "max_diagonal_speed_m_s": diagonal_speed, "reverse_limit_m_s": bridge["max_reverse_vx"],
         "mppi_prediction_s": horizon, "mppi_prune_distance_m": prune_distance,
         "mppi_vx_std": profile["mppi_vx_std"],
         "mppi_constraint_critic": "DynamicOmniConstraintCritic"},
        (profile_path, Path(__file__), nav2_path, controller_path, base_path,
         bringup / "lidar_obstacles.yaml"),
    )
