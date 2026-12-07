"""Generate the shared real-robot grid-navigation parameter files."""
from math import hypot
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

# Exact CAD-aligned Lite3 footprint (static CAD [-0.417, +0.204] x [+-0.187]) + exact 5 cm clearance, zero extra padding.
FOOTPRINT = "[[0.25, 0.24], [0.25, -0.24], [-0.47, -0.24], [-0.47, 0.24]]"
FOOTPRINT_PADDING = 0.0


def write_field_profile(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    application = Path(get_package_share_directory("outdoor_navigation"))
    bringup = Path(get_package_share_directory("dog_nav_bringup")) / "config"
    profile_path = application / "config/lite3_field.yaml"
    controller_path = bringup / "nav2_params_lite3.yaml"
    nav2_path = bringup / "nav2_params.yaml"
    base_path = bringup / "lite3_base.yaml"
    profile = yaml.safe_load(profile_path.read_text())

    nav_smooth_v3 = bool(profile.get("nav_smooth_v3", True))
    vx = float(profile["max_vx"])
    vy = float(profile.get("max_vy", 0.0))
    wz = float(profile["max_wz"])
    vx_std = float(profile["mppi_vx_std"])
    motion_model = "Omni" if vy > 0.0 else "DiffDrive"
    time_steps = 40
    model_dt = 0.05
    horizon = time_steps * model_dt
    prune_distance = round(max(2.0, horizon * hypot(vx, vy) + 0.5), 4)
    min_vy = -vy if vy > 0.0 else 0.0

    if nav_smooth_v3:
        # v3 smooth straight-line & responsive obstacle-avoidance profile:
        # - A* global planning on 6.36M-cell global costmap (5-15x faster than Dijkstra)
        # - Stronger SimpleSmoother straightening (w_data=0.15, w_smooth=0.45)
        # - Calibrated inflation: local 0.44m/10.0 (20cm soft cushion outside CAD+5cm), global 0.55m/6.0 (gentle lane centering)
        # - Streamlined Omni MPPI: no LateralDampingCritic, iteration_count=2, balanced PathAlign/PathFollow/Twirling/PathAngle
        # - Exact FootprintCostCritic exit-overlap physics (no blind skip_initial_steps)
        planner_use_astar = True
        planner_cfg = {
            "plugin": "outdoor_navigation::ThetaStarPlanner",
            "how_many_corners": 8,
            "w_euc_cost": 1.0,
            "w_traversal_cost": 2.0,
            "allow_unknown": False,
            "start_escape_radius_m": 1.0,
            "goal_escape_radius_m": 0.6,
        }
        planner_name = "ThetaStarPlanner"
        smoother_cfg = {
            "plugin": "nav2_smoother::SimpleSmoother",
            "tolerance": 1.0e-10,
            "max_its": 1000,
            "w_data": 0.15,
            "w_smooth": 0.45,
            "do_refinement": True,
        }
        failure_tolerance = 0.8
        required_movement_radius = 0.40
        batch_size = 1200
        iteration_count = 2
        vy_std = 0.10 if vy > 0.0 else 0.0
        wz_std = 0.26
        mppi_gamma = 0.025
        reverse_vx = 0.40
        critics = [
            "DynamicOmniConstraintCritic",
            "FootprintCostCritic",
            "BodyLateralCostCritic",
            "GoalCritic",
            "GoalAngleCritic",
            "PathAlignCritic",
            "PathFollowCritic",
            "PathAngleCritic",
            "PreferForwardCritic",
            "TwirlingCritic",
        ]
        follow_path_critics = {
            "DynamicOmniConstraintCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 4.0,
            },
            "FootprintCostCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 3.0,
                "near_collision_cost": 253,
                "critical_cost": 100.0,
                "collision_cost": 1000000.0,
                "near_goal_distance": 1.0,
                "trajectory_point_step": 2,
                "exit_window_s": 1.20,
                "use_sat_fast_path": True,
            },
            "BodyLateralCostCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 1.8,
                "vy_scale": 0.25,
            },
            "PathAlignCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 14.0,
                "max_path_occupancy_ratio": 0.07,
                "trajectory_point_step": 2,
                "threshold_to_consider": 0.5,
                "offset_from_furthest": 14,
                "use_path_orientations": False,
            },
            "PathFollowCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 13.0,
                "offset_from_furthest": 10,
                "threshold_to_consider": 1.4,
            },
            "PathAngleCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 7.0,
                "offset_from_furthest": 8,
                "threshold_to_consider": 0.5,
                "max_angle_to_furthest": 0.25,
                "mode": 0,
            },
            "GoalCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 5.0,
                "threshold_to_consider": 1.4,
            },
            "GoalAngleCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 4.0,
                "threshold_to_consider": 0.6,
            },
            "PreferForwardCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 2.5,
                "threshold_to_consider": 0.5,
            },
            "TwirlingCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 2.5,
            },
        }
        global_update_freq = 2.0
        global_send_full = False
        global_inflation = {"plugin": "nav2_costmap_2d::InflationLayer", "inflation_radius": 0.44, "cost_scaling_factor": 6.0}
        local_inflation = {"plugin": "nav2_costmap_2d::InflationLayer", "inflation_radius": 0.44, "cost_scaling_factor": 10.0}
        use_sparse_clear = True
        fallback_latest_tf = True
    else:
        # Exact classmate nav_v2 baseline (toggleable via nav_smooth_v3: false)
        planner_use_astar = False
        planner_cfg = {
            "plugin": "nav2_navfn_planner::NavfnPlanner",
            "allow_unknown": False,
            "use_astar": False,
            "tolerance": 0.5,
        }
        planner_name = "NavfnPlanner"
        smoother_cfg = {
            "plugin": "nav2_smoother::SimpleSmoother",
            "tolerance": 1.0e-10,
            "max_its": 1000,
            "do_refinement": True,
        }
        failure_tolerance = 0.3
        required_movement_radius = 0.5
        batch_size = 1200
        iteration_count = 1
        vy_std = 0.15 if vy > 0.0 else 0.0
        wz_std = 0.25
        mppi_gamma = 0.015
        critics = [
            "DynamicOmniConstraintCritic",
            "FootprintCostCritic",
            "GoalCritic",
            "GoalAngleCritic",
            "PathAlignCritic",
            "PathFollowCritic",
            "PreferForwardCritic",
            "TwirlingCritic",
        ]
        follow_path_critics = {
            "DynamicOmniConstraintCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 4.0,
            },
            "FootprintCostCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 4.0,
                "near_collision_cost": 253,
                "critical_cost": 300.0,
                "collision_cost": 1000000.0,
                "near_goal_distance": 1.0,
                "trajectory_point_step": 2,
                "skip_initial_steps": 1,
                "use_sat_fast_path": False,
            },
            "PathAlignCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 16.0,
                "max_path_occupancy_ratio": 0.07,
                "trajectory_point_step": 4,
                "threshold_to_consider": 0.5,
                "offset_from_furthest": 15,
                "use_path_orientations": False,
            },
            "PathFollowCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 6.0,
                "offset_from_furthest": 5,
                "threshold_to_consider": 1.4,
            },
            "GoalCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 5.0,
                "threshold_to_consider": 1.4,
            },
            "GoalAngleCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 4.0,
                "threshold_to_consider": 0.6,
            },
            "PreferForwardCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 6.0,
                "threshold_to_consider": 0.5,
            },
            # Verified against Nav2 Jazzy 1.3.13 libmppi_critics.so: uses cost_power/cost_weight.
            "TwirlingCritic": {
                "enabled": True,
                "cost_power": 1,
                "cost_weight": 8.0,
            },
        }
        global_update_freq = 1.0
        global_send_full = True
        global_inflation = {"plugin": "nav2_costmap_2d::InflationLayer", "inflation_radius": 1.0, "cost_scaling_factor": 2.5}
        local_inflation = {"plugin": "nav2_costmap_2d::InflationLayer", "inflation_radius": 0.65, "cost_scaling_factor": 3.5}
        use_sparse_clear = False
        fallback_latest_tf = False
        reverse_vx = 0.22

    follow_path = {
        "plugin": "nav2_mppi_controller::MPPIController",
        "time_steps": time_steps,
        "model_dt": model_dt,
        "batch_size": batch_size,
        "iteration_count": iteration_count,
        "temperature": 0.3,
        "gamma": mppi_gamma,
        "regenerate_noises": True,
        "transform_tolerance": 0.1,
        "visualize": False,
        "motion_model": motion_model,
        "vx_max": vx,
        "vx_min": -reverse_vx,
        "vy_max": vy,
        "wz_max": wz,
        "vx_std": vx_std,
        "vy_std": vy_std,
        "wz_std": wz_std,
        # MPPI enforces closed-loop acceleration relative to measured odom twist.
        # Keep internal MPPI accel loose enough so standstill (odom=0) immediately exceeds
        # Lite3 static stepping threshold; downstream OPEN_LOOP velocity_smoother still
        # ramps actual base acceleration smoothly at [0.8, 0.6, 1.8].
        "ax_max": 3.5,
        "ax_min": -3.5,
        "ay_max": 2.4,
        "ay_min": -2.4,
        "az_max": 3.0,
        "prune_distance": prune_distance,
        "critics": critics,
    }
    follow_path.update(follow_path_critics)

    robot = {
        "bt_navigator": {
            "ros__parameters": {
                "robot_base_frame": "nav_base",
                "odom_topic": "/navigation/odom",
            }
        },
        "planner_server": {
            "ros__parameters": {
                "expected_planner_frequency": 20.0,
                "planner_plugins": ["GridBased"],
                "costmap_update_timeout": 1.0,
                "GridBased": planner_cfg,
            }
        },
        "smoother_server": {
            "ros__parameters": {
                "robot_base_frame": "nav_base",
                "smoother_plugins": ["route_smoother"],
                "route_smoother": smoother_cfg,
            }
        },
        "controller_server": {
            "ros__parameters": {
                "controller_frequency": 20.0,
                "costmap_update_timeout": 0.30,
                "odom_topic": "/navigation/odom",
                "failure_tolerance": failure_tolerance,
                "min_x_velocity_threshold": 0.001,
                "min_y_velocity_threshold": 0.001,
                "min_theta_velocity_threshold": 0.001,
                "progress_checker_plugins": ["progress_checker"],
                "goal_checker_plugins": ["general_goal_checker"],
                "controller_plugins": ["FollowPath"],
                "progress_checker": {
                    "plugin": "nav2_controller::SimpleProgressChecker",
                    "required_movement_radius": required_movement_radius,
                    "movement_time_allowance": 7.0,
                },
                "general_goal_checker": {
                    "plugin": "nav2_controller::SimpleGoalChecker",
                    "stateful": False,
                    "xy_goal_tolerance": 0.35,
                    "yaw_goal_tolerance": 0.35,
                },
                "FollowPath": follow_path,
            }
        },
        "global_costmap": {
            "global_costmap": {
                "ros__parameters": {
                    "global_frame": "map",
                    "robot_base_frame": "nav_base",
                    "resolution": 0.10,
                    "update_frequency": global_update_freq,
                    "publish_frequency": 1.0,
                    "track_unknown_space": True,
                    "always_send_full_costmap": global_send_full,
                    "footprint": FOOTPRINT,
                    "footprint_padding": FOOTPRINT_PADDING,
                    "plugins": ["static_layer", "persistent_layer", "inflation_layer"],
                    "static_layer": {
                        "plugin": "outdoor_navigation::UnlockableStaticLayer",
                        "map_subscribe_transient_local": True,
                        "subscribe_to_updates": False,
                        "confirmed_free_topic": "/navigation/traversability/confirmed_free",
                        "unlock_ttl_s": 15.0,
                        "fallback_latest_tf": fallback_latest_tf,
                    },
                    "persistent_layer": {
                        "plugin": "outdoor_navigation::SnapshotObstacleLayer",
                        "topic": "/navigation/traversability/persistent_obstacles",
                        "observation_timeout_s": 2.0,
                        "use_sparse_clear": use_sparse_clear,
                        "fallback_latest_tf": fallback_latest_tf,
                    },
                    "inflation_layer": global_inflation,
                }
            }
        },
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": {
                    "global_frame": "nav_odom",
                    "robot_base_frame": "nav_base",
                    "rolling_window": True,
                    "width": 10,
                    "height": 10,
                    "resolution": 0.10,
                    "update_frequency": 10.0,
                    "publish_frequency": 5.0,
                    "always_send_full_costmap": True,
                    "footprint": FOOTPRINT,
                    "footprint_padding": FOOTPRINT_PADDING,
                    "plugins": ["persistent_layer", "dynamic_layer", "inflation_layer"],
                    "persistent_layer": {
                        "plugin": "outdoor_navigation::SnapshotObstacleLayer",
                        "topic": "/navigation/traversability/persistent_obstacles",
                        "observation_timeout_s": 2.0,
                        "use_sparse_clear": use_sparse_clear,
                        "fallback_latest_tf": fallback_latest_tf,
                    },
                    "dynamic_layer": {
                        "plugin": "outdoor_navigation::SnapshotObstacleLayer",
                        "topic": "/navigation/traversability/dynamic_obstacles",
                        "observation_timeout_s": 1.5,
                        "use_sparse_clear": use_sparse_clear,
                        "fallback_latest_tf": fallback_latest_tf,
                    },
                    "inflation_layer": local_inflation,
                }
            }
        },
        "velocity_smoother": {
            "ros__parameters": {
                "smoothing_frequency": 20.0,
                "scale_velocities": False,
                "feedback": "OPEN_LOOP",
                "odom_topic": "/navigation/odom",
                "max_velocity": [vx, vy, wz],
                "min_velocity": [-reverse_vx, min_vy, -wz],
                "max_accel": [0.8, 0.6, 1.8],
                "max_decel": [-2.5, -2.5, -2.5],
            }
        },
        "behavior_server": {
            "ros__parameters": {
                "behavior_plugins": ["wait", "backup"],
                "wait": {"plugin": "nav2_behaviors::Wait"},
                "backup": {"plugin": "nav2_behaviors::BackUp"},
                "local_frame": "nav_odom",
                "global_frame": "map",
                "robot_base_frame": "nav_base",
                "max_rotational_vel": 0.4,
                "min_rotational_vel": 0.2,
                "rotational_acc_lim": 1.0,
            }
        },
    }

    base = yaml.safe_load(base_path.read_text())
    bridge = base["lite3_base_bridge"]["ros__parameters"]
    # Keep zero velocity and the heartbeat during normal stops in a field session.
    bridge.update(
        idle_release_s=0.0,
        max_vx=vx,
        max_vy=vy,
        max_wz=wz,
        max_reverse_vx=reverse_vx,
        state_timeout_s=0.5,
        cmd_timeout_s=0.30,
        measured_vx_limit=profile.get("measured_vx_limit", 1.2),
        measured_vy_limit=profile.get("measured_vy_limit", 0.7),
        measured_wz_limit=profile.get("measured_wz_limit", 0.6),
        measured_wz_trip_margin=profile.get("measured_wz_trip_margin", 0.05),
        measured_wz_confirm_s=profile.get("measured_wz_confirm_s", 0.020),
        fast_measured_vx_limit=profile.get("fast_measured_vx_limit", 1.9),
        fast_firmware=profile["fast_firmware"],
        fast_max_vx=profile["fast_max_vx"],
        speed_gear=profile.get("speed_gear", "medium"),
        enable_speed_gears=True,
        sync_gear_on_control=True,
    )

    robot_output = directory / "nav2_lite3_field.yaml"
    base_output = directory / "base_field.yaml"
    robot_output.write_text(yaml.safe_dump(robot, sort_keys=False))
    base_output.write_text(yaml.safe_dump(base, sort_keys=False))
    return (
        {
            "robot_params_file": str(robot_output),
            "base_params_file": str(base_output),
            "nominal_speed": str(vx),
        },
        {
            "nav_smooth_v3": nav_smooth_v3,
            "max_vx_m_s": vx,
            "max_vy_m_s": vy,
            "max_wz_rad_s": wz,
            "motion_model": motion_model,
            "controller": "MPPIController",
            "planner": planner_name,
            "planner_use_astar": planner_use_astar,
            "max_diagonal_speed_m_s": hypot(vx, vy),
            "reverse_limit_m_s": reverse_vx,
            "mppi_prediction_s": horizon,
            "mppi_prune_distance_m": prune_distance,
            "mppi_vx_std": vx_std,
            "mppi_constraint_critic": "DynamicOmniConstraintCritic",
            "footprint": FOOTPRINT,
            "footprint_padding": FOOTPRINT_PADDING,
        },
        (profile_path, Path(__file__), nav2_path, controller_path, base_path),
    )
