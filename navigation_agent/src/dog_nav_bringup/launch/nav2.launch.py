"""Nav2 for the robot dog: route-graph navigation without AMCL (localization comes from the mapping module).

Speed chain: controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
             -> collision_monitor -> cmd_vel (to the base).
Route Server loads the map package's route graph minus the edge classes in forbidden_edge_classes
(agent_params.yaml; stairs), see dog_nav_map.map_package.routable_graph.
Arguments:
  map_dir          map package folder (contains nav_grid.yaml and route_graph.geojson)
  params_file      Nav2 parameters
  robot_params_file  optional overlay with the real robot's values (config/nav2_params_lite3.yaml)
  use_sim_time     true in simulation
  use_composition  true (default): all Nav2 servers + lifecycle manager as components in ONE process.
                   Phase 5: with separate processes, Fast DDS sometimes dropped a lifecycle change_state
                   response ("failed to send response ... (timeout)") under load and the lifecycle
                   manager waited forever; inside one process the endpoints match immediately.
                   false: one process per server (old layout, for debugging).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from dog_nav_map import map_package
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

LIFECYCLE_NODES = ["map_server", "planner_server", "smoother_server", "controller_server",
                   "behavior_server", "route_server", "bt_navigator", "velocity_smoother",
                   "collision_monitor"]


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("map_dir"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(share, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_composition", default_value="true"),
        DeclareLaunchArgument("robot_params_file", default_value=""),
        OpaqueFunction(function=_nodes),
    ])


def _nodes(context):
    share = get_package_share_directory("dog_nav_bringup")
    map_dir = LaunchConfiguration("map_dir").perform(context)
    # Route Server gets the route graph without forbidden edge classes (stairs); nav_executive uses the
    # same function and parameter when it switches maps (dog_nav_map.map_package.routable_graph)
    with open(os.path.join(share, "config", "agent_params.yaml")) as f:
        forbidden = yaml.safe_load(f)["/**"]["ros__parameters"].get("forbidden_edge_classes", ["stairs"])
    graph_path, removed = map_package.routable_graph(map_dir, forbidden)
    print(f"[nav2.launch] route graph {graph_path} (forbidden {forbidden}: {len(removed)} edges removed)")
    params = LaunchConfiguration("params_file")
    robot_params = LaunchConfiguration("robot_params_file").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time")
    composed = LaunchConfiguration("use_composition")
    # robot_params_file: overlay with the real robot's values (nav2_params_lite3.yaml), loaded after
    # params_file so its keys win; empty in simulation
    common = [params] + ([robot_params] if robot_params else []) + [{"use_sim_time": use_sim_time}]
    to_nav = [("cmd_vel", "cmd_vel_nav")]

    # (package, component plugin, executable, node name, extra parameters, remappings)
    servers = [
        ("nav2_map_server", "nav2_map_server::MapServer", "map_server", "map_server",
         {"yaml_filename": PathJoinSubstitution([map_dir, "nav_grid.yaml"])}, []),
        ("nav2_planner", "nav2_planner::PlannerServer", "planner_server", "planner_server", None, []),
        ("nav2_smoother", "nav2_smoother::SmootherServer", "smoother_server", "smoother_server", None, []),
        ("nav2_controller", "nav2_controller::ControllerServer", "controller_server", "controller_server",
         None, to_nav),
        ("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server", "behavior_server", None, to_nav),
        ("nav2_route", "nav2_route::RouteServer", "route_server", "route_server",
         {"graph_filepath": graph_path}, []),
        ("nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator", "bt_navigator",
         {"default_nav_to_pose_bt_xml":
          os.path.join(share, "behavior_trees", "navigate_on_route_graph_w_recovery.xml")}, []),
        ("nav2_velocity_smoother", "nav2_velocity_smoother::VelocitySmoother", "velocity_smoother",
         "velocity_smoother", None, to_nav),
        ("nav2_collision_monitor", "nav2_collision_monitor::CollisionMonitor", "collision_monitor",
         "collision_monitor", None, []),
    ]
    manager_params = [{"use_sim_time": use_sim_time, "autostart": True, "node_names": LIFECYCLE_NODES,
                       "bond_timeout": 10.0}]

    # The parameter files also go to the container PROCESS (--params-file applies to every node in it):
    # parameters given to a ComposableNode reach only that node, not the nodes it creates itself, so the
    # local/global costmaps inside controller_server / planner_server ran on default plugins without this
    # (found 2026-11-06: "Using plugin static_layer" in local_costmap, obstacle layer with no topics).
    container = ComposableNodeContainer(
        condition=IfCondition(composed), name="nav2_container", namespace="",
        package="rclcpp_components", executable="component_container_isolated", output="screen",
        parameters=common,
        composable_node_descriptions=[
            ComposableNode(package=pkg, plugin=plugin, name=name,
                           parameters=common + ([extra] if extra else []), remappings=remap)
            for pkg, plugin, _, name, extra, remap in servers
        ] + [ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                            name="lifecycle_manager_navigation", parameters=manager_params)])

    separate = GroupAction(condition=UnlessCondition(composed), actions=[
        Node(package=pkg, executable=exe, name=name, output="screen",
             parameters=common + ([extra] if extra else []), remappings=remap)
        for pkg, _, exe, name, extra, remap in servers
    ] + [Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
              name="lifecycle_manager_navigation", output="screen", parameters=manager_params)])

    return [container, separate]
