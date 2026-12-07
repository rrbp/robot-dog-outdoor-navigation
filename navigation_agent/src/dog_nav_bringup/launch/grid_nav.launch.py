"""Independent grid Nav2; consumes external TF, odometry and obstacle observations."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("map_meta", default_value="/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/map_meta.yaml"),
        DeclareLaunchArgument("publish_map", default_value="true"),
        DeclareLaunchArgument("classify_obstacles", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/grid_nav/cmd_vel"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(share, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_composition", default_value="false"),
        DeclareLaunchArgument("robot_params_file", default_value=os.path.join(share, "config", "nav2_params_lite3.yaml")),
        DeclareLaunchArgument("bt_xml", default_value=os.path.join(share, "behavior_trees", "navigate_on_grid.xml")),
        OpaqueFunction(function=_nodes),
    ])


def _nodes(context):
    share = get_package_share_directory("dog_nav_bringup")
    meta_path = LaunchConfiguration("map_meta").perform(context)
    with open(meta_path) as stream:
        meta = yaml.safe_load(stream)
    grid = os.path.join(os.path.dirname(meta_path), meta["nav_grid"])
    frame = meta.get("frame_id", meta.get("frame", "map"))
    publish_map = LaunchConfiguration("publish_map").perform(context).lower() == "true"
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic").perform(context)
    params = LaunchConfiguration("params_file")
    robot_params = LaunchConfiguration("robot_params_file").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time")
    composed = LaunchConfiguration("use_composition")
    # robot_params_file: overlay with the real robot's values (nav2_params_lite3.yaml), loaded after
    # params_file so its keys win; empty in simulation
    # Keep the rolling local costmap / behavior local frame in odom.
    # Rewrite the explicit global-frame parameter paths once per source file.
    common = [RewrittenYaml(source_file=source, root_key="", param_rewrites={"bt_navigator.ros__parameters.global_frame": frame,
                        "global_costmap.global_costmap.ros__parameters.global_frame": frame,
                        "behavior_server.ros__parameters.global_frame": frame}, convert_types=True).perform(context)
        for source in [params] + ([robot_params] if robot_params else [])]
    generated_paths = tuple(common)
    def cleanup(context):
        for path in generated_paths:
            if os.path.exists(path):
                os.unlink(path)
        return []
    cleanup_handler = RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=cleanup)]))
    common += [{"use_sim_time": use_sim_time}]
    to_nav = [("cmd_vel", "cmd_vel_nav")]

    # (package, component plugin, executable, node name, extra parameters, remappings)
    servers = [
        ("nav2_map_server", "nav2_map_server::MapServer", "map_server", "map_server",
         {"yaml_filename": grid, "frame_id": frame}, []),
        ("nav2_planner", "nav2_planner::PlannerServer", "planner_server", "planner_server", None, []),
        ("nav2_smoother", "nav2_smoother::SmootherServer", "smoother_server", "smoother_server", None, []),
        ("nav2_controller", "nav2_controller::ControllerServer", "controller_server", "controller_server",
         None, to_nav),
        ("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server", "behavior_server", None, to_nav),
        ("nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator", "bt_navigator",
         {"default_nav_to_pose_bt_xml":
          LaunchConfiguration("bt_xml").perform(context),
          "plugin_lib_names": ["outdoor_path_policy_bt_node"],
          "default_server_timeout": 1000, "default_cancel_timeout": 1000}, []),
        ("nav2_velocity_smoother", "nav2_velocity_smoother::VelocitySmoother", "velocity_smoother",
         "velocity_smoother", None, [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", cmd_vel_topic)]),
    ]
    if not publish_map:
        servers = [server for server in servers if server[3] != "map_server"]
    lifecycle_nodes = [server[3] for server in servers]
    # Split odom-only local control (controller_server + velocity_smoother) from map-dependent global servers
    # so cold-start auto-relocalization can drive via the exact same Nav2 MPPI + local_costmap + smoother stack.
    local_nodes = [n for n in lifecycle_nodes if n in ("controller_server", "velocity_smoother")]
    global_nodes = [n for n in lifecycle_nodes if n not in local_nodes]
    local_manager_params = [{"use_sim_time": use_sim_time, "autostart": LaunchConfiguration("autostart"),
                             "node_names": local_nodes, "bond_timeout": 10.0}]
    manager_params = [{"use_sim_time": use_sim_time, "autostart": LaunchConfiguration("autostart"),
                       "node_names": global_nodes, "bond_timeout": 10.0}]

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
        ] + [
            ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                           name="lifecycle_manager_local", parameters=local_manager_params),
            ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                           name="lifecycle_manager_navigation", parameters=manager_params),
        ])

    separate = GroupAction(condition=UnlessCondition(composed), actions=[
        Node(package=pkg, executable=exe, name=name, output="screen",
             parameters=common + ([extra] if extra else []), remappings=remap)
        for pkg, _, exe, name, extra, remap in servers
    ] + [
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_local", output="screen", parameters=local_manager_params),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen", parameters=manager_params),
    ])

    traversability = Node(
        package="outdoor_navigation",
        executable="local_traversability_25d",
        name="local_traversability_25d",
        condition=IfCondition(LaunchConfiguration("classify_obstacles")),
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )
    return [cleanup_handler, traversability,
        Node(package="outdoor_navigation", executable="planar_navigation",
             parameters=[{"use_sim_time": use_sim_time, "project_clouds": False}], output="screen"),
        container, separate]
