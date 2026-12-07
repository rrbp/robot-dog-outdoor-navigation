"""Native static-map NavFn only; no TF, controller, route server or base bridge."""
from pathlib import Path
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def launch_planner(context):
    root = Path(LaunchConfiguration("workspace").perform(context))
    meta_path = Path(LaunchConfiguration("map_meta").perform(context))
    meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
    config = root / "navigation_agent/src/dog_nav_bringup/config"
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    # ROS merges the existing native parameter files and this small final overlay.
    # Plugin selection excludes live obstacles without changing native NavFn or inflation.
    parameters = {
        "planner_server": {"ros__parameters": {"use_sim_time": use_sim_time}},
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "global_frame": meta["frame_id"], "robot_base_frame": "base_link",
            "resolution": meta["resolution"], "use_sim_time": use_sim_time,
            "plugins": ["static_layer", "inflation_layer"],
            "static_layer": {"map_topic": "/map"},
        }}},
    }
    parameter_file = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8",
                                                prefix="global_planner_", suffix=".yaml", delete=False)
    yaml.safe_dump(parameters, parameter_file)
    parameter_file.close()
    nodes = [Node(package="nav2_planner", executable="planner_server", name="planner_server",
                  parameters=[str(config / "nav2_params.yaml"),
                              str(config / "nav2_params_lite3.yaml"), parameter_file.name], output="screen")]
    lifecycle_nodes = ["planner_server"]
    if LaunchConfiguration("publish_map").perform(context) == "true":
        nodes.append(Node(package="nav2_map_server", executable="map_server", name="map_server",
                          parameters=[{"yaml_filename": str(meta_path.parent / meta["nav_grid"]),
                                       "frame_id": meta["frame_id"], "topic_name": "map",
                                       "use_sim_time": use_sim_time}], output="screen"))
        lifecycle_nodes.insert(0, "map_server")
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                      name="global_planner_lifecycle",
                      parameters=[{"use_sim_time": use_sim_time, "autostart": True,
                                   "node_names": lifecycle_nodes}], output="screen"))
    nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
        function=lambda context: Path(parameter_file.name).unlink())])))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("workspace", default_value="/home/zhaolab/outdoor_navigation"),
        DeclareLaunchArgument("map_meta", default_value=PathJoinSubstitution([
            LaunchConfiguration("workspace"), "maps/lite3_480s_b/map_meta.yaml"])),
        DeclareLaunchArgument("publish_map", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=launch_planner),
    ])
