"""Publish the saved B navigation map and its localization inputs, without motion.

External inputs: /sensors/lidar/points, /sensors/imu/data,
/camera/color/image_raw, /camera/aligned_depth_to_color/image_raw,
/camera/color/camera_info. No sensor driver, planner, controller or base bridge
is started here. Source the navigation_agent/install overlay for its message type.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def launch_saved_map(context):
    meta_path = Path(LaunchConfiguration("map_meta").perform(context))
    meta = yaml.safe_load(meta_path.read_text())
    directory = meta_path.parent
    database = directory / meta["source_database"]
    sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    share = Path(get_package_share_directory("outdoor_navigation"))
    return [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": str(directory / meta["nav_grid"]),
                          "topic_name": "map", "frame_id": meta["frame"], "use_sim_time": sim_time}],
             output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="map_lifecycle_manager",
             parameters=[{"use_sim_time": sim_time, "autostart": True, "node_names": ["map_server"]}],
             output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch/system.launch.py")),
            launch_arguments={
                "workspace": LaunchConfiguration("workspace"),
                "database_path": str(database),
                "extrinsics": str(directory / meta["extrinsics"]),
                "rtabmap_config": str(directory / meta["rtabmap_config"]),
                "map_version": meta["map_version"], "mode": "localization",
                "use_sim_time": str(sim_time).lower(), "lio": LaunchConfiguration("lio"),
                "imu_init_samples": LaunchConfiguration("imu_init_samples"),
                "navigation_outputs": "true", "elevation": "false", "semantics": "false",
                "annotations": "false", "rviz": "false",
            }.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("workspace", default_value="/home/zhaolab/outdoor_navigation"),
        DeclareLaunchArgument("map_meta", default_value=PathJoinSubstitution([
            LaunchConfiguration("workspace"), "maps/lite3_480s_b/map_meta.yaml"])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("lio", default_value="true"),
        DeclareLaunchArgument("imu_init_samples", default_value="400"),
        OpaqueFunction(function=launch_saved_map),
    ])
