"""Edit annotation sidecars against the fixed navigation grid, without a robot.

New session: input_file is empty. To resume, stop this launch and pass the saved
annotations.yaml as input_file; saving always writes output_directory/annotations.yaml.
No database, mapping, localization, sensor or motion nodes are launched.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def launch_editor(context):
    meta_path = Path(LaunchConfiguration("map_meta").perform(context))
    meta = yaml.safe_load(meta_path.read_text())
    sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    share = Path(get_package_share_directory("outdoor_navigation"))
    return [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": str(meta_path.parent / meta["nav_grid"]),
                          "topic_name": "map", "frame_id": meta["frame"], "use_sim_time": sim_time}],
             output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="map_lifecycle_manager",
             parameters=[{"use_sim_time": sim_time, "autostart": True, "node_names": ["map_server"]}],
             output="screen"),
        Node(package="outdoor_navigation", executable="annotations", name="annotations",
             parameters=[{"map_version": meta["map_version"], "use_sim_time": sim_time,
                          "map_meta": str(meta_path),
                          "planar_editing": True,
                          "input_file": LaunchConfiguration("input_file").perform(context),
                          "output_directory": LaunchConfiguration("output_directory").perform(context),
                          "annotation_name": LaunchConfiguration("annotation_name").perform(context),
                          "annotation_type": LaunchConfiguration("annotation_type").perform(context)}],
             output="screen"),
        Node(package="rviz2", executable="rviz2", name="annotation_rviz",
             arguments=["-d", str(share / "rviz/annotation_editor.rviz")],
             parameters=[{"use_sim_time": sim_time}],
             condition=IfCondition(LaunchConfiguration("rviz")), output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("workspace", default_value="/home/zhaolab/outdoor_navigation"),
        DeclareLaunchArgument("map_meta", default_value=PathJoinSubstitution([
            LaunchConfiguration("workspace"), "maps/lite3_480s_b/map_meta.yaml"])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("input_file", default_value=PathJoinSubstitution([
            LaunchConfiguration("workspace"), "maps/lite3_480s_b/annotations/annotations.yaml"])),
        DeclareLaunchArgument("output_directory", default_value=PathJoinSubstitution([
            LaunchConfiguration("workspace"), "maps/lite3_480s_b/annotations"])),
        DeclareLaunchArgument("annotation_name", default_value="point_1"),
        DeclareLaunchArgument("annotation_type", default_value="point"),
        OpaqueFunction(function=launch_editor),
    ])
