"""Convert an exported RTAB optimized ground PCD using the native grid_map_pcl tool."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("folder_path", default_value="/home/zhaolab/outdoor_navigation/maps/site"),
        DeclareLaunchArgument("pcd_filename", default_value="global_ground.pcd"),
        DeclareLaunchArgument("output_grid_map", default_value="global_elevation_bag"),
        Node(
            package="grid_map_pcl", executable="grid_map_pcl_loader_node", name="grid_map_pcl_loader_node",
            parameters=[{
                "folder_path": LaunchConfiguration("folder_path"),
                "pcd_filename": LaunchConfiguration("pcd_filename"),
                "output_grid_map": LaunchConfiguration("output_grid_map"),
                "map_frame": "map", "map_layer_name": "elevation", "map_rosbag_topic": "/terrain/global",
                "set_verbosity_to_debug": False,
            }],
            remappings=[("grid_map_from_raw_pointcloud", "/terrain/global")], output="screen",
        ),
        Node(
            package="outdoor_navigation", executable="terrain_layers", name="global_terrain_layers",
            parameters=[{"validity_layer": "", "enable_semantic_filter": False}],
            remappings=[("/terrain/local", "/terrain/global"), ("/terrain/local_derived", "/terrain/global_derived")],
            output="screen",
        ),
    ])
