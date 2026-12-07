"""Classify the existing LiDAR cloud without starting drivers or a base bridge."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="rtabmap_util", executable="obstacles_detection",
             name="navigation_obstacles", output="screen",
             additional_env={"OMP_NUM_THREADS": "2", "OPENBLAS_NUM_THREADS": "1"},
             parameters=[os.path.join(share, "config", "lidar_obstacles.yaml"),
                         {"use_sim_time": LaunchConfiguration("use_sim_time")}],
             remappings=[("cloud", "/sensors/lidar/points"),
                         ("obstacles", "/navigation/obstacles"),
                         ("ground", "/navigation/ground")]),
    ])
