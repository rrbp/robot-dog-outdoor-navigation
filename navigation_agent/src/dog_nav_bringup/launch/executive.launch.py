"""place_registry + nav_executive with config/agent_params.yaml.

Run after Nav2 is active:  ros2 launch dog_nav_bringup executive.launch.py [use_sim_time:=true]
On the robot (robot.launch.py): base_state_topic:=/dog/base_state battery_topic:=/dog/battery, so
nav_executive refuses / aborts tasks while the base bridge is not armed and ready.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    # not "params_file": launch arguments are global, and nav2.launch.py's params_file (Nav2 parameters)
    # would replace this one when both are included in one launch (robot.launch.py)
    params = LaunchConfiguration("agent_params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("agent_params_file",
                              default_value=os.path.join(share, "config", "agent_params.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("base_state_topic", default_value=""),
        DeclareLaunchArgument("battery_topic", default_value=""),
        Node(package="dog_nav_nodes", executable="place_registry", name="place_registry", output="screen",
             parameters=[params, {"use_sim_time": use_sim_time}]),
        Node(package="dog_nav_nodes", executable="nav_executive", name="nav_executive", output="screen",
             parameters=[params, {"use_sim_time": use_sim_time,
                                  "base_state_topic": LaunchConfiguration("base_state_topic"),
                                  "battery_topic": LaunchConfiguration("battery_topic")}]),
    ])
