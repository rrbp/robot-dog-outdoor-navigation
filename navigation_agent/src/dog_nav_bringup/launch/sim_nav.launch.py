"""Headless simulation stand-in for the real robot + Nav2 (development phase only).

Gazebo Harmonic runs Nav2's stock depot world with a TurtleBot4 (a generic diff-drive robot, NOT the dog).
Fake upstreams:
  - map->odom: dog_nav_nodes sim_ground_truth, from Gazebo's true robot pose (PosePublisher added by
    urdf/sim_tb4_with_true_pose.urdf.xacro), so map->base_link is the true pose and wheel-odometry drift is
    removed. Frame map = Gazebo world + (8, 0): the robot spawns at world (-8, 0, yaw 0) = map origin,
    as for Nav2's own depot map. (A static identity map->odom was used first; drift after recoveries
    then shifted lidar obstacles by about a metre onto the roads.)
  - odom->base_link, /odom, /scan: from Gazebo via ros_gz_bridge.
  - /localization/status: dog_nav_nodes fake_localization (switch with ros2 param set).
Also starts place_registry + nav_executive (executive.launch.py).
Obstacle sensing in sim is the 2-D LaserScan /scan; on the dog it will be a PointCloud2.

Run:  ros2 launch dog_nav_bringup sim_nav.launch.py
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_MAP_DIR = "/home/zhaolab/outdoor_navigation/navigation_agent/maps/sample/current"


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    sim_dir = get_package_share_directory("nav2_minimal_tb4_sim")
    # TurtleBot4 + Gazebo PosePublisher (true pose for sim_ground_truth)
    robot_xacro = os.path.join(share, "urdf", "sim_tb4_with_true_pose.urdf.xacro")

    world_sdf = tempfile.mktemp(prefix="dog_nav_", suffix=".sdf")
    make_world = ExecuteProcess(cmd=["xacro", "-o", world_sdf, "headless:=True",
                                     os.path.join(sim_dir, "worlds", "depot.sdf")])
    gazebo = ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "--headless-rendering", world_sdf], output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("map_dir", default_value=DEFAULT_MAP_DIR),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(sim_dir, "worlds")),
        make_world,
        TimerAction(period=2.0, actions=[gazebo]),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))])),

        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"use_sim_time": True, "robot_description":
                          ParameterValue(Command(["xacro", " ", robot_xacro]), value_type=str)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim_dir, "launch", "spawn_tb4.launch.py")),
            launch_arguments={"use_sim_time": "true", "robot_name": "nav2_turtlebot4",
                              "x_pose": "-8.0", "y_pose": "0.0", "z_pose": "0.01", "yaw": "0.0"}.items()),

        Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge_true_poses", output="screen",
             arguments=["/model/turtlebot4/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"],
             parameters=[{"use_sim_time": True}]),
        Node(package="dog_nav_nodes", executable="sim_ground_truth", name="sim_ground_truth", output="screen",
             parameters=[{"use_sim_time": True, "model_name": "nav2_turtlebot4",
                          "poses_topic": "/model/turtlebot4/pose"}]),

        TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav2.launch.py")),
            launch_arguments={"map_dir": LaunchConfiguration("map_dir"), "use_sim_time": "true"}.items())]),

        # fake /localization/status (mapping module stand-in) + our own nodes
        Node(package="dog_nav_nodes", executable="fake_localization", name="fake_localization",
             output="screen", parameters=[{"use_sim_time": True}]),
        TimerAction(period=12.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "executive.launch.py")),
            launch_arguments={"use_sim_time": "true"}.items())]),
    ])
