"""On the robot (no simulation): Nav2 + base bridge + place_registry + nav_executive. Used by dognav-nav.service.

  Nav2 (nav2_params.yaml + nav2_params_lite3.yaml overlay) --/cmd_vel--> lite3_base_bridge --UDP--> Lite3
  lite3_base_bridge --> /odom, odom->base_link, /dog/base_state, /dog/battery
  nav_executive refuses / aborts tasks while /dog/base_state is not armed and ready.

The map package comes from agent_params.yaml (map_root/current) unless map_dir is given.
Localization (map->odom, /localization/status) and the lidar cloud come from the mapping module.
The bridge starts DISARMED: nothing is sent to the robot until an operator calls
  ros2 service call /lite3_base_bridge/arm std_srvs/srv/Trigger
Testing without the robot: robot_ip:=127.0.0.1 command_port:=43993 state_listen_port:=43997 with
`ros2 run dog_nav_base fake_lite3` (docs/lite3_base_bridge.md).

Run:  ros2 launch dog_nav_bringup robot.launch.py [map_dir:=...] [robot_ip:=...]
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    cfg = os.path.join(share, "config")
    with open(os.path.join(cfg, "agent_params.yaml")) as f:
        map_root = yaml.safe_load(f)["/**"]["ros__parameters"]["map_root"]
    with open(os.path.join(cfg, "lite3_base.yaml")) as f:
        base = yaml.safe_load(f)["lite3_base_bridge"]["ros__parameters"]
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("map_dir", default_value=os.path.join(map_root, "current")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot_ip", default_value=base["robot_ip"]),
        DeclareLaunchArgument("command_port", default_value=str(base["command_port"])),
        DeclareLaunchArgument("state_listen_port", default_value=str(base["state_listen_port"])),
        Node(package="dog_nav_base", executable="lite3_base_bridge", name="lite3_base_bridge", output="screen",
             parameters=[os.path.join(cfg, "lite3_base.yaml"),
                         {"robot_ip": lc("robot_ip"),
                          "command_port": ParameterValue(lc("command_port"), value_type=int),
                          "state_listen_port": ParameterValue(lc("state_listen_port"), value_type=int)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav2.launch.py")),
            launch_arguments={"map_dir": lc("map_dir"), "use_sim_time": lc("use_sim_time"),
                              "robot_params_file": os.path.join(cfg, "nav2_params_lite3.yaml")}.items()),
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "executive.launch.py")),
            launch_arguments={"use_sim_time": lc("use_sim_time"), "base_state_topic": base["state_topic"],
                              "battery_topic": base["battery_topic"]}.items())]),
    ])
