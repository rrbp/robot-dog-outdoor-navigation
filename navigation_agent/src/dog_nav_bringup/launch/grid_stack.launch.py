"""Grid Nav2 + place registry/executive; optional Agent and DISARMED base bridge.

Localization and sensors are supplied separately. The default velocity output is
/grid_nav/cmd_vel and no base bridge is launched. All map consumers share map_meta.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("dog_nav_bringup")
    cfg = os.path.join(share, "config")
    lc = LaunchConfiguration
    common = [os.path.join(cfg, "agent_params.yaml"),
              {"navigation_mode": "grid", "map_meta": lc("map_meta"),
               "use_sim_time": lc("use_sim_time"), "nominal_speed": lc("nominal_speed")}]
    return LaunchDescription([
        DeclareLaunchArgument("map_meta", default_value="/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/map_meta.yaml"),
        DeclareLaunchArgument("robot_params_file", default_value=os.path.join(cfg, "nav2_params_lite3.yaml")),
        DeclareLaunchArgument("base_params_file", default_value=os.path.join(cfg, "lite3_base.yaml")),
        DeclareLaunchArgument("nominal_speed", default_value="0.3"),
        DeclareLaunchArgument("publish_map", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_composition", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/grid_nav/cmd_vel"),
        DeclareLaunchArgument("base_state_topic", default_value="/dog/base_state"),
        DeclareLaunchArgument("auto_arm_on_goal", default_value="false"),
        DeclareLaunchArgument("battery_topic", default_value="/dog/battery"),
        DeclareLaunchArgument("with_agent", default_value="false"),
        DeclareLaunchArgument("start_base_bridge", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "grid_nav.launch.py")),
            launch_arguments={"map_meta": lc("map_meta"), "publish_map": lc("publish_map"), "autostart": lc("autostart"),
                              "robot_params_file": lc("robot_params_file"),
                              "use_sim_time": lc("use_sim_time"), "use_composition": lc("use_composition"), "cmd_vel_topic": lc("cmd_vel_topic")}.items()),
        Node(package="dog_nav_nodes", executable="place_registry", name="place_registry", output="screen",
             parameters=common),
        Node(package="dog_nav_nodes", executable="nav_executive", name="nav_executive", output="screen",
             parameters=common + [{"auto_arm_on_goal": lc("auto_arm_on_goal"), "robot_base_frame": "nav_base", "base_state_topic": lc("base_state_topic"), "battery_topic": lc("battery_topic")}]),
        Node(condition=IfCondition(lc("with_agent")), package="dog_nav_agent", executable="agent_node",
             name="agent_core", output="screen", parameters=common),
        Node(condition=IfCondition(lc("start_base_bridge")), package="dog_nav_base", executable="lite3_base_bridge",
             name="lite3_base_bridge", output="screen", parameters=[lc("base_params_file"),
                 {"cmd_vel_topic": lc("cmd_vel_topic"), "publish_odom_tf": False,
                  "odom_topic": "/dog/leg_odom", "use_sim_time": lc("use_sim_time")}]),
    ])
