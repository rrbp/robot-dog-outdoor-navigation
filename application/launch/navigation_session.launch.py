"""Saved-map session: localization owns map/LIO/TF; Agent and base bridge opt in.

Use start_sensors:=false with external recorded inputs and use_sim_time:=true.
Hardware bridges stamp wall time. LLM service is externally supplied.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    app = Path(get_package_share_directory('outdoor_navigation')) / 'launch'
    nav = Path(get_package_share_directory('dog_nav_bringup')) / 'launch'
    return LaunchDescription([
        DeclareLaunchArgument('workspace', default_value='/home/zhaolab/outdoor_navigation'),
        DeclareLaunchArgument('map_meta', default_value=PathJoinSubstitution([
            lc('workspace'), 'maps/indoor_192s_v1/map_meta.yaml'])),
        DeclareLaunchArgument('robot_params_file', default_value=str(nav.parent / 'config/nav2_params_lite3.yaml')),
        DeclareLaunchArgument('base_params_file', default_value=str(nav.parent / 'config/lite3_base.yaml')),
        DeclareLaunchArgument('nominal_speed', default_value='0.3'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_sensors', default_value='true'),
        DeclareLaunchArgument('sensor_output_dir', default_value=PathJoinSubstitution([
            lc('workspace'), 'runs/navigation_session/sensors'])),
        DeclareLaunchArgument('with_agent', default_value='false'),
        DeclareLaunchArgument('start_base_bridge', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/grid_nav/cmd_vel'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(app / 'live_sensors.launch.py')),
            condition=IfCondition(lc('start_sensors')),
            launch_arguments={'workspace': lc('workspace'), 'output_dir': lc('sensor_output_dir')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(app / 'saved_map_localization.launch.py')),
            launch_arguments={'workspace': lc('workspace'), 'map_meta': lc('map_meta'),
                              'use_sim_time': lc('use_sim_time'), 'lio': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'grid_stack.launch.py')),
            launch_arguments={'map_meta': lc('map_meta'), 'publish_map': 'false', 'autostart': 'false',
                              'robot_params_file': lc('robot_params_file'), 'base_params_file': lc('base_params_file'),
                              'nominal_speed': lc('nominal_speed'),
                              'use_sim_time': lc('use_sim_time'), 'with_agent': lc('with_agent'),
                              'start_base_bridge': lc('start_base_bridge'),
                              'use_composition': lc('use_composition'),
                              'cmd_vel_topic': lc('cmd_vel_topic')}.items()),
        Node(package='outdoor_navigation', executable='navigation_startup', name='navigation_startup',
             parameters=[{'use_sim_time': lc('use_sim_time')}], output='screen'),
    ])
