"""Run only the existing downstream map and native grid planner, isolated from the robot."""
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


WORKSPACE = Path('/home/zhaolab/outdoor_navigation')
OUT = WORKSPACE / 'tests/output/route_preview'


def generate_launch_description():
    request = json.loads((OUT / 'request.json').read_text())
    config = WORKSPACE / 'navigation_agent/src/dog_nav_bringup/config'
    params = [str(config / 'nav2_params.yaml'), str(config / 'nav2_params_lite3.yaml'),
              str(OUT / 'preview_params.yaml')]
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '98'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        DeclareLaunchArgument('allow_unknown', default_value='true'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='preview_start_transform', output='screen', arguments=[
                 '--x', str(request['start']['x']), '--y', str(request['start']['y']), '--z', '0',
                 '--roll', '0', '--pitch', '0', '--yaw', '0',
                 '--frame-id', 'map', '--child-frame-id', 'preview_base']),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[{'use_sim_time': False, 'frame_id': 'map',
                 'yaml_filename': str(WORKSPACE / 'tests/output/terrain_sampling/grid_coarse/navigation/nav_grid.yaml')}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=params + [{
                 'use_sim_time': False,
                 'GridBased.allow_unknown': ParameterValue(LaunchConfiguration('allow_unknown'), value_type=bool)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='preview_lifecycle_manager', output='screen', parameters=[{
                 'use_sim_time': False, 'autostart': True,
                 'node_names': ['map_server', 'planner_server']}]),
    ])
