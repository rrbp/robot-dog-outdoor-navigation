"""No bridge, agent, map, recovery behavior or authorization service is started."""
from pathlib import Path
import yaml
import tempfile
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import RegisterEventHandler, OpaqueFunction, IncludeLaunchDescription
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    source = Path('/home/zhaolab/outdoor_navigation')
    base = source / 'navigation_agent/src/dog_nav_bringup/config'
    overlay = source / 'application/config/point_goal_test.yaml'
    merged = {}
    def merge(dst, src):
        for key, value in src.items():
            if isinstance(value, dict):
                merge(dst.setdefault(key, {}), value)
            else:
                dst[key] = value
    for path in [base/'nav2_params.yaml', base/'nav2_params_lite3.yaml', base/'lidar_obstacles.yaml', overlay]:
        merge(merged, yaml.safe_load(path.read_text()))
    specifications = [('planner_server','nav2_planner'), ('controller_server','nav2_controller'), ('bt_navigator','nav2_bt_navigator'), ('velocity_smoother','nav2_velocity_smoother'), ('collision_monitor','nav2_collision_monitor')]
    parameter_file = tempfile.NamedTemporaryFile(mode='w', prefix='point_goal_test_', suffix='.yaml', delete=False)
    yaml.safe_dump(merged, parameter_file)
    parameter_file.close()
    nodes = [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(get_package_share_directory("dog_nav_bringup")) / "launch/lidar_obstacles.launch.py")),
        launch_arguments={"use_sim_time": "false"}.items())]
    for name, package in specifications:
        parameters = [parameter_file.name]
        remaps = []
        if name == 'controller_server':
            remaps = [('cmd_vel','/point_goal_test/cmd_vel_raw')]
        if name == 'velocity_smoother':
            remaps = [('cmd_vel','/point_goal_test/cmd_vel_raw'),('cmd_vel_smoothed','/point_goal_test/cmd_vel_smoothed')]
        nodes.append(Node(package=package, executable=name, name=name, parameters=parameters, remappings=remaps, output='screen'))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='point_goal_test_lifecycle', parameters=[{'autostart':True,'node_names':[s[0] for s in specifications]}], output='screen'))
    nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: Path(parameter_file.name).unlink(missing_ok=True))])))
    return LaunchDescription(nodes)
