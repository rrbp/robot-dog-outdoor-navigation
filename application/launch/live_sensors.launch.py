"""Live sensor publishers only: no LIO, TF or robot control; wall-clock stamps."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def launch_sensors(context):
    root = Path(LaunchConfiguration('workspace').perform(context))
    output = Path(LaunchConfiguration('output_dir').perform(context))
    output.mkdir(parents=True, exist_ok=True)
    return [ExecuteProcess(cmd=cmd, cwd=str(output), output='screen') for cmd in [
        [str(root / '.venv_camera/bin/python'), '-u', str(root / 'application/live/nonmotion_camera_bridge.py')],
        ['/usr/bin/python3', '-u', str(root / 'application/live/nonmotion_imu_bridge.py')],
        [str(root / 'build/native_sensors/nonmotion_lidar_bridge')],
    ]]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workspace', default_value='/home/zhaolab/outdoor_navigation'),
        DeclareLaunchArgument('output_dir', default_value=PathJoinSubstitution([
            LaunchConfiguration('workspace'), 'runs/navigation_session/sensors'])),
        OpaqueFunction(function=launch_sensors),
    ])
