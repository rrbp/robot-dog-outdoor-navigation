"""Live odometry/perception for a local goal test; no robot-command sender."""
from pathlib import Path
import yaml
import numpy as np
from scipy.spatial.transform import Rotation
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root=Path('/home/zhaolab/outdoor_navigation')
    output=root/'tests/output/point_goal_test/live'
    output.mkdir(parents=True,exist_ok=True)
    parameters=yaml.safe_load((root/'third_party/fast_livo/config/jt128_lio.yaml').read_text())['/**']['ros__parameters']
    parameters['use_sim_time']=False
    translation=parameters['extrin_calib']['extrinsic_T']
    rotation=Rotation.from_matrix(np.array(parameters['extrin_calib']['extrinsic_R']).reshape(3,3)).as_quat()
    # Same nominal LiDAR->body-IMU extrinsic as existing FAST input. FAST alone
    # publishes odom->base_link; no map frame/global localization is introduced.
    return LaunchDescription([
        ExecuteProcess(cmd=['/usr/bin/python3','-u',str(root/'application/live/nonmotion_imu_bridge.py')],
                       cwd=str(output),output='screen'),
        ExecuteProcess(cmd=[str(root/'build/native_sensors/nonmotion_lidar_bridge')],
                       cwd=str(output),output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',name='point_goal_lidar_extrinsic',
             arguments=['--x',str(translation[0]),'--y',str(translation[1]),'--z',str(translation[2]),
                        '--qx',str(rotation[0]),'--qy',str(rotation[1]),'--qz',str(rotation[2]),'--qw',str(rotation[3]),
                        '--frame-id','base_link','--child-frame-id','lidar']),
        Node(package='fast_livo',executable='fastlivo_mapping',name='laserMapping',
             parameters=[parameters],output='screen'),
    ])
