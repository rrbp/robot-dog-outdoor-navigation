"""RGB-D/LiDAR global mapping and odometry-frame local terrain; sensors are external."""

import os
from pathlib import Path
import uuid

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    directory = Path(__file__).parent.parent
    config = directory / "config"
    mode = LaunchConfiguration("mode")
    use_sim_time = LaunchConfiguration("use_sim_time")
    semantic_mask = LaunchConfiguration("semantic_mask")
    semantic_mask_socket = LaunchConfiguration("semantic_mask_socket")
    default_socket = f"/tmp/outdoor_nav_segformer_{os.getpid()}_{uuid.uuid4().hex[:8]}.sock"

    # RTAB core parameters are strings, while ROS wrapper parameters have native types.
    mapping = ParameterValue(
        PythonExpression(["'true' if '", mode, "' == 'mapping' else 'false'"]),
        value_type=str,
    )
    localization = ParameterValue(
        PythonExpression(["'false' if '", mode, "' == 'mapping' else 'true'"]),
        value_type=str,
    )
    displacement = ParameterValue(
        PythonExpression(["'0.1' if '", mode, "' == 'mapping' else '0.0'"]),
        value_type=str,
    )
    effective_semantic_socket = ParameterValue(
        PythonExpression(["'", semantic_mask_socket, "' if '", semantic_mask, "' == 'true' else ''"]),
        value_type=str,
    )
    use_odom_features = ParameterValue(
        PythonExpression(["'true' if '", semantic_mask, "' == 'true' else 'false'"]),
        value_type=str,
    )
    max_features = ParameterValue(
        PythonExpression(["'300' if '", semantic_mask, "' == 'true' else '500'"]),
        value_type=str,
    )
    loop_thr = ParameterValue(
        PythonExpression(["'0.11' if '", mode, "' == 'mapping' else '0.08'"]),
        value_type=str,
    )
    vis_min_inliers = ParameterValue(
        PythonExpression(["'16' if '", mode, "' == 'mapping' else '12'"]),
        value_type=str,
    )
    icp_max_translation = ParameterValue(
        PythonExpression(["'0.5' if '", mode, "' == 'mapping' else '0.8'"]),
        value_type=str,
    )
    icp_corr_ratio = ParameterValue(
        PythonExpression(["'0.2' if '", mode, "' == 'mapping' else '0.15'"]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="mapping", choices=["mapping", "localization"]),
        DeclareLaunchArgument("database_path", default_value="/home/zhaolab/outdoor_navigation/maps/site/rtabmap.db"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rtabmap_config", default_value=str(config / "rtabmap_b.yaml")),
        DeclareLaunchArgument("elevation", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("gpu_python", default_value="/home/zhaolab/outdoor_navigation/.venv_gpu/bin/python"),
        DeclareLaunchArgument("semantic_mask", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("semantic_mask_model", default_value=str(directory.parent / "models" / "segformer_b0")),
        DeclareLaunchArgument("semantic_mask_socket", default_value=default_socket),
        Node(
            package="rtabmap_sync", executable="rgbd_sync", name="rgbd_sync", namespace="rtabmap",
            parameters=[LaunchConfiguration("rtabmap_config"), {"use_sim_time": use_sim_time}],
            remappings=[
                ("rgb/image", "/camera/color/image_raw"),
                ("depth/image", "/camera/aligned_depth_to_color/image_raw"),
                ("rgb/camera_info", "/camera/color/camera_info"),
            ], output="screen",
        ),
        Node(
            package="rtabmap_slam", executable="rtabmap", name="rtabmap", namespace="rtabmap",
            parameters=[LaunchConfiguration("rtabmap_config"), {
                "use_sim_time": use_sim_time,
                "database_path": LaunchConfiguration("database_path"),
                "semantic_mask_socket": effective_semantic_socket,
                "Mem/IncrementalMemory": mapping,
                "Mem/InitWMWithAllNodes": localization,
                "Mem/LocalizationReadOnly": localization,
                # Saved-map localization must not invent a startup origin.
                "RGBD/StartAtOrigin": mapping,
                # Start localization without spatial proximity. The adapter enables
                # it once after native loop_closure_id > 0, without other gates.
                "RGBD/ProximityBySpace": mapping,
                # Localization must actually rematch at 1 Hz even while stationary.
                "RGBD/LinearUpdate": displacement,
                "RGBD/AngularUpdate": displacement,
                # Scheme-A semantic BoW masking and validated mapping/localization split.
                "Kp/MaxFeatures": max_features,
                "Vis/MaxFeatures": max_features,
                "Mem/UseOdomFeatures": use_odom_features,
                "Rtabmap/LoopThr": loop_thr,
                "Vis/MinInliers": vis_min_inliers,
                "Icp/MaxTranslation": icp_max_translation,
                "Icp/CorrespondenceRatio": icp_corr_ratio,
                "RGBD/MaxOdomCacheSize": "10",
                "RGBD/OptimizeMaxError": "5.0",
            }],
            remappings=[("scan_cloud", "/lio/cloud_deskewed")],
            output="screen",
        ),
        # Start after rtabmap so shutdown SIGINT reaches rtabmap first.
        ExecuteProcess(
            cmd=[
                LaunchConfiguration("gpu_python"),
                str(directory / "native_nav" / "segformer_mask_service.py"),
                "--socket", LaunchConfiguration("semantic_mask_socket"),
                "--model", LaunchConfiguration("semantic_mask_model"),
                "--device", "cuda",
            ],
            name="segformer_mask_service",
            condition=IfCondition(semantic_mask),
            output="screen",
        ),
        Node(
            package="rtabmap_util", executable="point_cloud_xyz", name="depth_cloud",
            parameters=[LaunchConfiguration("rtabmap_config"), {"use_sim_time": use_sim_time}],
            remappings=[
                ("depth/image", "/camera/aligned_depth_to_color/image_raw"),
                ("depth/camera_info", "/camera/color/camera_info"),
                ("cloud", "/camera/depth/points"),
            ], condition=IfCondition(LaunchConfiguration("elevation")), output="screen",
        ),
        Node(
            package="elevation_mapping_cupy", executable="elevation_mapping_node.py", name="elevation_mapping_node",
            prefix=LaunchConfiguration("gpu_python"),
            parameters=[
                PathJoinSubstitution([FindPackageShare("elevation_mapping_cupy"), "config", "core", "core_param.yaml"]),
                str(config / "elevation.yaml"),
                {"use_sim_time": use_sim_time, "plugin_config_file": str(config / "elevation_plugins.yaml")},
            ],
            remappings=[("/elevation_mapping_node/elevation_map_raw", "/terrain/local")],
            condition=IfCondition(LaunchConfiguration("elevation")), output="screen",
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", str(directory / "rviz" / "mapping.rviz")],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(LaunchConfiguration("rviz")), output="screen",
        ),
    ])
