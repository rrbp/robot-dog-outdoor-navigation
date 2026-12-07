"""Explicit sensor extrinsics; exactly one publisher for each dynamic TF edge."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_system(context):
    share = Path(get_package_share_directory("outdoor_navigation"))
    workspace = Path(LaunchConfiguration("workspace").perform(context))
    database = LaunchConfiguration("database_path").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    extrinsics_text = Path(LaunchConfiguration("extrinsics").perform(context)).read_text()
    extrinsics = yaml.safe_load(extrinsics_text)
    # 保存本次真正使用的外参，包括实验候选的来源；导出不能另读可能已改动的配置。
    map_directory = Path(database).parent
    if mode == "mapping":
        map_directory.mkdir(parents=True, exist_ok=True)
        (map_directory / "extrinsics.yaml").write_text(extrinsics_text)
    lio_params = yaml.safe_load((workspace / "third_party/fast_livo/config/jt128_lio.yaml").read_text())["/**"]["ros__parameters"]
    # 同一份外参同时供LIO点坐标变换和静态TF使用，避免两个不同的LiDAR安装位置。
    lidar = next(item for item in extrinsics["transforms"] if item["child"] == "lidar")
    from scipy.spatial.transform import Rotation
    lio_params["extrin_calib"]["extrinsic_T"] = lidar["translation"]
    lio_params["extrin_calib"]["extrinsic_R"] = Rotation.from_quat(lidar["quaternion"]).as_matrix().flatten().tolist()
    lio_params["use_sim_time"] = sim_time
    # Counts real IMU samples. Short captures can explicitly use their measured
    # initial stationary interval without changing the upstream 500-sample default.
    lio_params["imu"]["imu_int_frame"] = int(LaunchConfiguration("imu_init_samples").perform(context))
    # Optional foliage-filter & high-crop overrides (empty string preserves jt128_lio.yaml defaults).
    ff_params = lio_params["preprocess"].setdefault("foliage_filter", {})
    for arg_name, key in [
        ("foliage_filter_enabled", "enabled"),
        ("foliage_filter_low_objects", "enable_low_objects"),
        ("foliage_filter_trunks", "enable_trunks"),
        ("foliage_filter_log_stats", "log_stats"),
    ]:
        val = LaunchConfiguration(arg_name).perform(context).strip().lower()
        if val in ("true", "false"):
            ff_params[key] = (val == "true")
    ff_stride = LaunchConfiguration("foliage_filter_stride").perform(context).strip()
    if ff_stride:
        ff_params["stride"] = int(ff_stride)
    hc_val = LaunchConfiguration("high_crop_enabled").perform(context).strip().lower()
    if hc_val in ("true", "false"):
        lio_params["preprocess"]["high_crop_enabled"] = (hc_val == "true")
    actions = []
    for transform in extrinsics["transforms"]:
        t, q = transform["translation"], transform["quaternion"]
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher", name="static_" + transform["child"],
            arguments=["--x", str(t[0]), "--y", str(t[1]), "--z", str(t[2]), "--qx", str(q[0]), "--qy", str(q[1]),
                       "--qz", str(q[2]), "--qw", str(q[3]), "--frame-id", transform["parent"], "--child-frame-id", transform["child"]],
            parameters=[{"use_sim_time": sim_time}]))
    actions += [
        Node(package="fast_livo", executable="fastlivo_mapping", name="laserMapping", parameters=[lio_params],
             condition=IfCondition(LaunchConfiguration("lio")), output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch/mapping.launch.py")), launch_arguments={
            "mode": mode, "database_path": database, "use_sim_time": str(sim_time).lower(),
            "rtabmap_config": LaunchConfiguration("rtabmap_config"),
            "elevation": LaunchConfiguration("elevation"), "rviz": LaunchConfiguration("rviz"),
            "gpu_python": LaunchConfiguration("gpu_python")}.items()),
        Node(package="outdoor_navigation", executable="localization_state", name="localization_state",
             parameters=[str(share / "config/localization_health.yaml"),
                         {"mode": mode, "use_sim_time": sim_time,
                          "map_version": LaunchConfiguration("map_version"),
                          "navigation_outputs": LaunchConfiguration("navigation_outputs").perform(context) == "true"}], output="screen"),
        Node(package="outdoor_navigation", executable="annotations", name="annotations",
             parameters=[{"map_version": LaunchConfiguration("map_version"), "output_directory": str(Path(database).parent),
                          "input_file": LaunchConfiguration("annotations_file"), "use_sim_time": sim_time}],
             condition=IfCondition(LaunchConfiguration("annotations")), output="screen"),
        Node(package="outdoor_navigation", executable="semantic_mapping", name="semantic_mapping",
             prefix=LaunchConfiguration("gpu_python"),
             parameters=[{"mode": mode, "map_directory": str(Path(database).parent), "model_directory": str(workspace / "models/segformer_b0"),
                          "use_sim_time": sim_time}], condition=IfCondition(LaunchConfiguration("semantics")), output="screen"),
        Node(package="outdoor_navigation", executable="terrain_layers", name="terrain_layers", parameters=[{"use_sim_time": sim_time}],
             condition=IfCondition(LaunchConfiguration("elevation")), output="screen"),
    ]
    return actions


def generate_launch_description():
    workspace = "/home/zhaolab/outdoor_navigation"
    return LaunchDescription([
        DeclareLaunchArgument("workspace", default_value=workspace),
        DeclareLaunchArgument("mode", default_value="mapping", choices=["mapping", "localization"]),
        DeclareLaunchArgument("database_path", default_value=workspace + "/maps/site_working/rtabmap.db"),
        DeclareLaunchArgument("map_version", default_value="site_v1"),
        DeclareLaunchArgument("extrinsics", default_value=workspace + "/application/config/extrinsics.yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("rtabmap_config", default_value=workspace + "/application/config/rtabmap_b.yaml"),
        DeclareLaunchArgument("lio", default_value="true"),
        DeclareLaunchArgument("navigation_outputs", default_value="false"),
        DeclareLaunchArgument("imu_init_samples", default_value="500"),
        DeclareLaunchArgument("foliage_filter_enabled", default_value="", description="Override preprocess.foliage_filter.enabled (true/false; empty keeps YAML)"),
        DeclareLaunchArgument("foliage_filter_low_objects", default_value="", description="Override preprocess.foliage_filter.enable_low_objects (true/false; empty keeps YAML)"),
        DeclareLaunchArgument("foliage_filter_trunks", default_value="", description="Override preprocess.foliage_filter.enable_trunks (true/false; empty keeps YAML)"),
        DeclareLaunchArgument("foliage_filter_stride", default_value="", description="Override preprocess.foliage_filter.stride (integer >= 1; empty keeps YAML)"),
        DeclareLaunchArgument("foliage_filter_log_stats", default_value="", description="Override preprocess.foliage_filter.log_stats (true/false; empty keeps YAML)"),
        DeclareLaunchArgument("high_crop_enabled", default_value="", description="Override preprocess.high_crop_enabled (true/false; empty keeps YAML)"),
        DeclareLaunchArgument("elevation", default_value="true"),
        DeclareLaunchArgument("semantics", default_value="true"),
        DeclareLaunchArgument("annotations", default_value="true"),
        DeclareLaunchArgument("annotations_file", default_value=""),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("gpu_python", default_value=workspace + "/.venv_gpu/bin/python"),
        OpaqueFunction(function=launch_system),
    ])
