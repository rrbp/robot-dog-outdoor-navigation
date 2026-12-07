"""Independent odometry, BTC localization/mapping, map_server, and unified Nav2 launch groups."""
import ctypes
import json
from math import isfinite
import os
from pathlib import Path
import signal

from ament_index_python.packages import get_package_share_directory
import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from scipy.spatial.transform import Rotation
from outdoor_navigation.launch_outcome import record_process_event


def process_started(event, context):
    path = LaunchConfiguration("process_status_file").perform(context)
    if path:
        record_process_event(path, "start", event)
    return []


def process_exited(event, context):
    path = LaunchConfiguration("process_status_file").perform(context)
    if path:
        # Shutdown-phase exits matter too: launch itself can return 0 after a child crash.
        record_process_event(path, "exit", event)
    return [] if context.is_shutdown else [
        EmitEvent(event=Shutdown(reason=f"{event.process_name} exited ({event.returncode})")),
    ]


def _default_btc_config(root: Path) -> str:
    installed = root / "install/btc_slam/share/btc_slam/config/btc_jt128.yaml"
    if installed.is_file():
        return str(installed)
    return str(root / "application/btc_slam/config/btc_jt128.yaml")


def _parse_initial_map_to_odom(raw: str):
    raw = (raw or "").strip()
    if not raw:
        return None
    if raw.startswith("["):
        vals = json.loads(raw)
    else:
        vals = [float(item.strip()) for item in raw.split(",") if item.strip()]
    if not isinstance(vals, list) or len(vals) != 7:
        raise ValueError(f"initial_map_to_odom must contain 7 floats, got: {raw!r}")
    parsed = [float(v) for v in vals]
    if not all(isfinite(v) for v in parsed):
        raise ValueError(f"initial_map_to_odom contains non-finite values: {raw!r}")
    return parsed


def session_group(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    root = Path(value("workspace"))
    app = root / "application"
    sim = value("use_sim_time") == "true"
    group = value("group")
    status_path = value("process_status_file")
    if status_path:
        Path(status_path).write_text("", encoding="utf-8")
    owner_pid = int(value("owner_pid"))
    if owner_pid or group in ("nav", "field"):
        # The console detaches ROS process groups for orderly shutdown. Give
        # their launch supervisor SIGINT if the owning console disappears.
        if ctypes.CDLL(None).prctl(1, int(signal.SIGINT), 0, 0, 0) != 0 or os.getppid() != owner_pid:
            raise RuntimeError("The ROS launch must have a live owning web console.")

    if group == "inputs":
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(app / "launch/live_sensors.launch.py")),
            launch_arguments={"workspace": str(root), "output_dir": value("output_dir")}.items(),
        )]

    if group in ("nav", "field"):
        # Unified persistent Nav2 stack: ThetaStarPlanner + MPPI + 2.5D traversability +
        # place_registry + nav_executive + DISARMED lite3_base_bridge (in live mode).
        from outdoor_navigation.field_profile import write_field_profile

        bringup = Path(get_package_share_directory("dog_nav_bringup"))
        startup_file = value("startup_status_file")
        profile_dir = Path(startup_file).parent if startup_file else Path(value("output_dir") or "/tmp/web_console_nav")
        profile_dir.mkdir(parents=True, exist_ok=True)
        field_parameters, _, _ = write_field_profile(profile_dir)
        start_base = value("start_base_bridge")
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup / "launch/grid_stack.launch.py")),
                launch_arguments={
                    "map_meta": value("map_meta"),
                    "use_sim_time": value("use_sim_time"),
                    "publish_map": "false",
                    "autostart": "false",
                    "with_agent": "false",
                    "start_base_bridge": start_base,
                    "auto_arm_on_goal": "true",
                    **field_parameters,
                }.items(),
            ),
            Node(
                package="outdoor_navigation",
                executable="navigation_startup",
                name="navigation_startup",
                parameters=[{"use_sim_time": sim, "startup_status_file": startup_file}],
                output="screen",
            ),
        ]

    if group == "odometry":
        transforms = yaml.safe_load(Path(value("extrinsics")).read_text())["transforms"]
        lidar = next(transform for transform in transforms if transform["child"] == "lidar")
        # Exactly one FAST process owns odom->base_link; the same LiDAR extrinsics
        # drive FAST's point transform and the static TF tree.
        params = yaml.safe_load((root / "third_party/fast_livo/config/jt128_lio.yaml").read_text())["/**"]["ros__parameters"]
        params["extrin_calib"]["extrinsic_T"] = lidar["translation"]
        params["extrin_calib"]["extrinsic_R"] = Rotation.from_quat(lidar["quaternion"]).as_matrix().flatten().tolist()
        params["imu"]["imu_int_frame"] = int(value("imu_init_samples"))
        params["use_sim_time"] = sim
        nodes = [Node(package="fast_livo", executable="fastlivo_mapping", name="laserMapping",
                      parameters=[params], output="screen")]
        for transform in transforms:
            coordinates = zip(("--x", "--y", "--z", "--qx", "--qy", "--qz", "--qw"),
                              transform["translation"] + transform["quaternion"])
            args = [part for flag, number in coordinates for part in (flag, str(number))]
            nodes.append(Node(
                package="tf2_ros", executable="static_transform_publisher",
                name="static_" + transform["child"], output="screen",
                arguments=args + ["--frame-id", transform["parent"], "--child-frame-id", transform["child"]],
                parameters=[{"use_sim_time": sim}],
            ))
        return nodes

    if group == "map":
        meta_path = Path(value("map_meta"))
        meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
        frame_id = meta.get("frame_id") or meta.get("frame") or "map"
        return [
            Node(
                package="nav2_map_server", executable="map_server", name="map_server",
                parameters=[{
                    "yaml_filename": str(meta_path.parent / meta["nav_grid"]),
                    "frame_id": frame_id,
                    "topic_name": "map",
                    "use_sim_time": sim,
                }],
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager", executable="lifecycle_manager", name="console_map_lifecycle",
                parameters=[{
                    "use_sim_time": sim,
                    "autostart": True,
                    "node_names": ["map_server"],
                    "bond_timeout": 0.0,
                    "attempt_respawn_reconnection": True,
                }],
                output="screen",
            ),
        ]

    if group == "planner":
        # Legacy alias kept only for backward compatibility with scripts.
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(app / "launch/global_planner.launch.py")),
                launch_arguments={
                    "workspace": str(root), "map_meta": value("map_meta"),
                    "publish_map": "false", "use_sim_time": value("use_sim_time"),
                }.items(),
            ),
            Node(package="outdoor_navigation", executable="planar_navigation",
                 parameters=[{"use_sim_time": sim, "project_clouds": False}], output="screen"),
            Node(package="outdoor_navigation", executable="local_traversability_25d",
                 name="local_traversability_25d", parameters=[{"use_sim_time": sim}], output="screen"),
        ]

    if group == "btc_localization":
        btc_cfg = value("btc_config") or _default_btc_config(root)
        params = {
            "map_dir": value("map_dir"),
            "btc_config": btc_cfg,
            "map_frame": value("map_frame"),
            "odom_frame": "odom",
            "base_frame": "base_link",
            "use_sim_time": sim,
        }
        init_pose = _parse_initial_map_to_odom(value("initial_map_to_odom"))
        if init_pose is not None:
            params["initial_map_to_odom"] = init_pose
        return [
            Node(
                package="btc_slam",
                executable="btc_localization_node",
                name="btc_localization_node",
                parameters=[params],
                output="screen",
            ),
        ]

    if group == "btc_mapping":
        btc_cfg = value("btc_config") or _default_btc_config(root)
        segformer_socket = value("segformer_socket")
        if not segformer_socket:
            raise ValueError("btc_mapping requires segformer_socket")
        segformer_python = str(root / ".venv_gpu/bin/python")
        segformer_script = str(app / "native_nav/segformer_mask_service.py")
        segformer_model = str(root / "models/segformer_b0")
        return [
            ExecuteProcess(
                cmd=[
                    segformer_python, "-u", segformer_script,
                    "--mode", "semantic6",
                    "--socket", segformer_socket,
                    "--model", segformer_model,
                    "--device", "cuda",
                ],
                name="segformer_mask_service",
                output="screen",
            ),
            Node(
                package="btc_slam",
                executable="btc_mapping_node",
                name="btc_mapping_node",
                parameters=[{
                    "mode": value("mode"),
                    "source_map_dir": value("source_map_dir"),
                    "staging_dir": value("staging_dir"),
                    "map_id": value("map_id"),
                    "display_name": value("display_name"),
                    "btc_config": btc_cfg,
                    "extrinsics_path": value("extrinsics_path"),
                    "segformer_socket": segformer_socket,
                    "map_frame": value("map_frame"),
                    "odom_frame": "odom",
                    "base_frame": "base_link",
                    "use_sim_time": sim,
                }],
                output="screen",
            ),
        ]

    raise ValueError(f"Unsupported launch group: {group}")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("workspace"),
        DeclareLaunchArgument(
            "group",
            choices=["inputs", "odometry", "btc_localization", "btc_mapping", "map", "planner", "nav", "field"],
        ),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("process_status_file", default_value=""),
        DeclareLaunchArgument("startup_status_file", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_base_bridge", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("imu_init_samples", default_value="500"),
        DeclareLaunchArgument("map_meta", default_value=""),
        DeclareLaunchArgument("owner_pid", default_value="0"),
        DeclareLaunchArgument("extrinsics", default_value=""),
        DeclareLaunchArgument("map_dir", default_value=""),
        DeclareLaunchArgument("btc_config", default_value=""),
        DeclareLaunchArgument("initial_map_to_odom", default_value=""),
        DeclareLaunchArgument("mode", default_value="new", choices=["new", "continue"]),
        DeclareLaunchArgument("source_map_dir", default_value=""),
        DeclareLaunchArgument("staging_dir", default_value=""),
        DeclareLaunchArgument("map_id", default_value=""),
        DeclareLaunchArgument("display_name", default_value=""),
        DeclareLaunchArgument("extrinsics_path", default_value=""),
        DeclareLaunchArgument("segformer_socket", default_value=""),
        DeclareLaunchArgument("map_frame", default_value="map"),
        SetLaunchConfiguration("sigterm_timeout", "60"),
        RegisterEventHandler(OnProcessStart(on_start=process_started)),
        RegisterEventHandler(OnProcessExit(on_exit=process_exited)),
        OpaqueFunction(function=session_group),
    ])
