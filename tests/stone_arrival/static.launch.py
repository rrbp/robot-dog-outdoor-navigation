"""Static-only native planner using the field map and planner parameters."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("dog_nav_bringup")) / "config"
    field = Path("runs/web_console/866b3f8cb5014656b6bf9fc9b1b84118/nav2_lite3_field.yaml").resolve()
    grid = Path("maps/lite3_480s_stride4/nav_grid.yaml").resolve()
    return LaunchDescription([
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="stone_static_transform",
             arguments=["--frame-id", "map", "--child-frame-id", "base_link"]),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": str(grid), "frame_id": "map"}]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[str(config / "nav2_params.yaml"), str(field),
                         str(config / "lidar_obstacles.yaml"),
                         str(Path("tests/stone_arrival/static_params.yaml").resolve())]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="stone_static_lifecycle",
             parameters=[{"autostart": True, "node_names": ["map_server", "planner_server"]}]),
    ])

