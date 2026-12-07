"""Compare both real field entry points without executing any launch action."""
from hashlib import sha256
import importlib.util
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import yaml


ROOT = Path(__file__).resolve().parents[2]


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def check(web_directory):
    runner = load_module("field_runner", ROOT / "application/scripts/outdoor_field_session.py")
    console = load_module("console_launch", ROOT / "application/web_console/console_session.launch.py")
    context = LaunchContext()
    context.launch_configurations.update(
        workspace=str(ROOT), use_sim_time="false", group="field",
        owner_pid=str(os.getppid()), map_meta=str(runner.MAP_META),
        startup_status_file=str(web_directory / "field_startup.json"),
    )
    # Replace the parent-death signal side effect while building the action list.
    with patch.object(console.ctypes, "CDLL"):
        console.ctypes.CDLL.return_value.prctl.return_value = 0
        actions = console.session_group(context)
    include = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
    web = {
        key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
        for key, value in include.launch_arguments
    }

    with TemporaryDirectory() as directory:
        manifest = runner.prepare(Path(directory))
        terminal = dict(arg.split(":=", 1) for arg in manifest["commands"]["launch"] if ":=" in arg)
        for key in ("robot_params_file", "base_params_file"):
            web_bytes = Path(web[key]).read_bytes()
            assert web_bytes == Path(terminal[key]).read_bytes(), key
            print(f"{key}: {sha256(web_bytes).hexdigest()}")
    assert web["nominal_speed"] == terminal["nominal_speed"] == "1.0"
    assert web["autostart"] == "false"
    assert manifest["automatic_arm"] is False
    assert manifest["automatic_navigation_goal"] is False

    robot = yaml.safe_load(Path(web["robot_params_file"]).read_text())
    controller = robot["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = robot["velocity_smoother"]["ros__parameters"]
    bridge = yaml.safe_load(Path(web["base_params_file"]).read_text())["lite3_base_bridge"]["ros__parameters"]
    limits = [1.0, 0.5, 0.4]  # vendor UDP range is ±1.0, ±0.5 and ±1.5 respectively
    assert limits == [controller["vx_max"], controller["vy_max"], controller["wz_max"]]
    assert limits == smoother["max_velocity"]
    assert limits == [bridge["max_vx"], bridge["max_vy"], bridge["max_wz"]]
    assert smoother["min_velocity"] == [controller["vx_min"], -limits[1], -limits[2]]
    assert bridge["max_reverse_vx"] == -controller["vx_min"]
    assert controller["motion_model"] == "Omni" and bridge["lateral_sign"] == 1
    assert [controller[key] for key in ("ax_max", "ay_max", "az_max")] == [1.0, 1.0, 1.0]
    assert [controller[key] for key in ("ax_min", "ay_min")] == [-1.0, -1.0]
    assert smoother["max_accel"] == [0.5, 0.5, 1.0]
    assert smoother["max_decel"] == [-0.8, -0.8, -1.0]
    assert controller["PathAlignCritic"] == {"offset_from_furthest": 5, "use_path_orientations": True}
    assert controller["PathAngleCritic"]["enabled"] is False
    route_smoother = robot["smoother_server"]["ros__parameters"]["route_smoother"]
    assert route_smoother["plugin"] == "outdoor_navigation::ForwardTangentSmoother"
    plugins = Path(get_package_share_directory("outdoor_nav2_field_plugins")) / "plugins.xml"
    assert route_smoother["plugin"] in plugins.read_text()

    bringup = Path(get_package_share_directory("dog_nav_bringup")) / "config"
    nav2 = yaml.safe_load((bringup / "nav2_params.yaml").read_text())
    native = nav2["controller_server"]["ros__parameters"]["FollowPath"]
    horizon = native["time_steps"] * native["model_dt"] * math.hypot(*limits[:2])
    assert math.isclose(controller["prune_distance"], horizon)
    costmap = nav2["local_costmap"]["local_costmap"]["ros__parameters"]
    assert min(costmap["width"], costmap["height"]) / 2 > horizon + 0.5

    app = ROOT / "application"
    share = Path(get_package_share_directory("outdoor_navigation"))
    from outdoor_navigation import field_profile

    for source, installed in [
        (app / "config/lite3_field.yaml", share / "config/lite3_field.yaml"),
        (app / "outdoor_navigation/field_profile.py", Path(field_profile.__file__)),
        (app / "scripts/outdoor_field_session.py", share / "scripts/outdoor_field_session.py"),
    ]:
        installed_bytes = installed.read_bytes()
        assert source.read_bytes() == installed_bytes, source
        print(f"{source.name}: {sha256(installed_bytes).hexdigest()}")
    print(f"PASS: matching field entries and installed files, MPPI path horizon {horizon:.3f} m")


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        check(Path(directory))
