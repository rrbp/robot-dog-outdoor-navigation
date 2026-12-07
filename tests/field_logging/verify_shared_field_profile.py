"""Compare both real field entry points without executing any launch action."""
from hashlib import sha256
import ast
import importlib.util
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    # Populate declared defaults without executing any launch action. This
    # includes process_status_file and defaults used by the other session groups.
    for action in console.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument) and action.default_value is not None:
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(
        workspace=str(ROOT), use_sim_time="false", group="field",
        owner_pid=str(os.getppid()), map_meta=str(runner.MAP_META),
        output_dir=str(web_directory), process_status_file=str(web_directory / "process_status.jsonl"),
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
    required_topics = {"/navigation/controller_reference", "/navigation/map_correction"}
    assert required_topics <= set(runner.TOPICS)
    assert required_topics <= set(manifest["commands"]["bag"])
    workflow_tree = ast.parse((ROOT / "application/web_console/workflow.py").read_text())
    web_topics = next(
        ast.literal_eval(node.value) for node in workflow_tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "FIELD_BAG_TOPICS"
                for target in node.targets)
    )
    assert required_topics <= set(web_topics)

    robot = yaml.safe_load(Path(web["robot_params_file"]).read_text())
    controller = robot["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = robot["velocity_smoother"]["ros__parameters"]
    bridge = yaml.safe_load(Path(web["base_params_file"]).read_text())["lite3_base_bridge"]["ros__parameters"]
    limits = [1.0, 0.0, 0.4]
    assert limits == [controller["vx_max"], controller["vy_max"], controller["wz_max"]]
    assert limits == smoother["max_velocity"]
    assert limits == [bridge["max_vx"], bridge["max_vy"], bridge["max_wz"]]
    assert smoother["min_velocity"] == [controller["vx_min"], -limits[1], -limits[2]]
    assert controller["vx_min"] == 0.0
    # The bridge retains its existing recovery/interface reverse capability;
    # autonomous forward commands are restricted by controller and smoother.
    assert bridge["max_reverse_vx"] >= -controller["vx_min"]
    assert controller["motion_model"] == "DiffDrive" and bridge["lateral_sign"] == 1
    assert controller["plugin"] == "outdoor_navigation::ForwardSegmentController"
    assert controller["tracking_plugin"] == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    assert controller["allow_reversing"] is False
    assert controller["use_collision_detection"] is True
    assert controller["use_rotate_to_heading"] is True
    assert controller["desired_linear_vel"] == limits[0]
    assert [controller[key] for key in ("ax_max", "ay_max", "az_max")] == [0.5, 0.5, 1.0]
    assert [controller[key] for key in ("ax_min", "ay_min")] == [-0.8, -0.8]
    assert smoother["max_accel"] == [0.5, 0.5, 1.0]
    assert smoother["max_decel"] == [-0.8, -0.8, -1.0]
    route_smoother = robot["smoother_server"]["ros__parameters"]["route_smoother"]
    assert route_smoother["plugin"] == "outdoor_navigation::LatticeIdentitySmoother"
    plugins = Path(get_package_share_directory("outdoor_nav2_field_plugins")) / "plugins.xml"
    assert route_smoother["plugin"] in plugins.read_text()
    controller_plugins = plugins.with_name("forward_controller.xml")
    assert controller["plugin"] in controller_plugins.read_text()
    planner = robot["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["plugin"] == "nav2_smac_planner::SmacPlannerLattice"
    assert planner["analytic_expansion_max_length"] == 120.0
    assert planner["analytic_expansion_start_only"] is True
    assert planner["allow_unknown"] is False
    assert planner["allow_reverse_expansion"] is False
    assert planner["smooth_path"] is False

    costmap = robot["local_costmap"]["local_costmap"]["ros__parameters"]
    assert controller["min_lookahead_dist"] <= controller["max_lookahead_dist"]
    # The local map must cover the forward RPP target and the padded body.
    assert min(costmap["width"], costmap["height"]) / 2 > controller["max_lookahead_dist"] + 0.5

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
    print("PASS: matching field entries and installed files; forward-only RPP, "
          "start-only validated analytic path and both diagnostic recording topics")


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        check(Path(directory))
