"""Exercise 1.6 m/s FieldAgent updates during an isolated native straight FollowPath goal."""
import json
from math import cos, degrees, hypot, sin
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
from threading import Thread
from time import monotonic, sleep
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster
import yaml

from dog_nav_base import lite3_protocol as protocol
from dog_nav_base.bridge_core import BridgeCore
from dog_nav_base.lite3_base_bridge import PARAMS
from field_agent import FieldAgent
from outdoor_navigation.field_profile import write_field_profile


def wait_until(condition, timeout):
    deadline = monotonic() + timeout
    while not condition():
        assert monotonic() < deadline, "Timed out waiting for fixture readiness"
        sleep(.03)


def result(future, timeout=10):
    wait_until(future.done, timeout)
    return future.result()


def rejects(agent, value, error_type):
    try:
        agent.set_speed(value)
    except error_type:
        return
    raise AssertionError(f"Unexpected success for {value!r}")


def main():
    assert os.environ["ROS_DOMAIN_ID"] == "91" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
    std_override = os.environ.get("TEST_FORWARD_STD")
    critic_override = os.environ.get("TEST_DYNAMIC_CONSTRAINT_CRITIC")
    fast_std = float(std_override) if std_override is not None else None
    label = "canonical"
    if std_override is not None or critic_override is not None:
        label = f"vx_std_{fast_std:g}" if fast_std is not None else "default_std"
        label += {"1": "_dynamic_critic", "0": "_stock_critic", None: ""}[critic_override]
    out = Path("runs/high_speed_navigation") / label
    out.mkdir(parents=True, exist_ok=True)
    (out / "grid.pgm").write_bytes(b"P5\n180 100\n255\n" + bytes([254])*18000)
    (out / "grid.yaml").write_text(yaml.safe_dump(dict(
        image="grid.pgm", resolution=.3, origin=[-10., -10., 0.], negate=0,
        occupied_thresh=.65, free_thresh=.25)))
    meta = out / "map_meta.yaml"
    meta.write_text(yaml.safe_dump(dict(frame="map", frame_id="map", nav_grid="grid.yaml")))
    launch_params, _, sources = write_field_profile(out.resolve())
    config = Path(launch_params["robot_params_file"])
    overlay = yaml.safe_load(config.read_text())
    defaults = yaml.safe_load(sources[2].read_text())
    native = defaults["controller_server"]["ros__parameters"]["FollowPath"]
    mppi = overlay["controller_server"]["ros__parameters"]["FollowPath"]
    if critic_override is not None:
        mppi["critics"] = native["critics"]
        if critic_override == "1":
            mppi["critics"] = ["DynamicOmniConstraintCritic" if name == "ConstraintCritic" else name
                               for name in native["critics"]]
            mppi["DynamicOmniConstraintCritic"] = native["ConstraintCritic"]
        config.write_text(yaml.safe_dump(overlay, sort_keys=False))
    dynamic_critic = "DynamicOmniConstraintCritic" in mppi.get("critics", native["critics"])

    rclpy.init()
    node = rclpy.create_node("high_speed_fixture")
    stub_bridge = rclpy.create_node("lite3_base_bridge")
    stub_bridge.declare_parameter("max_vx", 1.)
    ceiling_model = BridgeCore(dict(PARAMS, max_vx=1., max_vy_measured=.5))
    ceiling_model.phase = "fast"
    mode_pub = stub_bridge.create_publisher(String, "/dog/control_mode", 10)
    mode_feedback = {"phase": "fast", "max_forward_m_s": 1.6, "firmware": "2.0.158"}
    stub_bridge.create_timer(.1, lambda: mode_pub.publish(String(data=json.dumps(mode_feedback))))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(stub_bridge)
    agent = FieldAgent(SimpleNamespace(node=node))
    if fast_std is not None:
        update_parameters = agent._parameters

        def apply_fixture_parameters(client, values, epoch):
            if "FollowPath.vx_max" in values:
                vx_std = fast_std if values["FollowPath.vx_max"] > 1. else .2
                values = {**values, "FollowPath.vx_std": vx_std}
            update_parameters(client, values, epoch)

        agent._parameters = apply_fixture_parameters
    worker = Thread(target=executor.spin)
    worker.start()
    odom = node.create_publisher(Odometry, "/odom", 10)
    cloud = node.create_publisher(PointCloud2, "/navigation/obstacles", 10)
    broadcaster = TransformBroadcaster(node)
    commands = {topic: [] for topic in ("/cmd_vel_nav", "/cmd_vel_smoothed", "/grid_nav/cmd_vel")}
    pose = [0., 0., 0.]
    body_samples = []
    velocity = Twist()
    last = monotonic()
    phase = None
    process = None

    def receive(msg, topic):
        nonlocal velocity
        if topic == "/grid_nav/cmd_vel":
            velocity = msg
        if phase:
            commands[topic].append((phase, monotonic(), msg.linear.x, msg.linear.y, msg.angular.z))

    def publish():
        nonlocal last
        now = monotonic()
        dt, last = min(now - last, .1), now
        vx, vy, wz = velocity.linear.x, velocity.linear.y, velocity.angular.z
        yaw = pose[2]
        pose[0] += (vx*cos(yaw) - vy*sin(yaw))*dt
        pose[1] += (vx*sin(yaw) + vy*cos(yaw))*dt
        pose[2] += wz*dt
        if phase:
            ceiling_model.p["max_vx"] = stub_bridge.get_parameter("max_vx").value
            ceiling_model.on_state(protocol.Lite3State(
                basic_state=16, motion_state=14, policy_state=9,
                body_velocity=(vx, vy, 0.), angular_velocity=(0., 0., wz)), now)
            body_samples.append([phase, now, *pose, vx, vy, wz, ceiling_model.overspeed()])
        stamp = node.get_clock().now().to_msg()
        body = TransformStamped(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
        body.transform.translation.x, body.transform.translation.y = pose[:2]
        body.transform.rotation.z, body.transform.rotation.w = sin(pose[2]/2), cos(pose[2]/2)
        origin = TransformStamped(header=Header(stamp=stamp, frame_id="map"), child_frame_id="odom")
        origin.transform.rotation.w = 1.
        broadcaster.sendTransform([origin, body])
        msg = Odometry(header=body.header, child_frame_id="base_link")
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[:2]
        msg.pose.pose.orientation = body.transform.rotation
        msg.twist.twist = velocity
        odom.publish(msg)

    for topic in commands:
        node.create_subscription(Twist, topic, lambda msg, t=topic: receive(msg, t), 10)
    node.create_timer(.025, publish)
    node.create_timer(.1, lambda: cloud.publish(create_cloud_xyz32(
        Header(stamp=node.get_clock().now().to_msg(), frame_id="odom"), [])))

    def get_limits():
        keys = ["FollowPath.vx_max", "FollowPath.vy_max", "FollowPath.wz_max"]
        reply = result(agent.speed_get.call_async(GetParameters.Request(names=keys)))
        return [value.double_value for value in reply.values]

    try:
        rejects(agent, .3, RuntimeError)
        rejects(agent, float("nan"), ValueError)
        agent.set_session("synthetic", "map")
        rejects(agent, .3, RuntimeError)
        with (out / "stack.log").open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "dog_nav_bringup", "grid_nav.launch.py",
                 f"map_meta:={meta.resolve()}", f"robot_params_file:={launch_params['robot_params_file']}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        controller = ActionClient(node, FollowPath, "/follow_path")
        assert controller.wait_for_server(timeout_sec=40)
        wait_until(lambda: "controller_server" not in agent.inactive and
                   bool(node.get_publishers_info_by_topic("/grid_nav/cmd_vel")), 30)
        assert [name for name in node.get_node_names() if name == "lite3_base_bridge"] == ["lite3_base_bridge"]
        wait_until(lambda: agent.control_mode.get("phase") == "fast", 5)
        assert get_limits() == [1., .5, .4]
        assert agent.set_speed(.3)["forward_m_s"] == .3
        assert get_limits() == [.3, .5, .4]
        wait_until(lambda: agent.snapshot()["speed"]["forward_m_s"] == .3, 6)

        path = RosPath(header=Header(frame_id="map", stamp=node.get_clock().now().to_msg()))
        for index in range(241):
            waypoint = PoseStamped(header=path.header)
            waypoint.pose.position.x = index*.15
            waypoint.pose.orientation.w = 1.
            path.poses.append(waypoint)
        goal = FollowPath.Goal(path=path, controller_id="FollowPath",
                               goal_checker_id="general_goal_checker", progress_checker_id="progress_checker")
        handle = result(controller.send_goal_async(goal))
        assert handle.accepted
        phase = "low"
        sleep(5)
        phase = "accelerate_cruise"
        high_start = monotonic()
        assert agent.set_speed(1.6)["forward_m_s"] == 1.6
        assert get_limits() == [1.6, .5, .4]
        config_reply = result(agent.speed_get.call_async(GetParameters.Request(names=[
            "FollowPath.prune_distance", "FollowPath.time_steps", "FollowPath.model_dt", "FollowPath.vx_std"])))
        prune, steps, dt, std = config_reply.values
        assert abs(prune.double_value - steps.integer_value*dt.double_value*hypot(1.6,.5)) < 1e-5
        if fast_std is not None:
            assert abs(std.double_value - fast_std) < 1e-6
        assert stub_bridge.get_parameter("max_vx").value == 1.6
        wait_until(lambda: pose[0] >= 19. or monotonic() >= high_start + 23., 24.)
        phase = "decelerate"
        decrease_start = monotonic()
        decrease_x = pose[0]
        assert agent.set_speed(.3)["forward_m_s"] == .3
        assert get_limits() == [.3, .5, .4]
        assert stub_bridge.get_parameter("max_vx").value == 1.6
        sleep(6)
        phase = "finish"
        assert agent.set_speed(1.6)["forward_m_s"] == 1.6
        outcome = result(handle.get_result_async(), 55)
        sleep(1.)
        wait_until(lambda: not any((velocity.linear.x, velocity.linear.y, velocity.angular.z)), 3.)
        phase = None

        stages = {}
        for topic, rows in commands.items():
            windows = {name: [row for row in rows if row[0] == name]
                       for name in ("low", "accelerate_cruise", "decelerate", "finish")}
            assert all(len(values) >= 40 for values in windows.values())
            low, high, braking, finish = windows.values()
            cruise = [row for row in high if row[1] > high[-1][1] - 5.]
            slowed = [row for row in braking if row[1] > braking[-1][1] - 3.]
            slow_reached = next((row[1] - decrease_start for row in braking if row[2] <= .33), None)
            speed90_reached = next((row[1] - high_start for row in high if row[2] >= 1.44), None)
            stages[topic] = {
                "initial_forward_m_s": median(row[2] for row in low[-40:]),
                "cruise_forward_m_s": median(row[2] for row in cruise),
                "peak_forward_m_s": max(row[2] for row in high),
                "time_to_90pct_requested_s": speed90_reached,
                "after_decrease_forward_m_s": median(row[2] for row in slowed),
                "time_to_new_limit_s": slow_reached,
                "lateral_peak_m_s": max(abs(row[3]) for row in rows),
                "yaw_rate_peak_rad_s": max(abs(row[4]) for row in rows),
                "final_twist": list(finish[-1][2:]),
            }
        report = dict(
            action_status=outcome.status, action_error=outcome.result.error_msg,
            requested_high_forward_m_s=1.6, hard_bridge_cap_after_lowering=stub_bridge.get_parameter("max_vx").value,
            decrease_start_x_m=decrease_x, final_body_pose=pose,
            body_cross_track_peak_m=max(abs(row[3]) for row in body_samples),
            body_abs_yaw_peak_deg=max(abs(degrees(row[4])) for row in body_samples),
            simulated_overspeed_events=sum(row[-1] for row in body_samples),
            prediction_s=steps.integer_value*dt.double_value,
            actual_fast_prune_m=prune.double_value,
            forward_sampling_std=std.double_value, dynamic_constraint_critic=dynamic_critic,
            stages=stages,
        )
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        (out / "trace.json").write_text(json.dumps(dict(stages=commands, body=body_samples)))
        print(json.dumps(report, indent=2))
        assert outcome.status == 4
        assert not report["simulated_overspeed_events"]
        for stats in stages.values():
            assert stats["cruise_forward_m_s"] > stats["initial_forward_m_s"] + .2
            if dynamic_critic and std.double_value >= .30:
                assert stats["cruise_forward_m_s"] >= 1.3
            assert .19 <= stats["after_decrease_forward_m_s"] <= .33
            assert stats["lateral_peak_m_s"] <= .51
            assert stats["yaw_rate_peak_rad_s"] <= .41
            assert stats["final_twist"] == [0., 0., 0.]
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        executor.shutdown()
        worker.join(timeout=5)
        node.destroy_node()
        stub_bridge.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0


if __name__ == "__main__":
    main()
