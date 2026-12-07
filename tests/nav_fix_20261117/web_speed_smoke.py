"""Verify final forward-controller speed updates through the web ROS client in isolation."""
import fcntl
import json
from math import cos, sin
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
from threading import Thread
from time import monotonic, sleep
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
import yaml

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
    assert os.environ["ROS_DOMAIN_ID"] == "193" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
    out = Path("runs/nav_fix_20261117/web_speed")
    out.mkdir(parents=True, exist_ok=True)
    domain_lock = (out / "domain193.lock").open("a")
    fcntl.flock(domain_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    (out / "grid.pgm").write_bytes(b"P5\n100 100\n255\n" + bytes([254])*10000)
    (out / "grid.yaml").write_text(yaml.safe_dump(dict(
        image="grid.pgm", resolution=.3, origin=[-10., -10., 0.], negate=0,
        occupied_thresh=.65, free_thresh=.25)))
    meta = out / "map_meta.yaml"
    meta.write_text(yaml.safe_dump(dict(frame="map", frame_id="map", nav_grid="grid.yaml")))
    launch_params, _, _ = write_field_profile(out.resolve())

    rclpy.init()
    node = rclpy.create_node("web_speed_fixture")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    agent = FieldAgent(SimpleNamespace(node=node))
    worker = Thread(target=executor.spin)
    worker.start()
    odom = node.create_publisher(Odometry, "/navigation/odom", 10)
    cloud = node.create_publisher(PointCloud2, "/navigation/planar_obstacles", 10)
    terrain = node.create_publisher(PointCloud2, "/navigation/planar_terrain", 10)
    broadcaster = TransformBroadcaster(node)
    commands = {topic: [] for topic in ("/cmd_vel_nav", "/cmd_vel_smoothed", "/grid_nav/cmd_vel")}
    pose = [0., 0., 0.]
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
        stamp = node.get_clock().now().to_msg()
        body = TransformStamped(header=Header(stamp=stamp, frame_id="nav_odom"), child_frame_id="nav_base")
        body.transform.translation.x, body.transform.translation.y = pose[:2]
        body.transform.rotation.z, body.transform.rotation.w = sin(pose[2]/2), cos(pose[2]/2)
        origin = TransformStamped(header=Header(stamp=stamp, frame_id="map"), child_frame_id="nav_odom")
        origin.transform.rotation.w = 1.
        sensor = TransformStamped(header=body.header, child_frame_id="nav_lidar")
        sensor.transform = body.transform
        broadcaster.sendTransform([origin, body, sensor])
        msg = Odometry(header=body.header, child_frame_id="nav_base")
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[:2]
        msg.pose.pose.orientation = body.transform.rotation
        msg.twist.twist = velocity
        odom.publish(msg)

    for topic in commands:
        node.create_subscription(Twist, topic, lambda msg, t=topic: receive(msg, t), 10)
    node.create_timer(.025, publish)
    node.create_timer(.1, lambda: terrain.publish(create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(), frame_id="nav_odom"), [])))
    node.create_timer(.1, lambda: cloud.publish(create_cloud_xyz32(
        Header(stamp=node.get_clock().now().to_msg(), frame_id="nav_odom"), [])))

    def get_limits():
        keys = ["FollowPath.vx_max", "FollowPath.vy_max", "FollowPath.wz_max"]
        reply = result(agent.speed_get.call_async(GetParameters.Request(names=keys)))
        return [value.double_value for value in reply.values]

    try:
        rejects(agent, .3, RuntimeError)
        rejects(agent, 1.01, ValueError)
        rejects(agent, float("nan"), ValueError)
        agent.set_session("synthetic", "map")
        rejects(agent, .3, RuntimeError)
        with (out / "stack.log").open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "dog_nav_bringup", "grid_nav.launch.py",
                 f"map_meta:={meta.resolve()}", "classify_obstacles:=false", f"robot_params_file:={launch_params['robot_params_file']}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        controller = ActionClient(node, FollowPath, "/follow_path")
        assert controller.wait_for_server(timeout_sec=40)
        wait_until(lambda: "controller_server" not in agent.inactive and
                   bool(node.get_publishers_info_by_topic("/grid_nav/cmd_vel")), 30)
        assert "lite3_base_bridge" not in node.get_node_names()
        assert get_limits() == [1., 0., .4]
        assert agent.set_speed(.3)["forward_m_s"] == .3
        assert get_limits() == [.3, 0., .4]
        wait_until(lambda: agent.snapshot()["speed"]["forward_m_s"] == .3, 6)

        path = RosPath(header=Header(frame_id="map", stamp=node.get_clock().now().to_msg()))
        for index in range(81):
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
        phase = None  # The service transaction can emit new-cap commands before it returns.
        assert agent.set_speed(.8)["forward_m_s"] == .8
        assert get_limits() == [.8, 0., .4]
        phase = "high"
        sleep(6)
        phase = None
        assert result(handle.cancel_goal_async()).goals_canceling
        assert result(handle.get_result_async()).status == 5
        cancelled_at = monotonic()
        wait_until(lambda: max(abs(velocity.linear.x), abs(velocity.linear.y), abs(velocity.angular.z)) < 1e-9, 2)
        cancel_to_zero_s = monotonic() - cancelled_at

        (out / "samples.json").write_text(json.dumps(commands))
        stages = {}
        for topic, rows in commands.items():
            limits = {}
            for window, cap in (("low", .3), ("high", .8)):
                sample = [row[2:] for row in rows if row[0] == window]
                assert len(sample) >= 40, (topic, window, len(sample))
                assert max(row[0] for row in sample) <= cap + .035, (topic, window, max(row[0] for row in sample))
                assert max(abs(row[1]) for row in sample) <= 1e-9
                assert max(abs(row[2]) for row in sample) <= .41
                limits[window] = median(row[0] for row in sample[len(sample)//2:])
            assert .19 <= limits["low"] <= .33, (topic, limits)
            assert limits["high"] >= .52, (topic, limits)
            assert limits["high"] > limits["low"] + .25, (topic, limits)
            stages[topic] = limits

        lifecycle = node.create_client(ChangeState, "/controller_server/change_state")
        assert result(lifecycle.call_async(ChangeState.Request(
            transition=Transition(id=Transition.TRANSITION_DEACTIVATE)))).success
        wait_until(lambda: "controller_server" in agent.inactive, 7)
        rejects(agent, .3, RuntimeError)
        report = dict(median_forward_m_s=stages, controller_bounds=get_limits(),
                      cancel_to_final_zero_s=cancel_to_zero_s, active_action_retuned=True, rejected_without_active_controller=True,
                      invalid_above_profile_rejected=True, synthetic_body_end_x_m=pose[0])
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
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
        rclpy.shutdown()
    assert process.returncode == 0


if __name__ == "__main__":
    main()
