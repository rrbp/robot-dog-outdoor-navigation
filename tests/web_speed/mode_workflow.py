"""Exercise the web mode/speed client with native Nav2 and a loopback-only Lite3 bridge."""
import json
from math import hypot, isclose
import os
from pathlib import Path
import signal
import socket
import subprocess
from threading import Event, Thread
from time import monotonic, sleep
from types import SimpleNamespace

from dog_nav_base import lite3_protocol as protocol
from dog_nav_base.lite3_base_bridge import Lite3BaseBridge
from dog_nav_interfaces.srv import CancelNavigation, GetRobotState
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import yaml

from field_agent import FieldAgent
from native_speed import result, wait_until
from outdoor_navigation.field_profile import write_field_profile

OUT = Path("runs/web_speed/mode_workflow")


def rejects(call, error):
    try:
        call()
    except error:
        return
    raise AssertionError("Expected rejection")


def main():
    assert os.environ["ROS_DOMAIN_ID"] == "92" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "grid.pgm").write_bytes(b"P5\n100 100\n255\n" + bytes([254]) * 10000)
    (OUT / "grid.yaml").write_text(yaml.safe_dump(dict(
        image="grid.pgm", resolution=.3, origin=[-10., -10., 0.],
        negate=0, occupied_thresh=.65, free_thresh=.25,
    )))
    meta = OUT / "map_meta.yaml"
    meta.write_text(yaml.safe_dump(dict(frame="map", frame_id="map", nav_grid="grid.yaml")))
    params, _, _ = write_field_profile(OUT.resolve())

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", 0))
    udp.settimeout(.02)
    command_port = udp.getsockname()[1]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
        reserved.bind(("127.0.0.1", 0))
        state_port = reserved.getsockname()[1]

    rclpy.init(args=["--ros-args",
                     "-p", "robot_ip:=127.0.0.1",
                     "-p", f"command_port:={command_port}",
                     "-p", "state_listen_ip:=127.0.0.1",
                     "-p", f"state_listen_port:={state_port}",
                     "-p", "publish_odom_tf:=false",
                     "-p", "cmd_vel_topic:=/grid_nav/cmd_vel",
                     "-p", "odom_topic:=/odom",
                     "-p", "max_vx:=1.0",
                     "-p", "fast_firmware:='2.0.158'",
                     "-p", "fast_settle_s:=0.12"])
    bridge = Lite3BaseBridge()
    node = rclpy.create_node("web_mode_fixture", use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(node)
    agent = FieldAgent(SimpleNamespace(node=node, snapshot=lambda: {"current_pose": True}))
    smoother = node.create_client(GetParameters, "/velocity_smoother/get_parameters")
    base = node.create_client(GetParameters, "/lite3_base_bridge/get_parameters")
    user_text = []
    active = {"task": ""}
    node.create_subscription(String, "/agent/user_text", lambda msg: user_text.append(msg.data), 10)

    def robot(_, response):
        response.active_task_id = active["task"]
        response.has_pose = True
        response.localization_state = "OK"
        return response

    node.create_service(GetRobotState, "/nav_executive/get_robot_state", robot)
    node.create_service(CancelNavigation, "/nav_executive/cancel_navigation", lambda _, reply: reply)
    tf = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child in (("map", "odom"), ("odom", "base_link")):
        transform = TransformStamped(child_frame_id=child)
        transform.header.frame_id = parent
        transform.transform.rotation.w = 1.
        transforms.append(transform)
    tf.sendTransform(transforms)

    running = Event()
    running.set()
    confirm = Event()
    commands = []

    def fake_motion():
        state = protocol.Lite3State(basic_state=6)
        requested = False
        while running.is_set():
            udp.sendto(protocol.encode_state(state), ("127.0.0.1", state_port))
            until = monotonic() + .02
            while monotonic() < until:
                try:
                    packet, source = udp.recvfrom(256)
                except TimeoutError:
                    break
                assert source[0] == "127.0.0.1"
                code, value = protocol.decode_command(packet)
                commands.append((code, value))
                if code == protocol.RL_ENTER:
                    state = protocol.Lite3State(basic_state=16, motion_state=14)
                if code == protocol.RL_SPEED:
                    requested = True
                if code == protocol.RL_EXIT:
                    state = protocol.Lite3State(basic_state=6, policy_state=9)
                    requested = False
            if requested and confirm.is_set():
                state.policy_state = 9

    def mode():
        return agent.snapshot()["control_mode"].get("phase")

    def limits():
        keys = ["FollowPath.vx_max", "FollowPath.vy_max", "FollowPath.wz_max"]
        controller_reply = result(agent.speed_get.call_async(GetParameters.Request(names=keys)))
        smoother_reply = result(smoother.call_async(GetParameters.Request(names=["max_velocity"])))
        base_reply = result(base.call_async(GetParameters.Request(names=["max_vx"])))
        return [value.double_value for value in controller_reply.values], list(
            smoother_reply.values[0].double_array_value
        ), base_reply.values[0].double_value

    def prune_distance():
        reply = result(agent.speed_get.call_async(GetParameters.Request(names=["FollowPath.prune_distance"])))
        return reply.values[0].double_value

    fake = Thread(target=fake_motion)
    ros = Thread(target=executor.spin)
    fake.start()
    ros.start()
    process = None
    try:
        rejects(lambda: agent.set_high_speed_mode(True), RuntimeError)
        with (OUT / "stack.log").open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "dog_nav_bringup", "grid_nav.launch.py",
                 f"map_meta:={meta.resolve()}", f"robot_params_file:={params['robot_params_file']}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        agent.set_session("synthetic", "map")
        try:
            wait_until(lambda: agent.snapshot()["ready"] and mode() == "normal", 14)
        except AssertionError as error:
            raise AssertionError((agent.snapshot(), agent.inactive, agent.robot, agent.base,
                                  node.get_node_names())) from error
        assert limits() == ([1., .5, .4], [1., .5, .4], 1.)
        rejects(lambda: agent.set_speed(1.3), ValueError)
        assert agent.arm()["success"]
        wait_until(lambda: agent.snapshot()["armed"], 4)
        active["task"] = "synthetic-active-task"
        wait_until(lambda: agent.robot and agent.robot.active_task_id, 4)
        rejects(lambda: agent.set_high_speed_mode(True), RuntimeError)
        assert agent.snapshot()["armed"] and agent.authorized
        active["task"] = ""
        wait_until(lambda: agent.robot and not agent.robot.active_task_id, 4)
        with agent.lock:
            agent.pending = ("fixture-only pending", 0)
        rejects(lambda: agent.set_high_speed_mode(True), RuntimeError)
        assert agent.snapshot()["armed"] and agent.authorized
        with agent.lock:
            agent.pending = None
        assert not any(c == protocol.RL_ENTER for c, _ in commands)
        assert agent.set_high_speed_mode(True)["success"]
        wait_until(lambda: mode() == "selecting", 4)
        assert not agent.snapshot()["armed"] and not agent.authorized
        rejects(lambda: agent.set_speed(1.3), (ValueError, RuntimeError))
        rejects(lambda: agent.set_high_speed_mode(True), RuntimeError)
        rejects(lambda: agent.set_high_speed_mode(False), RuntimeError)
        assert mode() == "selecting"
        assert not any(c == protocol.RL_EXIT for c, _ in commands)
        confirm.set()
        wait_until(lambda: mode() == "fast" and agent.snapshot()["ready"], 6)
        assert not agent.snapshot()["armed"] and not agent.authorized
        assert agent.arm()["success"]
        wait_until(lambda: agent.snapshot()["armed"], 4)
        assert agent.set_speed(1.3)["forward_m_s"] == 1.3
        fast = limits()
        assert fast == ([1.3, .5, .4], [1.3, .5, .4], 1.6), fast
        fast_prune = prune_distance()
        assert isclose(fast_prune, 56 * .05 * hypot(1.3, .5)), fast_prune

        # Remove only this test subscriber to reproduce a stale last fast-status sample.
        subscription, = [sub for sub in node.subscriptions if sub.topic_name == "/dog/control_mode"]
        node.destroy_subscription(subscription)
        wait_until(lambda: not agent.snapshot()["control_mode"], 3)
        rejects(lambda: agent.set_speed(1.3), (ValueError, RuntimeError))
        rejects(lambda: agent.set_high_speed_mode(True), RuntimeError)
        rejects(lambda: agent.set_high_speed_mode(False), RuntimeError)
        assert agent.snapshot()["armed"] and agent.authorized
        node.create_subscription(String, "/dog/control_mode", agent._control_mode, 10)
        wait_until(lambda: mode() == "fast", 3)

        assert agent.set_high_speed_mode(False)["success"]
        wait_until(lambda: mode() == "normal", 6)
        normal = limits()
        assert normal[:2] == ([1., .5, .4], [1., .5, .4]), normal
        normal_effective = agent.snapshot()["control_mode"]["forward_limit_m_s"]
        assert normal_effective == 1.
        normal_prune = prune_distance()
        assert isclose(normal_prune, 56 * .05 * hypot(1., .5)), normal_prune
        rejects(lambda: agent.set_speed(1.3), ValueError)
        assert not agent.snapshot()["armed"] and not agent.authorized
        assert not user_text
        assert all(value == 0 for code, value in commands if code in (protocol.VX, protocol.VY, protocol.WZ))
        assert {protocol.RL_ENTER, protocol.RL_SPEED, protocol.RL_EXIT} <= {code for code, _ in commands}
        report = dict(domain=92, loopback=True, fast_limits=fast, normal_limits=normal,
                      normal_effective_base_limit=normal_effective,
                      fast_prune_m=fast_prune, normal_prune_m=normal_prune,
                      rejected_mode_requests_during_transition=True,
                      rejected_active_and_pending_before_disarm=True, rejected_stale_mode=True,
                      separate_arm=True, nonzero_motion_commands=0, user_text_count=len(user_text))
        (OUT / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        running.clear()
        fake.join(timeout=3)
        executor.shutdown()
        ros.join(timeout=3)
        bridge.shutdown()
        bridge.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
        udp.close()
    assert process.returncode == 0


if __name__ == "__main__":
    main()

