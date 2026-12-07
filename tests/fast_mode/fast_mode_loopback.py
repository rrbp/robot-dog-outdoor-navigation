"""Exercise the real bridge, ROS services and UDP on loopback only."""
import json
import os
import socket
from threading import Thread
from time import monotonic, sleep

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from dog_nav_base import lite3_protocol as p
from dog_nav_base.lite3_base_bridge import Lite3BaseBridge


def wait_until(predicate, timeout=8):
    deadline = monotonic() + timeout
    while not predicate():
        assert monotonic() < deadline, "Timeout waiting for loopback fixture"
        sleep(.02)


def main():
    assert os.environ["ROS_DOMAIN_ID"] == "93" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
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
                     "-p", "max_vx:=1.0",
                     "-p", "fast_firmware:='2.0.158'",
                     "-p", "fast_settle_s:=0.12"])
    bridge = Lite3BaseBridge()
    probe = rclpy.create_node("fast_mode_fixture", use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(probe)
    publisher = probe.create_publisher(Twist, "/cmd_vel", 10)
    status = {}
    commands = []
    running = True
    allow_fast_confirmation = False

    def update_status(msg):
        status.update(json.loads(msg.data))

    probe.create_subscription(String, "/dog/control_mode", update_status, 10)
    mode = probe.create_client(SetBool, "/lite3_base_bridge/set_high_speed_mode")
    arm = probe.create_client(Trigger, "/lite3_base_bridge/arm")
    disarm = probe.create_client(Trigger, "/lite3_base_bridge/disarm")
    change = probe.create_client(SetParametersAtomically, "/lite3_base_bridge/set_parameters_atomically")

    def fake_motion():
        state = p.Lite3State(basic_state=6)
        requested = False
        while running:
            udp.sendto(p.encode_state(state), ("127.0.0.1", state_port))
            until = monotonic() + .02
            while monotonic() < until:
                try:
                    packet, source = udp.recvfrom(256)
                except TimeoutError:
                    break
                assert source[0] == "127.0.0.1"
                code, value = p.decode_command(packet)
                commands.append((code, value))
                if code == p.RL_ENTER:
                    state = p.Lite3State(basic_state=16, motion_state=14)
                if code == p.RL_SPEED:
                    requested = True
                if code == p.RL_EXIT:
                    state = p.Lite3State(basic_state=6, policy_state=9)
                    requested = False
            if requested and allow_fast_confirmation:
                state.policy_state = 9

    def request(client, payload):
        assert client.wait_for_service(timeout_sec=3.)
        future = client.call_async(payload)
        wait_until(future.done)
        return future.result()

    def set_limit(value):
        param = Parameter("max_vx", value=value).to_parameter_msg()
        return request(change, SetParametersAtomically.Request(parameters=[param])).result.successful

    fake = Thread(target=fake_motion)
    ros = Thread(target=executor.spin)
    fake.start()
    ros.start()
    try:
        wait_until(lambda: status.get("basic_state") == 6)
        sleep(.16)
        assert not set_limit(1.3)
        assert request(mode, SetBool.Request(data=True)).success
        wait_until(lambda: status.get("phase") == "selecting")
        assert not request(arm, Trigger.Request()).success
        assert not set_limit(1.3)
        twist = Twist()
        twist.linear.x = 1.3
        publisher.publish(twist)
        sleep(.12)
        assert all(v == 0 for c, v in commands if c in (p.VX, p.VY, p.WZ))

        allow_fast_confirmation = True
        wait_until(lambda: status.get("phase") == "fast")
        assert status["max_forward_m_s"] == 1.6 and status["policy_state"] == 9
        assert set_limit(1.6)
        assert not set_limit(1.61)
        assert request(arm, Trigger.Request()).success
        for _ in range(4):
            publisher.publish(twist)
            sleep(.04)
        wait_until(lambda: (p.VX, 1.3) in commands)
        assert request(disarm, Trigger.Request()).success
        wait_until(lambda: commands[-1][0] == p.MANUAL)
        assert not any(c == p.RL_EXIT for c, _ in commands)
        assert request(mode, SetBool.Request(data=False)).success
        wait_until(lambda: status.get("phase") == "normal")
        assert status["forward_limit_m_s"] == 1.0 and status["basic_state"] == 6
        assert not set_limit(1.1)
        last_motion = max(i for i, (c, v) in enumerate(commands) if c in (p.VX, p.VY, p.WZ) and v)
        assert all(v == 0 for c, v in commands[last_motion + 1:] if c in (p.VX, p.VY, p.WZ))
        print(json.dumps(dict(
            loopback=True, test_forward_m_s=1.3, rejected_above_ceiling=True,
            zero_during_transition=True, separate_arm=True, verified_policy=9,
            restored_basic_state=6, normal_forward_cap=status["forward_limit_m_s"],
            udp_packets=len(commands)), indent=2))
    finally:
        running = False
        fake.join(3)
        executor.shutdown()
        ros.join(3)
        bridge.shutdown()
        bridge.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
        udp.close()


if __name__ == "__main__":
    main()
