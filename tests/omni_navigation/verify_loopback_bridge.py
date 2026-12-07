"""ROS/UDP integration using only a loopback fake Lite3; no hardware endpoints."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'runs/omni_navigation/loopback_bridge'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='92', ROS_LOCALHOST_ONLY='1', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    import rclpy
    from dog_nav_interfaces.msg import BaseState
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    from rcl_interfaces.srv import GetParameters

    params = yaml.safe_load((ROOT / 'runs/omni_navigation/generated/base_field.yaml').read_text())
    p = params['lite3_base_bridge']['ros__parameters']
    p.update(robot_ip='127.0.0.1', command_port=43993, state_listen_ip='127.0.0.1',
             state_listen_port=43997, publish_odom_tf=False, cmd_vel_topic='/omni_udp_test/cmd_vel',
             odom_topic='/omni_udp_test/odom', state_topic='/omni_udp_test/state',
             battery_topic='/omni_udp_test/battery')
    assert p['max_vy'] == 0.5 and p['lateral_sign'] == 1
    config = OUT / 'loopback.yaml'
    params = {'/omni_udp_test/lite3_base_bridge': {'ros__parameters': p}}
    config.write_text(yaml.safe_dump(params))
    commands = [
        ['ros2', 'run', 'dog_nav_base', 'fake_lite3', '--listen-ip', '127.0.0.1',
         '--listen-port', '43993', '--state-to', '127.0.0.1:43997'],
        ['ros2', 'run', 'dog_nav_base', 'lite3_base_bridge', '--ros-args', '--params-file', str(config),
         '-r', '__ns:=/omni_udp_test',
         '-p', 'robot_ip:=127.0.0.1', '-p', 'command_port:=43993',
         '-p', 'state_listen_ip:=127.0.0.1', '-p', 'state_listen_port:=43997'],
    ]
    assert '192.' not in json.dumps(commands) + config.read_text()
    assert p['robot_ip'] == p['state_listen_ip'] == '127.0.0.1'
    evidence = dict(argv=commands, domain=92, localhost_only=True, effective_parameters=p, phases={})
    processes, logs = [], []
    node = None
    try:
        for name, argv in zip(('fake', 'bridge'), commands):
            log = (OUT / (name + '.log')).open('w')
            logs.append(log)
            processes.append(subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        rclpy.init()
        node = Node('loopback_bridge_verifier')
        states, odoms = [], []
        node.create_subscription(BaseState, p['state_topic'], states.append, 20)
        node.create_subscription(Odometry, p['odom_topic'], odoms.append, 20)
        pub = node.create_publisher(Twist, p['cmd_vel_topic'], 10)
        arm = node.create_client(Trigger, '/omni_udp_test/lite3_base_bridge/arm')
        disarm = node.create_client(Trigger, '/omni_udp_test/lite3_base_bridge/disarm')

        def wait_until(check, timeout=6.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                assert all(q.poll() is None for q in processes), 'owned subprocess exited'
                rclpy.spin_once(node, timeout_sec=0.02)
                if check():
                    return
            raise AssertionError('condition timed out')

        def trigger(client):
            assert client.wait_for_service(timeout_sec=5.0)
            future = client.call_async(Trigger.Request())
            wait_until(future.done)
            assert future.result().success

        def drive(vy, duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                msg = Twist()
                msg.linear.y = vy
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.04)
                time.sleep(0.01)

        def snapshot():
            s, o = states[-1], odoms[-1]
            return dict(connected=s.connected, in_control=s.in_control, armed=s.armed,
                        cmd_vy=s.cmd_vy, vy=s.vy, x=o.pose.pose.position.x, y=o.pose.pose.position.y,
                        odom_vy=o.twist.twist.linear.y, fault=s.fault)

        actual = node.create_client(GetParameters, '/omni_udp_test/lite3_base_bridge/get_parameters')
        assert actual.wait_for_service(timeout_sec=5.0)
        req = GetParameters.Request()
        req.names = ['robot_ip', 'command_port', 'state_listen_ip', 'state_listen_port', 'publish_odom_tf']
        future = actual.call_async(req)
        wait_until(future.done)
        got = future.result().values
        assert [got[0].string_value, got[1].integer_value, got[2].string_value, got[3].integer_value, got[4].bool_value] == ['127.0.0.1', 43993, '127.0.0.1', 43997, False]
        evidence['runtime_endpoint_parameters_verified_before_arm'] = True
        wait_until(lambda: bool(states and odoms and states[-1].connected and states[-1].ready))
        assert not states[-1].armed
        trigger(arm)
        y0 = odoms[-1].pose.pose.position.y
        drive(0.2, 0.65)
        wait_until(lambda: states[-1].in_control and abs(states[-1].cmd_vy - .2) < 1e-6 and states[-1].vy > .19)
        left = snapshot()
        assert left['y'] > y0 + .06 and left['odom_vy'] > .19
        evidence['phases']['left'] = left
        y1 = left['y']
        drive(-0.2, 0.65)
        wait_until(lambda: states[-1].cmd_vy < -.19 and states[-1].vy < -.19)
        right = snapshot()
        assert right['y'] < y1 - .06 and right['odom_vy'] < -.19
        evidence['phases']['right'] = right
        wait_until(lambda: states[-1].in_control and states[-1].cmd_vy == 0.0 and abs(states[-1].vy) < 1e-6)
        evidence['phases']['command_timeout'] = snapshot()
        assert states[-1].connected and not states[-1].fault
        drive(0.2, .35)
        wait_until(lambda: states[-1].cmd_vy > .19 and states[-1].vy > .19)
        trigger(disarm)
        wait_until(lambda: not states[-1].armed and states[-1].cmd_vy == 0.0 and abs(states[-1].vy) < 1e-6)
        evidence['phases']['disarm'] = snapshot()
        assert states[-1].connected and not states[-1].fault
        evidence['passed'] = True
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        for q in reversed(processes):
            if q.poll() is None:
                os.killpg(q.pid, signal.SIGINT)
        for q in processes:
            try:
                q.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(q.pid, signal.SIGTERM)
                q.wait(timeout=5)
        evidence['owned_processes_stopped'] = all(q.poll() is not None for q in processes)
        evidence['exit_codes'] = [q.returncode for q in processes]
        for log in logs:
            log.close()
        (OUT / 'evidence.json').write_text(json.dumps(evidence, indent=2) + '\n')
    print(json.dumps(evidence, indent=2))


if __name__ == '__main__':
    main()
