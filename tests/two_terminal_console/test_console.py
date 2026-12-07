"""Isolated fake ROS + real PTY test. No bridge, UDP, sensors, model or Nav2."""
import json
import os
import pathlib
import sys
import threading
import time

assert os.environ.get('ROS_DOMAIN_ID') == '89'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import pexpect
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger
from dog_nav_interfaces.srv import GetRobotState, CancelNavigation
from dog_nav_interfaces.msg import BaseState
from lifecycle_msgs.srv import GetState

ROOT = pathlib.Path('/home/zhaolab/outdoor_navigation')
sys.path.insert(0, str(ROOT/'application/scripts'))
from field_chat import LIFECYCLE

def main():
    output = ROOT/'runs/two_terminal_console'
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('isolated_fake_console_backend')
    counts = {'arm': 0, 'disarm': 0, 'cancel': 0, 'chat': []}
    reply = node.create_publisher(String, '/agent/reply', 10)
    base = node.create_publisher(BaseState, '/dog/base_state', 10)
    def chat(msg):
        counts['chat'].append(msg.data)
        reply.publish(String(data='测试回复：'+msg.data))
    node.create_subscription(String, '/agent/user_text', chat, 10)
    def trigger(key):
        def callback(req, res):
            counts[key] += 1
            res.success = True
            res.message = 'fake ' + key
            return res
        return callback
    node.create_service(Trigger, '/lite3_base_bridge/arm', trigger('arm'))
    node.create_service(Trigger, '/lite3_base_bridge/disarm', trigger('disarm'))
    def cancel(req, res):
        counts['cancel'] += 1
        res.canceled = True
        res.final_state = 'CANCELED'
        return res
    node.create_service(CancelNavigation, '/nav_executive/cancel_navigation', cancel)
    def robot(req, res):
        res.active_task_id = 'fake_task_89'
        res.map_version = 'fake_map_89'
        res.localization_state = 'OK'
        return res
    node.create_service(GetRobotState, '/nav_executive/get_robot_state', robot)
    def lifecycle(req, res):
        res.current_state.id = 3
        res.current_state.label = 'active'
        return res
    for name in (*LIFECYCLE, 'map_server'):
        node.create_service(GetState, '/'+name+'/get_state', lifecycle)
    def tick():
        msg = BaseState()
        msg.connected = True
        msg.ready = True
        base.publish(msg)
    node.create_timer(.1, tick)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    log = (output/'pty_screen.log').open('w')
    child = None
    try:
        child = pexpect.spawn(str(ROOT/'.venv_cli/bin/python'),
                              [str(ROOT/'application/scripts/field_chat.py')],
                              encoding='utf-8', timeout=20, dimensions=(35, 120))
        child.logfile = log
        child.expect('你 ›')
        time.sleep(2)
        child.sendline('带我去中部石柱并授权')
        child.expect('测试回复：带我去中部石柱并授权')
        assert counts['arm'] == 0, counts
        # Hold partially typed input while an unsolicited asynchronous reply arrives.
        child.send('输入保留')
        reply.publish(String(data='异步消息不覆盖输入'))
        child.expect('异步消息不覆盖输入')
        child.sendline('完成')
        child.expect('测试回复：输入保留完成')
        child.sendline('/status')
        child.expect('模型HTTP')
        child.expect('fake_task_89')
        child.expect('Nav2：7/7 active')
        child.expect('collision_monitor')
        assert counts['arm'] == 0, counts
        child.sendline('/places')
        child.expect('曹东楼入口')
        child.sendline('/arm')
        child.expect('fake arm')
        assert counts['arm'] == 1, counts
        child.sendline('/stop')
        child.expect('停止结果：')
        time.sleep(.3)
        assert counts['disarm'] == counts['cancel'] == 1, counts
        child.sendline('/quit')
        child.expect(pexpect.EOF)
        assert counts['disarm'] == counts['cancel'] == 2, counts
        assert counts['chat'] == ['带我去中部石柱并授权', '输入保留完成'], counts
        # A second PTY checks Ctrl-C follows the same direct stop path.
        child = pexpect.spawn(str(ROOT/'.venv_cli/bin/python'),
                              [str(ROOT/'application/scripts/field_chat.py')],
                              encoding='utf-8', timeout=15)
        child.logfile = log
        child.expect('你 ›')
        time.sleep(1)
        child.sendcontrol('c')
        child.expect(pexpect.EOF)
        assert counts['disarm'] == counts['cancel'] == 3, counts
        child.close()
        assert child.exitstatus == 0, child.exitstatus
        (output/'result.json').write_text(json.dumps({'passed': True, 'domain': 89,
            'localhost_only': True, 'counts': counts}, ensure_ascii=False, indent=2))
        print('PASS', counts)
    finally:
        if child is not None and child.isalive():
            child.sendcontrol('c')
            child.expect(pexpect.EOF)
        log.close()
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
