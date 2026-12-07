"""Terminal-only ROS client; operator stop bypasses the language model."""
import asyncio
import json
import math
import signal
import threading
import time
from pathlib import Path
from urllib.request import urlopen

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import GetState
from dog_nav_interfaces.msg import BaseState
from dog_nav_interfaces.srv import GetRobotState, CancelNavigation
from prompt_toolkit import PromptSession
from prompt_toolkit.patch_stdout import patch_stdout
import yaml
import outdoor_field_session as runner

ROOT = runner.ROOT
LIFECYCLE = ('planner_server', 'controller_server', 'smoother_server',
             'behavior_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor')
HELP = '/help 帮助  /status 实时状态  /places 地点  /arm 明确授权控制\n/stop 停止并取消导航  /disarm 解除控制并取消导航  /logs 日志目录  /quit 退出并停止'


def service_summary(result, kind):
    if kind == 'cancel' and 'canceled' in result:
        return ('已取消' if result['canceled'] else '未取消') + '（' + result['final_state'] + '）'
    if 'success' in result:
        return ('成功' if result['success'] else '未成功') + '：' + result['message']
    return '；'.join(str(value) for value in result.values())


def log_directory():
    latest = ROOT/'runs/outdoor_field/latest_run.txt'
    return latest.read_text().strip() if latest.exists() else '尚无运行记录，等待终端1'


class Console(Node):
    def __init__(self):
        super().__init__('field_chat_console')
        self.user = self.create_publisher(String, '/agent/user_text', 10)
        self.events = self.create_publisher(String, '/field_console/events', 10)
        self.create_subscription(String, '/agent/reply', self.reply, 10)
        self.create_subscription(BaseState, '/dog/base_state', self.base, 10)
        self.latest_base = None
        self.service_clients = {
            'arm': self.create_client(Trigger, '/lite3_base_bridge/arm'),
            'disarm': self.create_client(Trigger, '/lite3_base_bridge/disarm'),
            'cancel': self.create_client(CancelNavigation, '/nav_executive/cancel_navigation'),
            'robot': self.create_client(GetRobotState, '/nav_executive/get_robot_state'),
        }
        for name in (*LIFECYCLE, 'map_server'):
            self.service_clients[name] = self.create_client(GetState, '/' + name + '/get_state')

    def reply(self, msg):
        print('\nAgent：' + msg.data, flush=True)

    def base(self, msg):
        self.latest_base = (time.monotonic(), message_to_ordereddict(msg))

    def event(self, command, result):
        self.events.publish(String(data=json.dumps(dict(command=command, result=result,
                                                       time=time.time()), ensure_ascii=False)))

    def call(self, key, request, timeout=2.0):
        client = self.service_clients[key]
        if not client.wait_for_service(timeout_sec=1.0 if key == 'robot' else .3):
            return {'不可用': client.srv_name + '（等待终端1启动）'}
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel()
            return {'超时': client.srv_name + '，未确认执行结果'}
        try:
            return message_to_ordereddict(future.result())
        except Exception as error:
            return {'错误': str(error)}

    def stop(self):
        # Disarm is always first. Cancel is attempted even when the bridge is absent.
        result = {'disarm': self.call('disarm', Trigger.Request()),
                  'cancel': self.call('cancel', CancelNavigation.Request(), timeout=6.0)}
        self.event('stop', result)
        print('停止结果：解除控制' + service_summary(result['disarm'], 'disarm')
              + '；导航' + service_summary(result['cancel'], 'cancel'), flush=True)

    def status(self):
        result = {'实时机器人': self.call('robot', GetRobotState.Request()),
                  'BaseState': ({'接收距今秒': round(time.monotonic()-self.latest_base[0], 2),
                                 '数据': self.latest_base[1]} if self.latest_base else '尚未收到，等待连接')}
        result['Nav2生命周期'] = {n: self.call(n, GetState.Request()) for n in LIFECYCLE}
        result['地图生命周期'] = self.call('map_server', GetState.Request())
        try:
            with urlopen('http://127.0.0.1:8000/v1/models', timeout=1) as response:
                result['模型HTTP'] = {'status': response.status, 'models': json.load(response)}
        except Exception as error:
            result['模型HTTP'] = '未就绪：' + str(error)
        clock_ready,clock_reason=runner.clock_state()
        result['时间同步']={'ready':clock_ready,'reason':clock_reason}
        result['配置地图'] = str(runner.MAP_META)
        result['日志目录'] = log_directory()
        robot = result['实时机器人']
        print('模型HTTP：' + ('就绪' if isinstance(result['模型HTTP'], dict) else result['模型HTTP']))
        print('时间同步：ready='+str(clock_ready)+'；'+clock_reason)
        runtime=Path(result['日志目录'])/'runtime_status.json'
        if runtime.exists():
            try:
                diagnostic=json.loads(runtime.read_text())
                age=time.time()-runtime.stat().st_mtime
                result['传感器诊断']={'age_s':age,'data':diagnostic}
                print('传感器/生命周期诊断（%.1f秒前）：'%age+diagnostic['phase'])
                print('  缺失/超过5秒无数据：'+str(diagnostic['inputs_missing_or_stale']))
                print('  未active：'+str(diagnostic['lifecycle_not_active']))
                print('  定位健康：'+str(diagnostic.get('localization'))+'；'+diagnostic.get('waiting_reason',''))
            except (OSError,ValueError) as error:print('传感器诊断读取中：'+str(error))
        if 'localization_state' in robot:
            pose = robot['pose']
            location = (f"，x={pose['x']:.2f} y={pose['y']:.2f} m，朝向={math.degrees(pose['theta']):.1f}°"
                        if robot['has_pose'] else '，尚无坐标')
            print('定位：' + robot['localization_state'] + location)
            print('地图版本：' + (robot['map_version'] or '尚未报告'))
            print('当前任务：' + (robot['active_task_id'] or '无'))
        else:
            print('定位/地图/任务：' + service_summary(robot, 'robot'))
        base = result['BaseState']
        if isinstance(base, dict):
            state = base['数据']
            print('BaseState：连接=' + str(state['connected']) + ' ready=' + str(state['ready'])
                  + ' armed=' + str(state['armed']) + ' in_control=' + str(state['in_control'])
                  + '，接收距今 ' + str(base['接收距今秒']) + ' 秒，fault=' + (state['fault'] or '无'))
        else:
            print('BaseState：' + base)
        def lifecycle_label(state):
            return state['current_state']['label'] if 'current_state' in state else '等待/未确认'
        states = result['Nav2生命周期']
        active = sum(state.get('current_state', {}).get('id') == 3 for state in states.values())
        print('地图：' + lifecycle_label(result['地图生命周期']) + f'；Nav2：{active}/7 active')
        print('  ' + '，'.join(name + '=' + lifecycle_label(state) for name, state in states.items()))
        print('日志目录：' + result['日志目录'], flush=True)
        self.event('status', result)

    def places(self):
        meta = yaml.safe_load(runner.MAP_META.read_text())
        annotations = yaml.safe_load((runner.MAP_META.parent/meta['annotations']).read_text())
        print('地图：' + meta['map_version'])
        for item in annotations['annotations']:
            print(item['name'] + ' | 停靠点' + ('已配置' if item.get('approach_pose') else '缺失'))
        self.event('places', {'map_version': meta['map_version']})

    def logs(self):
        latest = ROOT/'runs/outdoor_field/latest_run.txt'
        print('日志目录：' + log_directory())
        self.event('logs', str(latest))


async def interact(node):
    session = PromptSession()
    print('现场 Agent 对话终端。输入中文发送给 Agent；/help 查看命令。控制授权仅由 /arm 触发。')
    print('等待 Agent 连接；/status 可检查实时启动状态。')
    with patch_stdout():
        while True:
            try:
                text = (await session.prompt_async('你 › ')).strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not text:
                continue
            if text == '/quit':
                break
            if text == '/help':
                print(HELP)
            elif text == '/status':
                await asyncio.to_thread(node.status)
            elif text == '/places':
                node.places()
            elif text == '/logs':
                node.logs()
            elif text in ('/stop', '/disarm'):
                await asyncio.to_thread(node.stop)
            elif text == '/arm':
                result = await asyncio.to_thread(node.call, 'arm', Trigger.Request())
                node.event('arm', result)
                print('授权结果：' + service_summary(result, 'arm'))
            elif text.startswith('/'):
                print('未知命令。输入 /help 查看命令。')
            elif node.user.get_subscription_count() == 0:
                print('Agent 尚未连接，消息未发送；请等待终端1启动后重试。')
            else:
                node.user.publish(String(data=text))
                node.event('chat', 'sent')
                print('已发送，Agent 处理中…')


def main():
    node = None
    executor = None
    thread = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Console()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        def interrupted(*_):
            raise KeyboardInterrupt
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupted)
        asyncio.run(interact(node))
    except KeyboardInterrupt:
        pass
    finally:
        # Keep the executor alive until the final disarm/cancel responses arrive.
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if node is not None:
            node.stop()
        if executor is not None:
            executor.shutdown()
        if thread is not None:
            thread.join(timeout=2)
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

