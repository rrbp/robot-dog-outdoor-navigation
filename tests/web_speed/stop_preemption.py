"""Check that pending configuration never postpones the independent field stop."""
from concurrent.futures import Future, ThreadPoolExecutor
from threading import Event
from time import monotonic
from types import SimpleNamespace

from dog_nav_interfaces.srv import CancelNavigation
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool, Trigger

from field_agent import FieldAgent


class Client:
    def __init__(self):
        self.ready = Event()
        self.requests = []
        self.result = None
        self.future = Future()

    def wait_for_service(self, timeout_sec):
        return True

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)
        self.ready.set()
        if self.result is None:
            return self.future
        response = Future()
        response.set_result(self.result)
        return response


def fixture():
    def unexpected_goal(_):
        raise AssertionError("unexpected goal")

    publisher = SimpleNamespace(publish=unexpected_goal, get_subscription_count=lambda: 1)
    node = SimpleNamespace(create_client=lambda *_: Client(),
                           create_publisher=lambda *_: publisher, create_subscription=lambda *_: None,
                           create_timer=lambda *_: None,
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)))
    agent = FieldAgent(SimpleNamespace(node=node, snapshot=lambda: {"current_pose": True}))
    agent.set_session("same-map-session", "map")
    agent.inactive = []
    agent.base = SimpleNamespace(connected=True, ready=True, armed=True)
    agent.robot = SimpleNamespace(active_task_id="", localization_state="OK", has_pose=True)
    agent.authorized = True
    agent.control_mode = {"phase": "normal", "firmware": "2.0.158", "max_forward_m_s": 1.0}
    agent.control_mode_at = monotonic()
    agent.disarm_client.result = Trigger.Response(success=True)
    agent.cancel_client.result = CancelNavigation.Response(canceled=True, final_state="CANCELED")
    return agent


def rejects(call):
    try:
        call()
    except RuntimeError:
        return
    raise AssertionError("Operation should have been rejected")


def speed_stop(pool):
    agent = fixture()
    epoch = agent.configuration_epoch()
    operation = pool.submit(agent.set_speed, .7, epoch=epoch)
    assert agent.speed_get.ready.wait(.5)
    assert pool.submit(agent.stop).result(.5)["success"]
    assert len(agent.disarm_client.requests) == len(agent.cancel_client.requests) == 1
    assert agent.revoked and not agent.authorized
    agent.set_session(None)
    agent.set_session("same-map-session", "map")
    agent.inactive = []
    agent.speed_get.future.set_result(GetParameters.Response(values=[
        Parameter("test", value=value).get_parameter_value() for value in (1., .5, .4, 56, .05)
    ]))
    rejects(lambda: operation.result(.5))
    rejects(lambda: agent.set_speed(.8, epoch=epoch))
    assert not agent.speed_set.requests and not agent.smoother_speed_set.requests
    assert agent.speed_limit is None


def mode_stop(pool):
    agent = fixture()
    operation = pool.submit(agent.set_high_speed_mode, True)
    assert agent.mode_client.ready.wait(.5)
    assert not agent.authorized
    rejects(agent.arm)
    rejects(lambda: agent.send("去石柱"))
    assert pool.submit(agent.stop).result(.5)["success"]
    assert len(agent.disarm_client.requests) == 2
    # Simulate a bridge reply received after stop and the original RPC timeout.
    rejects(lambda: operation.result(3.))
    agent.mode_client.future.set_result(SetBool.Response(success=True))
    assert len(agent.disarm_client.requests) == 3
    assert not agent.authorized and not agent.arm_client.requests
    rejects(lambda: agent.send("去石柱"))


def unconfirmed_mode():
    agent = fixture()
    rejects(lambda: agent.set_high_speed_mode(True))
    assert agent.mode_request is not None and not agent.authorized
    rejects(agent.arm)
    rejects(lambda: agent.send("去石柱"))
    rejects(lambda: agent.set_high_speed_mode(True))
    assert len(agent.disarm_client.requests) == 1
    assert not agent.arm_client.requests
    agent.mode_client.future.set_result(SetBool.Response(success=False))
    assert agent.mode_request is None


def blocked_mode():
    agent = fixture()
    agent.control_mode["phase"] = "selecting"
    rejects(lambda: agent.set_high_speed_mode(True))
    assert agent.authorized
    agent.control_mode_at = 0.
    rejects(lambda: agent.set_high_speed_mode(False))
    assert not agent.disarm_client.requests and not agent.mode_client.requests


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=2) as pool:
        speed_stop(pool)
        mode_stop(pool)
    unconfirmed_mode()
    blocked_mode()
    print("PASS: prompt stop during speed/mode, late reply disarm, stale epoch and transition gates")
