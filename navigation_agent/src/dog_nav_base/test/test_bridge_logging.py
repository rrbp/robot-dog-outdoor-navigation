"""Real rclpy logging regression; no ROS node, network, or robot is created."""
import threading
from types import SimpleNamespace

from rclpy.logging import get_logger

from dog_nav_base import lite3_protocol as P
from dog_nav_base.bridge_core import BridgeCore, CONTROL, DISARMED
from dog_nav_base.lite3_base_bridge import Lite3BaseBridge, PARAMS


def test_normal_transition_then_fault_keeps_bridge_alive_and_stops():
    core = BridgeCore(dict(PARAMS))
    sent = []
    now = [10.0]
    logger = get_logger("bridge_logging_regression")
    bridge = SimpleNamespace(core=core, lock=threading.Lock(),
                             now=lambda: now[0], send=sent.extend,
                             get_logger=lambda: logger)
    core.on_state(P.Lite3State(basic_state=6), now[0])
    core.arm()
    core.on_cmd(0.1, 0.0, now[0])
    Lite3BaseBridge.on_tick(bridge)
    assert core.mode == CONTROL
    sent.clear()
    now[0] += PARAMS['state_timeout_s'] + 0.01
    Lite3BaseBridge.on_tick(bridge)
    assert core.mode == DISARMED
    assert core.fault
    decoded = [P.decode_command(packet) for packet in sent]
    assert decoded
    # A fault releases autonomous control and sends zero velocity packets.
    assert any(code == P.MANUAL for code, value in decoded)
    velocities = [value for code, value in decoded if code in (P.VX, P.VY, P.WZ)]
    assert velocities and all(value == 0.0 for value in velocities)
