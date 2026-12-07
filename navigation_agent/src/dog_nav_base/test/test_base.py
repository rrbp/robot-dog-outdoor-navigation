"""Unit tests for the Lite3 protocol, the bridge safety state machine and the fake robot. No ROS, no sockets."""
import math
import struct

import pytest

from dog_nav_base import lite3_protocol as P
from dog_nav_base.bridge_core import ARMED, CONTROL, DISARMED, BridgeCore
from dog_nav_base.fake_lite3 import FakeLite3
from dog_nav_base.lite3_base_bridge import PARAMS


# ---------------------------------------------------------------- protocol
def test_velocity_packets_match_the_documented_bytes():
    # api.md 13.2 example: v=0.10, w=+0.20 (left) -> 0x0140 +0.10, 0x0145 0.0, 0x0141 -0.20
    packets = P.velocity_packets(0.10, 0.20)
    assert [len(b) for b in packets] == [20, 20, 20]
    assert [struct.unpack("<IIId", b) for b in packets] == [
        (0x0140, 8, 1, 0.10), (0x0145, 8, 1, 0.0), (0x0141, 8, 1, -0.20)]
    assert P.simple(P.HEARTBEAT) == struct.pack("<III", 0x21040001, 0, 0)


def test_state_round_trip_and_offsets():
    s = P.Lite3State(basic_state=6, gait_state=1, rpy_deg=(1.0, -2.0, 30.0), angular_velocity=(0.0, 0.0, 0.25),
                     position_world=(1.5, -0.5, 0.0), body_velocity=(0.2, 0.01, 0.0), motion_state=1,
                     battery_level=96.0, ultrasound=(1.2, 3.4))
    b = P.encode_state(s, sequence=7)
    assert len(b) == 220 and struct.unpack_from("<III", b) == (0x0901, 208, 7)
    # the team's probe reads these offsets: int at 12, 18 doubles from 28 (rpy, ..., [5] yaw rate,
    # [9:12] position, [15:18] body velocity)
    assert struct.unpack_from("<i", b, 12)[0] == 6
    d = struct.unpack_from("<18d", b, 28)
    assert d[2] == 30.0 and d[5] == 0.25 and d[9:11] == (1.5, -0.5) and d[15] == 0.2
    r = P.decode_state(b)
    assert (r.basic_state, r.rpy_deg, r.position_world[:2], r.battery_level, r.ultrasound) == \
        (6, (1.0, -2.0, 30.0), (1.5, -0.5), 96.0, (1.2, 3.4))


@pytest.mark.parametrize("bad", [b"\x00" * 219, struct.pack("<III", 0x0902, 96, 1) + b"\x00" * 208])
def test_state_rejects_other_packets(bad):
    with pytest.raises(ValueError):
        P.decode_state(bad)


def test_state_rejects_non_finite():
    b = bytearray(P.encode_state(P.Lite3State(basic_state=6)))
    struct.pack_into("<d", b, 28, float("nan"))
    with pytest.raises(ValueError):
        P.decode_state(bytes(b))


# ---------------------------------------------------------------- bridge state machine
def codes(packets):
    return [P.decode_command(b)[0] for b in packets]


def values(packets):
    return {c: v for c, v in (P.decode_command(b) for b in packets) if c in (P.VX, P.VY, P.WZ)}


def ready_state(**kw):
    s = dict(basic_state=6)
    s.update(kw)
    return P.Lite3State(**s)


@pytest.fixture
def core():
    c = BridgeCore(dict(PARAMS))
    c.on_state(ready_state(), 0.0)
    return c


def test_disarmed_sends_nothing(core):
    core.on_cmd(0.2, 0.0, 0.0)
    assert core.tick(0.01) == [] and core.mode == DISARMED


def test_armed_takes_control_only_on_a_fresh_nonzero_command(core):
    core.arm()
    core.on_cmd(0.0, 0.0, 0.0)
    assert core.tick(0.01) == [] and core.mode == ARMED
    core.on_cmd(0.2, 0.1, 0.02)
    out = core.tick(0.03)
    assert codes(out)[:6] == [P.VX, P.VY, P.WZ, P.HEARTBEAT, P.AUTONOMOUS, P.MOVE_MODE]
    assert values(out[6:]) == {P.VX: 0.2, P.VY: 0.0, P.WZ: -0.1}
    assert core.mode == CONTROL


def test_robot_not_ready_blocks_taking_control(core):
    core.arm()
    core.on_state(ready_state(basic_state=1), 0.0)
    core.on_cmd(0.2, 0.0, 0.0)
    assert core.tick(0.01) == [] and core.mode == ARMED


def control(core, t=0.0):
    core.arm()
    core.on_cmd(0.2, 0.0, t)
    core.tick(t + 0.01)
    assert core.mode == CONTROL


def test_limits_are_applied(core):
    control(core)
    core.on_state(ready_state(), 0.05)
    core.on_cmd(2.0, -3.0, 0.05)
    assert values(core.tick(0.06)) == {P.VX: PARAMS["max_vx"], P.VY: 0.0, P.WZ: PARAMS["max_wz"]}
    core.on_cmd(-1.0, 0.0, 0.07)
    assert values(core.tick(0.08))[P.VX] == -PARAMS["max_reverse_vx"]


def test_command_speed_changes_do_not_change_measured_fault_limits(core):
    core.p.update(measured_vx_limit=1.2, measured_vy_limit=0.7, measured_wz_limit=0.6)
    core.on_state(ready_state(body_velocity=(0.8, 0.2, 0.0), angular_velocity=(0.0, 0.0, 0.5)), 0.0)
    before = core.measured_limits()
    assert not core.overspeed()
    core.p.update(max_vx=0.1, max_vy=0.0, max_wz=0.05,
                  max_vy_measured=0.0, measured_speed_margin=0.0)
    assert core.measured_limits() == before and not core.overspeed()
    assert core.limited(1.0, 1.0, 1.0) == (0.1, 0.0, 0.05)


def test_recorded_collision_peak_still_disarms_at_same_threshold(core):
    core.p.update(measured_vx_limit=1.2, measured_vy_limit=0.7, measured_wz_limit=0.6)
    control(core)
    for t, measured_wz in [(0.1, 0.213), (0.2, -0.231)]:
        core.on_state(ready_state(angular_velocity=(0.0, 0.0, measured_wz)), t)
        core.on_cmd(0.3, -0.134, t)
        core.tick(t)
        assert core.mode == CONTROL
    core.on_state(ready_state(angular_velocity=(0.0, 0.0, -0.928)), 0.3)
    packets = core.tick(0.3)
    assert core.mode == DISARMED and core.fault == "OVERSPEED"
    assert values(packets) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}


@pytest.mark.parametrize("sign", [-1, 1])
def test_small_yaw_spikes_clear_on_fresh_normal_feedback(core, sign):
    control(core)
    for t, wz in [(0.020, .6344), (.025, .587), (.060, .6237), (.065, .6115), (.070, .5314)]:
        core.on_state(ready_state(angular_velocity=(0., 0., sign*wz)), t)
    core.tick(.080)
    assert core.mode == CONTROL
    # A low-level excursion does not grow by repeatedly polling stale telemetry.
    core.on_state(ready_state(angular_velocity=(0., 0., sign*.63)), .085)
    core.tick(.09)
    core.tick(.13)
    assert core.mode == CONTROL


@pytest.mark.parametrize("feedback", [
    [(0.04, -.65)],  # serious excursion between control ticks
    [(.02, .63), (.025, .61), (.03, .62), (.035, .63), (.0401, .61)],
])
def test_confirmed_yaw_trip_survives_recovery_before_tick(core, feedback):
    control(core)
    for t, wz in feedback:
        core.on_state(ready_state(angular_velocity=(0., 0., wz)), t)
    core.on_state(ready_state(), .045)
    packets = core.tick(.05)
    assert core.fault == "OVERSPEED" and core.mode == DISARMED
    assert codes(packets)[-3:] == [P.MANUAL]*3
    control(core, .06)
    core.tick(.08)
    assert core.mode == CONTROL


def test_mild_yaw_time_does_not_carry_across_release_or_feedback_outage(core):
    control(core)
    high = ready_state(angular_velocity=(0., 0., .63))
    core.on_state(high, .02)
    core.disarm()
    control(core, .05)
    core.on_state(high, .08)
    core.tick(.09)
    assert core.mode == CONTROL
    core.on_state(high, .40)  # device silent beyond state_timeout_s
    core.tick(.40)
    assert core.mode == CONTROL


def test_command_lease_sends_zero(core):
    control(core)
    core.on_state(ready_state(), 0.2)
    out = core.tick(0.2)                         # last command at 0.0, lease 0.15 s
    assert values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0} and core.mode == CONTROL


def test_heartbeat_rate(core):
    control(core)
    beats = 0
    for i in range(1, 21):                       # 1 s of ticks at 20 Hz with fresh commands and state
        t = 0.01 + i * 0.05
        core.on_state(ready_state(), t)
        core.on_cmd(0.2, 0.0, t)
        beats += codes(core.tick(t)).count(P.HEARTBEAT)
    assert 3 <= beats <= 5                       # heartbeat_rate_hz 4


@pytest.mark.parametrize("state_kw,fault", [
    (dict(basic_state=1), "BASIC_STATE_1"),
    (dict(body_velocity=(1.0, 0.0, 0.0)), "OVERSPEED"),
])
def test_faults_release_and_disarm(core, state_kw, fault):
    control(core)
    core.on_state(ready_state(**state_kw), 0.05)
    core.on_cmd(0.2, 0.0, 0.05)
    out = core.tick(0.06)
    assert codes(out)[-3:] == [P.MANUAL] * 3 and values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}
    assert core.mode == DISARMED and core.fault == fault
    core.on_cmd(0.2, 0.0, 0.1)
    assert core.tick(0.11) == []                 # stays disarmed until ~/arm


def test_stale_state_is_a_fault(core):
    control(core)
    core.on_cmd(0.2, 0.0, 0.3)
    core.tick(0.31)                              # state from t=0.0 is older than 0.2 s
    assert core.mode == DISARMED and core.fault == "STATE_STALE"


def test_inclination_does_not_latch_navigation_fault(core):
    control(core)
    core.on_state(ready_state(rpy_deg=(15.0, -11.652, 0.0)), 0.05)
    core.on_cmd(0.2, 0.0, 0.05)
    out = core.tick(0.06)
    assert core.mode == CONTROL and core.fault == ""
    assert values(out)[P.VX] == 0.2


def test_idle_release_returns_to_armed(core):
    control(core)
    for i in range(1, 30):                       # zero commands keep arriving
        t = 0.01 + i * 0.05
        core.on_state(ready_state(), t)
        core.on_cmd(0.0, 0.0, t)
        out = core.tick(t)
        if core.mode != CONTROL:
            break
    assert core.mode == ARMED and codes(out)[-1] == P.MANUAL and 1.0 <= t <= 1.1   # idle_release_s 1.0



@pytest.mark.parametrize("zero_stream", [True, False])
def test_field_idle_keeps_zero_and_heartbeat_until_resume_or_disarm(core, zero_stream):
    core.p["idle_release_s"] = 0.0
    control(core)
    beats = 0
    for i in range(1, 241):
        t = i / 20
        core.on_state(ready_state(), t)
        if zero_stream:
            core.on_cmd(0.0, 0.0, t)
        packets = core.tick(t)
        if zero_stream or t > core.p["cmd_timeout_s"]:
            assert values(packets) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}
        assert core.mode == CONTROL
        assert P.MANUAL not in codes(packets) and P.AUTONOMOUS not in codes(packets)
        beats += codes(packets).count(P.HEARTBEAT)
    assert 40 <= beats <= 48

    # A resumed goal uses a fresh command under the same control acquisition.
    core.on_cmd(0.2, 0.0, 12.0)
    packets = core.tick(12.01)
    assert values(packets)[P.VX] == 0.2 and P.AUTONOMOUS not in codes(packets)
    assert codes(core.disarm()).count(P.MANUAL) == 3
    core.on_state(ready_state(), 12.02)
    core.on_cmd(0.2, 0.0, 12.02)
    assert core.tick(12.03) == [] and core.mode == DISARMED


@pytest.mark.parametrize("fault", ["STATE_STALE", "BASIC_STATE_7", "OVERSPEED"])
def test_field_idle_yields_to_state_faults(core, fault):
    core.p["idle_release_s"] = 0.0
    control(core)
    for i in range(1, 61):
        t = i / 20
        core.on_state(ready_state(), t)
        assert P.MANUAL not in codes(core.tick(t))
    if fault == "BASIC_STATE_7":
        core.on_state(ready_state(basic_state=7), 3.25)
    elif fault == "OVERSPEED":
        core.on_state(ready_state(angular_velocity=(0.0, 0.0, 1.5)), 3.25)
    out = core.tick(3.25)
    assert core.fault == fault and core.mode == DISARMED
    assert values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0} and codes(out).count(P.MANUAL) == 3


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -0.1])
def test_invalid_idle_release_rejected(bad):
    with pytest.raises(ValueError, match="idle_release_s"):
        BridgeCore({**PARAMS, "idle_release_s": bad})


def test_disarm_while_in_control_stops_and_gives_back_control(core):
    control(core)
    out = core.disarm()
    assert codes(out).count(P.MANUAL) == 3 and values(out)[P.VX] == 0.0 and core.mode == DISARMED


# ---------------------------------------------------------------- fake robot
def test_fake_robot_moves_only_under_autonomous_control():
    r = FakeLite3()
    for b in P.velocity_packets(0.2, 0.1):
        r.command(b, 0.0)
    r.step(1.0, 0.0)
    assert (r.x, r.yaw) == (0.0, 0.0)            # not switched to autonomous
    for b in [P.simple(P.HEARTBEAT), P.simple(P.AUTONOMOUS), P.simple(P.MOVE_MODE)]:
        r.command(b, 0.0)
    r.step(0.5, 0.1)
    assert r.vx == 0.2 and r.wz == pytest.approx(0.1) and r.x > 0.09
    r.step(0.5, 1.5)                             # heartbeat lost -> stops
    assert r.vx == 0.0
    s = P.decode_state(P.encode_state(r.state()))
    assert s.position_world[0] == pytest.approx(r.x) and s.angular_velocity[2] == 0.0


@pytest.mark.parametrize("vy,sign,expected", [(1.0, 1, 0.5), (-1.0, 1, -0.5), (0.2, -1, -0.2)])
def test_lateral_only_enters_control_with_limits_and_sign(core, vy, sign, expected):
    core.p.update(max_vy=0.5, lateral_sign=sign)
    core.arm()
    core.on_cmd(0.0, 0.0, 0.0, vy=vy)
    out = core.tick(0.01)
    assert core.mode == CONTROL
    assert values(out) == {P.VX: 0.0, P.VY: expected, P.WZ: 0.0}
    assert core.sent == (0.0, expected * sign, 0.0)


def test_lateral_disabled_by_default_does_not_take_control(core):
    core.arm()
    core.on_cmd(0.0, 0.0, 0.0, vy=0.3)
    assert core.tick(0.01) == [] and core.mode == ARMED


def lateral_control(core):
    core.p.update(max_vy=0.5)
    core.arm()
    core.on_cmd(0.1, 0.2, 0.0, vy=0.3)
    core.tick(0.01)
    assert core.sent == (0.1, 0.3, 0.2)


def test_lateral_commands_keep_control_alive(core):
    lateral_control(core)
    for i in range(1, 31):
        t = i * 0.05
        core.on_state(ready_state(), t)
        core.on_cmd(0.0, 0.0, t, vy=0.2)
        assert values(core.tick(t))[P.VY] == 0.2
        assert core.mode == CONTROL


@pytest.mark.parametrize("stop", ["timeout", "idle", "disarm", "fault"])
def test_three_axis_stop_after_lateral_motion(core, stop):
    lateral_control(core)
    if stop == "disarm":
        out = core.disarm()
    elif stop == "fault":
        core.on_state(ready_state(basic_state=1), 0.1)
        out = core.tick(0.1)
    else:
        t = 0.2 if stop == "timeout" else 1.1
        core.on_state(ready_state(), t)
        out = core.tick(t)
    assert values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}
    assert core.sent == (0.0, 0.0, 0.0)
    assert core.mode == {"timeout": CONTROL, "idle": ARMED, "disarm": DISARMED, "fault": DISARMED}[stop]


@pytest.mark.parametrize("vy,fault", [(0.35, False), (0.351, True), (-0.351, True)])
def test_measured_lateral_fault_limit_is_independent(core, vy, fault):
    lateral_control(core)  # commanded limit .5, independent measured limit .15 + margin .2
    core.on_state(ready_state(body_velocity=(0.0, vy, 0.0)), 0.05)
    out = core.tick(0.05)
    assert (core.mode == DISARMED) == fault
    if fault:
        assert core.fault == "OVERSPEED"
        assert values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}


@pytest.mark.parametrize("yaw,vy,xy", [(0.0, 0.2, (0.0, 0.1)), (math.pi / 2, 0.2, (-0.1, 0.0)),
                                       (0.0, -0.2, (0.0, -0.1))])
def test_fake_lateral_motion_rotates_body_velocity_into_world(yaw, vy, xy):
    r = FakeLite3()
    r.yaw = yaw
    for b in [P.simple(P.HEARTBEAT), P.simple(P.AUTONOMOUS), P.simple(P.MOVE_MODE)] + P.velocity_packets(0.0, 0.0, vy):
        r.command(b, 0.0)
    r.step(0.5, 0.1)
    assert (r.x, r.y) == pytest.approx(xy)
    assert r.state().body_velocity == (0.0, vy, 0.0)
    r.command(P.simple(P.MANUAL), 0.2)
    r.step(0.5, 0.2)
    assert (r.x, r.y) == pytest.approx(xy)
    assert (r.vx, r.vy, r.wz) == (0.0, 0.0, 0.0)


def test_disabled_lateral_input_does_not_keep_control_alive(core):
    control(core)
    for i in range(1, 25):
        t = i * 0.05
        core.on_state(ready_state(), t)
        core.on_cmd(0.0, 0.0, t, vy=0.3)
        out = core.tick(t)
        if core.mode != CONTROL:
            break
    assert core.mode == ARMED and t <= 1.1
    assert values(out) == {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}


def test_speed_gear_scaling_and_udp_packets():
    p = dict(PARAMS, max_vx=1.5, enable_speed_gears=True, sync_gear_on_control=True,
             measured_vx_limit=1.5, fast_measured_vx_limit=1.9)
    c = BridgeCore(p)
    c.on_state(P.Lite3State(basic_state=6), 0.0)
    # Setting gear while DISARMED must send nothing immediately.
    assert c.set_speed_gear("high", 0.02) == []
    assert c.forward_limit() == 1.5
    assert c.measured_limits(0.02)[0] == 1.9
    c.arm()
    c.on_cmd(1.2, 0.0, 0.05)
    pkts = c.tick(0.05)
    decoded = [P.decode_command(b) for b in pkts]
    assert (P.GAIT_FAST, 0) in decoded
    # 1.2 m/s in high gear (scale 1.5) -> 0x0140 = 0.80
    vx_vals = [val for code, val in decoded if code == P.VX]
    assert vx_vals[-1] == pytest.approx(0.8)
    assert c.sent[0] == pytest.approx(1.2)
    # Switch to low gear while in CONTROL -> immediately emits GAIT_SLOW and grace keeps 1.9 m/s
    down_pkts = c.set_speed_gear("low", 0.10)
    assert [P.decode_command(b) for b in down_pkts] == [(P.GAIT_SLOW, 0), (P.GAIT_SLOW, 0)]
    assert c.measured_limits(0.50)[0] == 1.9
    assert c.measured_limits(2.00)[0] == 1.5
    c.on_cmd(0.45, 0.0, 0.12)
    low_decoded = [P.decode_command(b) for b in c.tick(0.12)]
    low_vx = [val for code, val in low_decoded if code == P.VX][-1]
    assert low_vx == pytest.approx(0.45 / 0.6)
