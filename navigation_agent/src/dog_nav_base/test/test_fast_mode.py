"""Test the optional fast mode against measured-state fixtures only."""
from dataclasses import replace

import pytest

from dog_nav_base import lite3_protocol as p
from dog_nav_base.bridge_core import CONTROL, DISARMED, BridgeCore
from dog_nav_base.lite3_base_bridge import PARAMS


NORMAL = p.Lite3State(basic_state=6)
RL = p.Lite3State(basic_state=16, motion_state=14)
FAST = replace(RL, policy_state=9)


def commands(packets):
    return list(map(p.decode_command, packets))


def zeros(packets):
    assert all(value == 0 for code, value in commands(packets) if code in (p.VX, p.VY, p.WZ))


@pytest.fixture
def core():
    bridge = BridgeCore(dict(PARAMS, max_vx=1., fast_firmware="2.0.158",
                             fast_settle_s=.1, fast_transition_timeout_s=.65))
    bridge.on_state(NORMAL, .00)
    bridge.on_state(NORMAL, .12)
    return bridge


def confirm(core, state, t):
    core.on_state(state, t)
    assert core.tick(t) is not None
    core.on_state(state, t + .12)
    return core.tick(t + .12)


def activate(core):
    first = core.request_fast(True, .13)
    assert (p.RL_ENTER, 0) in commands(first)
    assert (p.RL_SPEED, 0) not in commands(first)
    zeros(first)
    second = confirm(core, RL, .18)
    assert (p.RL_SPEED, 0) in commands(second)
    zeros(second)
    third = confirm(core, FAST, .35)
    assert (p.MANUAL, 0) in commands(third)
    zeros(third)
    assert core.phase == "fast" and core.mode == DISARMED


def test_default_disabled_and_hard_limit():
    core = BridgeCore(dict(PARAMS, max_vx=2.0))
    assert core.forward_limit() == 1.0
    with pytest.raises(RuntimeError):
        core.request_fast(True, 0)


def test_full_transition_and_fresh_command(core):
    activate(core)
    assert core.max_forward(.48) == 1.6
    core.p["max_vx"] = 1.6
    core.on_cmd(1.6, 0., .48)
    core.arm(.49)
    assert core.tick(.49) == []
    core.on_cmd(2.0, 0., .50)
    assert (p.VX, 1.6) in commands(core.tick(.51))
    assert core.mode == CONTROL
    assert not any(code == p.RL_EXIT for code, _ in commands(core.disarm()))
    assert core.phase == "fast"
    assert (p.RL_EXIT, 0) in commands(core.request_fast(False, .52))
    packets = confirm(core, replace(NORMAL, policy_state=9), .55)
    zeros(packets)
    assert (p.MANUAL, 0) in commands(packets)
    assert core.phase == "normal" and core.forward_limit() == 1.


def test_mismatching_policy_disarms_fast(core):
    activate(core)
    core.arm(.48)
    core.on_cmd(.7, 0., .50)
    core.tick(.51)
    core.on_state(RL, .52)
    packets = core.tick(.52)
    zeros(packets)
    assert (p.MANUAL, 0) in commands(packets)
    assert (p.RL_EXIT, 0) not in commands(packets)
    assert (core.phase, core.mode, core.max_forward(.52)) == ("uncertain", DISARMED, 0.)


def test_stale_entry_aborts_without_blind_mode_exit(core):
    core.request_fast(True, .13)
    packets = core.tick(.4)
    zeros(packets)
    assert (p.MANUAL, 0) in commands(packets)
    assert (p.RL_EXIT, 0) not in commands(packets)
    assert core.phase == "uncertain"


def test_entry_timeout_requests_exit_only_on_stationary_feedback(core):
    core.request_fast(True, .13)
    confirm(core, RL, .18)
    for t in (.4, .55, .7):
        core.on_state(RL, t)
        zeros(core.tick(t))
    core.on_state(RL, .8)
    packets = core.tick(.8)
    assert (p.RL_EXIT, 0) in commands(packets)
    assert core.phase == "uncertain"


def test_reject_moving_and_operator_stop_never_exits_while_moving(core):
    core.on_state(replace(NORMAL, body_velocity=(.1, 0., 0.)), .13)
    with pytest.raises(RuntimeError):
        core.request_fast(True, .14)
    core.on_state(NORMAL, .2)
    core.on_state(NORMAL, .32)
    core.request_fast(True, .33)
    core.on_state(replace(RL, body_velocity=(.1, 0., 0.)), .34)
    packets = core.disarm()
    zeros(packets)
    assert (p.MANUAL, 0) in commands(packets)
    assert (p.RL_EXIT, 0) not in commands(packets)
    assert core.phase == "uncertain"


def test_unconfirmed_exit_stays_inhibited(core):
    activate(core)
    core.request_fast(False, .48)
    for t in (.55, .7, .85, 1., 1.15):
        core.on_state(FAST, t)
        zeros(core.tick(t))
    assert core.phase == "uncertain"
    assert not core.ready(1.15)


def test_restart_in_rl_permits_explicit_exit_without_adopting_fast_mode():
    core = BridgeCore(dict(PARAMS, max_vx=1., fast_firmware="2.0.158",
                           fast_settle_s=.1))
    core.on_state(FAST, .0)
    core.on_state(FAST, .12)
    assert core.phase == "normal"
    assert not core.ready(.13) and core.max_forward(.13) == 1.
    core.arm(.13)
    assert core.mode == DISARMED
    with pytest.raises(RuntimeError):
        core.request_fast(True, .13)
    packets = core.request_fast(False, .13)
    zeros(packets)
    assert (p.RL_EXIT, 0) in commands(packets)
    assert core.phase == "exiting" and not core.ready(.13)
    core.on_state(FAST, .2)
    zeros(core.tick(.2))
    assert core.phase == "exiting"
    packets = confirm(core, replace(NORMAL, policy_state=9), .3)
    assert (p.MANUAL, 0) in commands(packets)
    assert core.phase == "normal" and core.mode == DISARMED and core.ready(.42)


@pytest.mark.parametrize("enable", [True, False])
def test_disabled_firmware_pin_rejects_both_mode_requests(enable):
    core = BridgeCore(dict(PARAMS))
    state = NORMAL if enable else FAST
    core.on_state(state, .0)
    core.on_state(state, .15)
    core.on_state(state, .3)
    core.on_state(state, .45)
    with pytest.raises(RuntimeError, match="not enabled"):
        core.request_fast(enable, .46)
    assert core.tick(.46) == []
