"""Regressions for cached OK and the one-time lifecycle startup gate."""
from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from dog_nav_interfaces.srv import StartNavigation
from dog_nav_nodes.nav_executive import NavExecutive
from outdoor_navigation.navigation_startup import NavigationStartup


@pytest.mark.parametrize("latest,age", [("DEGRADED", 0.0), ("NO_MATCH", 0.0), ("OK", 2.1)])
def test_goal_request_uses_new_assessment_even_before_next_tick(latest, age):
    node = SimpleNamespace(
        pkg=object(), navigation_mode="grid", active=None, lock=RLock(),
        loc_state="OK", loc_msg=SimpleNamespace(state=latest), loc_recv=10.0-age,
        loc_timeout=2.0, now=lambda: 10.0,
        place=lambda _: {"approach_pose": {"x": 1.0, "y": 1.0}},
        robot_pose=lambda: (0.0, 0.0, 0.0), send_goal=Mock(), base_problem=Mock(),
    )
    node.current_localization_state = lambda now: NavExecutive.current_localization_state(node, now)
    result = NavExecutive.start_navigation(node, StartNavigation.Request(), StartNavigation.Response())
    assert not result.accepted and result.reject_reason == "LOCALIZATION_NOT_OK"
    node.send_goal.assert_not_called()
    node.base_problem.assert_not_called()


def test_startup_requires_current_ok_and_tf_then_starts_only_once():
    now = SimpleNamespace(nanoseconds=10_000_000_000)
    node = SimpleNamespace(
        localized=False, requested=False, status_received_ns=None,
        get_clock=lambda: SimpleNamespace(now=lambda: now),
        client=Mock(), buffer=Mock(), timer=Mock(), started=Mock(),
    )
    node.client.service_is_ready.return_value = True
    node.buffer.can_transform.return_value = True
    for state in ("NO_MATCH", "DEGRADED"):
        NavigationStartup.status(node, SimpleNamespace(state=state))
        NavigationStartup.tick(node)
        node.client.call_async.assert_not_called()
    NavigationStartup.status(node, SimpleNamespace(state="OK"))
    now.nanoseconds += 1_100_000_000
    NavigationStartup.tick(node)
    node.client.call_async.assert_not_called()
    NavigationStartup.status(node, SimpleNamespace(state="OK"))
    node.buffer.can_transform.return_value = False
    NavigationStartup.tick(node)
    node.client.call_async.assert_not_called()
    node.buffer.can_transform.return_value = True
    NavigationStartup.tick(node)
    NavigationStartup.tick(node)
    node.client.call_async.assert_called_once()
    node.timer.cancel.assert_called_once()
