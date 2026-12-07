from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from dog_nav_interfaces.srv import GetRobotState
from dog_nav_nodes.nav_executive import NavExecutive


@pytest.mark.parametrize("state", ["UNKNOWN", "NO_MATCH", "DEGRADED", "LOST", "OK"])
def test_robot_state_only_exposes_map_pose_when_localized(state):
    node = SimpleNamespace(
        lock=Lock(),
        pkg=SimpleNamespace(
            map_version="map-v1",
            nodes={7: {"x": 1.0, "y": 2.0, "metadata": {"name": "入口"}}},
            places=[{"place_id": "gate", "name": "校门",
                     "area_polygon": [[0.0, 1.0], [2.0, 1.0], [2.0, 3.0], [0.0, 3.0]]}],
        ),
        loc_state=state,
        active=SimpleNamespace(task_id="task-1"),
        battery_pct=65.0,
        robot_pose=Mock(return_value=(1.0, 2.0, 0.3)),
    )
    result = NavExecutive.get_robot_state(node, GetRobotState.Request(), GetRobotState.Response())

    assert result.localization_state == state
    assert result.map_version == "map-v1"
    assert result.active_task_id == "task-1"
    assert result.has_battery and result.battery_pct == 65.0
    if state == "OK":
        node.robot_pose.assert_called_once_with()
        assert result.has_pose
        assert (result.pose.x, result.pose.y, result.pose.theta) == (1.0, 2.0, 0.3)
        assert result.has_nearest_node and result.nearest_node_id == 7
        assert result.has_at_place and result.at_place_id == "gate"
    else:
        node.robot_pose.assert_not_called()
        assert not result.has_pose
        assert not result.has_nearest_node
        assert not result.has_at_place
