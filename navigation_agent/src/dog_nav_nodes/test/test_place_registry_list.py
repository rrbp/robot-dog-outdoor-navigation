"""Registry catalogue contract; no ROS node, hardware, or motion is created."""
from types import SimpleNamespace
from unittest.mock import Mock

from dog_nav_interfaces.srv import ListPlaces
from dog_nav_nodes import place_registry


def registry():
    return SimpleNamespace(
        places=[], map_dir=None, map_version="", navigation_mode="grid",
        map_meta="/selected/map_meta.yaml", get_logger=lambda: Mock(),
    )


def list_places(state):
    return place_registry.PlaceRegistry.list_places(
        state, ListPlaces.Request(), ListPlaces.Response()
    )


def load(state, monkeypatch, places, version, directory):
    pkg = SimpleNamespace(places=places, map_version=version)
    loader = Mock(return_value=pkg)
    monkeypatch.setattr(place_registry.map_package, "load_grid", loader)
    monkeypatch.setattr(place_registry.map_package, "validate", lambda pkg: [])
    place_registry.PlaceRegistry.load(state, directory)
    loader.assert_called_once_with(state.map_meta)


def test_not_loaded():
    response = list_places(registry())
    assert response.error == "MAP_NOT_LOADED"
    assert response.map_version == ""
    assert list(response.places) == []


def test_loaded_empty_catalogue(monkeypatch):
    state = registry()
    load(state, monkeypatch, [], "empty-v1", "/map/empty")
    response = list_places(state)
    assert response.error == ""
    assert response.map_version == "empty-v1"
    assert list(response.places) == []


def test_complete_place_fields_and_active_map_switch(monkeypatch):
    state = registry()
    records = [
        dict(place_id="gate", name="校门", aliases=["南门"], category="gate",
             description="入口", approach_pose=dict(x=1.25, y=-2.5, yaw=.7),
             area_polygon=[[1, 2, 3], [4, 5]]),
        dict(place_id="road", name="路口", approach_node_id=7),
    ]
    load(state, monkeypatch, records, "selected-v1", "/map/first")
    response = list_places(state)
    assert response.error == "" and response.map_version == "selected-v1"
    assert [p.place_id for p in response.places] == ["gate", "road"]
    gate, road = response.places
    assert gate.name == "校门" and gate.aliases == ["南门"]
    assert gate.category == "gate" and gate.description == "入口"
    assert gate.has_approach_pose and not gate.has_approach_node
    assert (gate.approach_pose.x, gate.approach_pose.y, gate.approach_pose.theta) == (1.25, -2.5, .7)
    assert [(p.x, p.y, p.z) for p in gate.area_polygon.points] == [(1., 2., 3.), (4., 5., 0.)]
    assert road.has_approach_node and road.approach_node_id == 7
    assert not road.has_approach_pose
    load(state, monkeypatch, [dict(place_id="next", name="新地点")],
         "selected-v2", "/map/second")
    response = list_places(state)
    assert response.map_version == "selected-v2"
    assert [p.place_id for p in response.places] == ["next"]


def test_failed_load_preserves_last_loaded_catalogue(monkeypatch):
    state = registry()
    load(state, monkeypatch, [dict(place_id="valid", name="有效地点")],
         "valid-v1", "/map/valid")
    monkeypatch.setattr(place_registry.map_package, "load_grid",
                        Mock(side_effect=ValueError("bad package")))
    place_registry.PlaceRegistry.load(state, "/map/rejected")
    response = list_places(state)
    assert response.error == "" and response.map_version == "valid-v1"
    assert state.map_dir == "/map/valid"
    assert [p.place_id for p in response.places] == ["valid"]
