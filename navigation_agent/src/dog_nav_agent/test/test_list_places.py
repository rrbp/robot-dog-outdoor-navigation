"""Listing places is a grounded read-only lookup, never navigation authorization."""
import json
from types import SimpleNamespace

import pytest

from test_agent import AgentCore, FakeLLM, PARAMS, make
from dog_nav_agent.guard import Guard
from dog_nav_agent.tools import TOOLS


def test_list_places_schema_has_no_parameters():
    schema = next(t['function']['parameters'] for t in TOOLS if t['function']['name'] == 'list_places')
    assert schema == {'type': 'object', 'properties': {}, 'required': []}


@pytest.mark.parametrize('result', [
    {'map_version': 'actual-map', 'places': [
        {'place_id': 'a', 'name': '实测标注甲', 'navigation_ready': True},
        {'place_id': 'b', 'name': '现场乙点', 'navigation_ready': False}]},
    {'map_version': 'empty', 'places': []},
    {'map_version': '', 'places': [], 'error': '注册服务不可用'},
])
def test_list_result_goes_to_qwen_without_replacing_reply_or_authorizing_navigation(result):
    class Backend:
        def __init__(self):
            self.calls = []

        def call(self, name, args):
            self.calls.append((name, args))
            assert name == 'list_places' and args == {}
            return result

    backend = Backend()
    agent = AgentCore(backend, FakeLLM([[('list_places', {})], '图书馆和食堂都能去。']), PARAMS)
    out = agent.user_turn('地图有哪些地点，我不知道去哪')
    assert out['reply'] == '图书馆和食堂都能去。'
    assert backend.calls == [('list_places', {})]
    assert agent.llm.seen[-1][-1]['role'] == 'tool'
    assert json.loads(agent.llm.seen[-1][-1]['content']) == result


def test_list_does_not_authorize_ids_or_create_ambiguity():
    guard = Guard(300)
    guard.new_turn()
    guard.record('list_places', {}, {'places': [
        {'place_id': 'a', 'name': '甲', 'navigation_ready': True},
        {'place_id': 'b', 'name': '乙', 'navigation_ready': True}]})
    assert not guard.ambiguous_ids and not guard.place_ids
    for tool in ('get_place_info', 'preview_route', 'start_navigation'):
        assert 'find_place' in guard.check(tool, {'place_id': 'a'})


def test_mock_list_format_including_unconfigured_target():
    _, backend = make([])
    backend.pkg.places = [{'place_id': 'actual', 'name': '实际名称', 'approach_pose': {'x': 0}},
                          {'place_id': 'unset', 'name': '未设点'}]
    assert backend.call('list_places', {}) == {'map_version': backend.pkg.map_version, 'places': [
        {'place_id': 'actual', 'name': '实际名称', 'navigation_ready': True},
        {'place_id': 'unset', 'name': '未设点', 'navigation_ready': False}]}


def test_ros_list_conversion_omits_geometry_and_preserves_error():
    from dog_nav_agent.backend_ros import RosBackend
    response = SimpleNamespace(map_version='actual', error='', places=[
        SimpleNamespace(place_id='a', name='现场甲', has_approach_pose=True),
        SimpleNamespace(place_id='b', name='现场乙', has_approach_pose=False)])
    assert RosBackend._list_places(response) == {'map_version': 'actual', 'places': [
        {'place_id': 'a', 'name': '现场甲', 'navigation_ready': True},
        {'place_id': 'b', 'name': '现场乙', 'navigation_ready': False}]}
    response.error = 'CATALOG_ERROR'
    assert RosBackend._list_places(response)['error'] == 'CATALOG_ERROR'
    assert RosBackend.SERVICES['list_places'][1] == '/place_registry/list_places'
