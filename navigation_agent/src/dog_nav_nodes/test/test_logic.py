"""Unit tests for the ROS-free logic of place_registry / nav_executive. Run: python3 -m pytest src/dog_nav_nodes/test"""
import json
import math
import os
import shutil

import pytest
from dog_nav_map import map_package

from dog_nav_nodes import geometry, roads, textmatch
from dog_nav_nodes.tasks import TaskRecord, progress_text

SAMPLE = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "maps", "sample", "current")


@pytest.fixture(scope="module")
def pkg():
    p = map_package.load(SAMPLE)
    assert map_package.validate(p) == []
    return p


# ---------------------------------------------------------------- find_place matching
def place_items(pkg):
    return [(p["place_id"], p["name"], p.get("aliases", [])) for p in pkg.places]


@pytest.mark.parametrize("query,place_id,how", [
    ("东门", "east_gate", "exact_name"),
    ("学校东门", "east_gate", "alias"),
    ("饭堂", "canteen", "alias"),
    ("带我去图书馆", "library", "fuzzy"),
    ("东门口", "east_gate", "fuzzy"),
])
def test_find_place_best(pkg, query, place_id, how):
    top, ambiguous = textmatch.rank(query, place_items(pkg), 0.6, 0.1)
    assert top[0][0] == place_id and top[0][2] == how
    assert not ambiguous


def test_find_place_not_found(pkg):
    top, ambiguous = textmatch.rank("体育馆", place_items(pkg), 0.6, 0.1)
    assert top == [] and not ambiguous


def test_find_place_ambiguous(pkg):
    top, ambiguous = textmatch.rank("门", place_items(pkg), 0.6, 0.1)
    assert {t[0] for t in top[:2]} == {"east_gate", "west_gate"} and ambiguous


def test_find_place_at_most_three():
    items = [(str(i), f"教学楼{i}", []) for i in range(6)]
    top, ambiguous = textmatch.rank("教学楼", items, 0.6, 0.1)
    assert len(top) == 3 and ambiguous


# ---------------------------------------------------------------- find_road segments
def test_segments(pkg):
    segs = {s["name"]: s for s in roads.build_segments(pkg.nodes, pkg.edges)}
    central = segs["中央大道"]
    assert central["edge_ids"] == [104, 105, 106, 107]          # both directions, waypoint 12 merged
    assert sorted(central["end_node_names"]) == sorted(["中心路口", "东区路口"])
    assert central["road_class"] == "sidewalk"
    assert len([s for s in roads.build_segments(pkg.nodes, pkg.edges) if s["name"] == "北侧林荫道"]) == 1


def test_segments_split_at_junction():
    nodes = {i: {"x": float(i), "y": 0.0, "metadata": {"class": c, "name": n}}
             for i, c, n in [(1, "gate", "A"), (2, "junction", "B"), (3, "endpoint", "C")]}
    edges = {10: {"startid": 1, "endid": 2, "metadata": {"name": "长路"}},
             11: {"startid": 2, "endid": 1, "metadata": {"name": "长路"}},
             12: {"startid": 2, "endid": 3, "metadata": {"name": "长路"}}}
    segs = roads.build_segments(nodes, edges)
    assert sorted(s["edge_ids"] for s in segs) == [[10, 11], [12]]


# ---------------------------------------------------------------- geometry
def test_match_edge_direction(pkg):
    # on 中央大道 between nodes 4 (3,1.3) and 12 (7.5,1.3)
    assert geometry.match_edge(5.0, 1.4, 0.0, pkg.nodes, pkg.edges, 3.0) == 104          # heading east: 4->12
    assert geometry.match_edge(5.0, 1.4, math.pi, pkg.nodes, pkg.edges, 3.0) == 105      # heading west: 12->4
    assert geometry.match_edge(30.0, 30.0, 0.0, pkg.nodes, pkg.edges, 3.0) is None       # too far


def test_polygon():
    sq = [[0, 0], [2, 0], [2, 2], [0, 2]]
    assert geometry.point_in_polygon(1, 1, sq) and not geometry.point_in_polygon(3, 1, sq)
    assert geometry.segment_intersects_polygon((-1, 1), (3, 1), sq)        # crosses, no endpoint inside
    assert not geometry.segment_intersects_polygon((-1, 3), (3, 3), sq)
    assert not geometry.segment_intersects_polygon((0, 0), (1, 1), [])


# ---------------------------------------------------------------- task record / status fields
def test_progress_text():
    assert progress_text("中央大道", 234.0, 0) == "正在中央大道，剩余约230米"
    assert progress_text("", 236.0, 0) == "剩余约240米"
    assert progress_text("东门路", 4.0, 2) == "正在东门路，剩余约0米；已尝试恢复2次"


def test_blocked_task_status_and_cancel():
    task = TaskRecord("test", "pillar", "中部石柱", now=0.0)
    task.phase = "WAITING_OBSTACLE"
    assert task.fields(9.0)["state"] == "ACTIVE"
    assert "每 3 秒重试" in task.fields(9.0)["progress_text"]
    task.finished("CANCELED", 0, "", now=10.0)
    assert task.fields(14.0)["progress_text"] == "任务已取消。"


def test_task_lifecycle_success():
    t = TaskRecord("t1", "east_gate", "东门", now=100.0)
    f = t.fields(now=100.0)
    assert f["state"] == "ACTIVE" and not f["has_feedback"] and "规划" in f["progress_text"] and not f["has_current_edge"]
    ev = t.feedback(3.0, 120.0, 30.0, 0, 104, "中央大道")
    assert [e[0] for e in ev] == ["edge_changed"]
    ev = t.feedback(5.0, 110.0, 28.0, 1, 104, "中央大道")
    assert [e[0] for e in ev] == ["recovery"]
    f = t.fields(now=110.0)
    assert f["elapsed_s"] == 10.0 and f["navigation_time_s"] == 5.0 and f["distance_remaining_m"] == 110.0
    assert f["eta_s"] == 28.0 and f["recoveries"] == 1 and f["current_edge_id"] == 104
    assert f["progress_text"] == "正在中央大道，剩余约110米；已尝试恢复1次"
    etype, detail = t.finished("SUCCEEDED", 0, "", now=150.0)
    assert etype == "task_finished" and detail["state"] == "SUCCEEDED" and "failure_reason" not in detail
    f = t.fields(now=999.0)
    assert f["state_since"] == 150.0 and f["elapsed_s"] == 50.0 and not f["has_last_error"]


def test_task_failures():
    t = TaskRecord("t2", "library", "图书馆", now=0.0)
    t.finished("ABORTED", 205, "Failed to make progress", now=5.0)
    f = t.fields(now=5.0)
    assert f["state"] == "FAILED" and f["failure_reason"] == "NAV2_ABORTED:PLANNING"
    assert f["has_last_error"] and f["last_error_code"] == 205 and f["last_error_msg"] == "Failed to make progress"

    t = TaskRecord("t3", "library", "图书馆", now=0.0)
    t.cancel_reason = "LOCALIZATION_LOST"
    t.finished("CANCELED", 0, "", now=6.0)
    assert t.state == "FAILED" and t.failure_reason == "LOCALIZATION_LOST"

    t = TaskRecord("t4", "library", "图书馆", now=0.0)
    t.finished("CANCELED", 0, "", now=1.0)
    assert t.state == "CANCELED" and t.failure_reason == ""

    t = TaskRecord("t5", "library", "图书馆", now=0.0)
    t.rejected(now=0.5)
    assert t.state == "FAILED" and t.failure_reason == "GOAL_REJECTED"

    t = TaskRecord("t6", "library", "图书馆", now=0.0)      # stale BT error code on success is not reported
    _, detail = t.finished("SUCCEEDED", 405, "", now=2.0)
    assert not t.has_last_error and "error_code" not in detail


def test_base_fault_cancel_is_a_failure():
    t = TaskRecord("t7", "library", "图书馆", now=0.0)
    t.cancel_reason = "BASE_FAULT"
    _, detail = t.finished("CANCELED", 0, "", now=1.0)
    assert t.state == "FAILED" and detail["failure_reason"] == "BASE_FAULT"


# ---------------------------------------------------------------- map package validation
def test_validator_rejects_broken_copy(tmp_path, pkg):
    d = tmp_path / "broken"
    shutil.copytree(os.path.realpath(SAMPLE), d)
    places = json.loads((d / "places.json").read_text(encoding="utf-8"))
    places["places"][0]["approach_node_id"] = 777
    (d / "places.json").write_text(json.dumps(places, ensure_ascii=False), encoding="utf-8")
    problems = map_package.validate(map_package.load(str(d)))
    assert any("777" in p for p in problems)


# ---------------------------------------------------------------- forbidden edge classes (stairs)
def test_routable_graph_removes_stairs_only(tmp_path, pkg):
    path, removed = map_package.routable_graph(SAMPLE, ["stairs"], cache_dir=str(tmp_path))
    stairs = sorted(i for i, e in pkg.edges.items() if e["metadata"].get("class") == "stairs")
    assert stairs and sorted(removed) == stairs                      # sample-v2 has the 看台 stairs
    graph = json.load(open(path, encoding="utf-8"))
    edge_ids = {f["properties"]["id"] for f in graph["features"] if "startid" in f["properties"]}
    assert edge_ids == set(pkg.edges) - set(stairs)
    assert len([f for f in graph["features"] if "startid" not in f["properties"]]) == len(pkg.nodes)
    assert os.path.realpath(SAMPLE) not in os.path.realpath(path)    # the map package is not modified


def test_only_via_forbidden(pkg):
    # node 11 = 食堂门口, 16 = 看台 (stairs only), 15 = west waypoint, 9 = 东门
    assert roads.only_via_forbidden(pkg.edges, 15, 16, ["stairs"])
    assert not roads.only_via_forbidden(pkg.edges, 15, 9, ["stairs"])          # reachable normally
    assert not roads.only_via_forbidden(pkg.edges, 15, 16, [""])               # nothing forbidden
    ramp = [i for i, e in pkg.edges.items() if e["metadata"].get("name") == "食堂路"]
    assert not roads.only_via_forbidden(pkg.edges, 15, 16, ["stairs"], closed=ramp)   # closed road, not stairs


def test_routable_graph_without_forbidden_classes_is_the_package_file(tmp_path):
    path, removed = map_package.routable_graph(SAMPLE, [""], cache_dir=str(tmp_path))
    assert removed == [] and path == os.path.join(os.path.realpath(SAMPLE), "route_graph.geojson")
