"""Automated tests for BTC cold-start voice/chat auto-relocalization via normal Nav2 FollowPath.

Covers:
1. choose_local_target() selects open direction from 2.5D traversability clouds & avoids obstacles.
2. PlanarProjection continuity across Stage A (identity) -> Stage B (BTC map->odom lock): zero jump in nav_odom->nav_base.
3. Cold-start explicit relocalize blocked when nav_enabled=False (Mode A gate).
4. Cold-start explicit relocalize with nav_enabled=True: arms, sends nav_odom Path to Nav2 /follow_path
   (no custom non-zero Twist), cancels /follow_path & disarms immediately on BTC lock, waits for global Nav2.
5. Cold-start direct navigation ("导航去厨房") with nav_enabled=True: automatically relocalizes via /follow_path,
   waits for stack_ready, and executes preview_route.
6. Cold-start direct navigation blocked when nav_enabled=False.
7. Cold-start pure distance/info queries never move the robot.
8. Already-localized navigation has zero impact (never calls relocalizer).
9. Already-localized auto_relocalize (no motion) vs force_reset=True (calls /localization/clear without revoking nav_enabled).
10. Urgent stop ("停下") during active relocalization immediately cancels /follow_path goal & disarms.
11. Explicit go-intent classifier edge cases.
"""
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "application/web_console"))
sys.path.insert(0, str(ROOT / "application"))
sys.path.insert(0, str(ROOT / "navigation_agent/src/dog_nav_agent"))

import auto_relocalizer as ar_mod
from auto_relocalizer import AutoRelocalizer, CMD_VEL_TOPIC, choose_local_target
from outdoor_navigation.planar_geometry import PlanarProjection
from web_agent import Turn, WebAgent, is_explicit_go_intent


class _FakeClock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=1, nanosec=0))


class _FakeFuture:
    def __init__(self, result=None, *, delayed=False):
        self._result = result
        self._done = not delayed
        self._callbacks = []
        self._lock = threading.Lock()

    def set_result(self, result):
        with self._lock:
            self._result = result
            self._done = True
            cbs = list(self._callbacks)
            self._callbacks.clear()
        for cb in cbs:
            cb(self)

    def add_done_callback(self, fn):
        call_now = False
        with self._lock:
            if self._done:
                call_now = True
            else:
                self._callbacks.append(fn)
        if call_now:
            fn(self)

    def result(self):
        return self._result


class _FakeGoalHandle:
    def __init__(self, goal, *, accepted=True, on_cancel=None):
        self.goal = goal
        self.accepted = accepted
        self.canceled = False
        self.on_cancel = on_cancel
        self.result_future = _FakeFuture(delayed=True)

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.canceled = True
        if self.on_cancel:
            self.on_cancel(self)
        if not self.result_future._done:
            self.result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        return _FakeFuture(SimpleNamespace())


class _FakeFollowPathClient:
    def __init__(self, *, ready=True, on_goal=None):
        self.ready = ready
        self.on_goal = on_goal
        self.goals = []
        self.handles = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        self.goals.append(goal)
        gh = _FakeGoalHandle(goal, accepted=True)
        self.handles.append(gh)
        if self.on_goal:
            self.on_goal(goal, gh)
        return _FakeFuture(gh)


class _FakeClient:
    def __init__(self, name, *, ready=True, success=True, message="ok"):
        self.name = name
        self.ready = ready
        self.success = success
        self.message = message
        self.calls = 0

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, timeout_sec=1.0):
        return self.ready

    def call_async(self, req):
        self.calls += 1
        return _FakeFuture(SimpleNamespace(success=self.success, message=self.message))


class _FakePublisher:
    def __init__(self, topic):
        self.topic = topic
        self.messages = []

    def publish(self, msg):
        self.messages.append((float(msg.linear.x), float(msg.angular.z)))


class _FakeNode:
    def __init__(self):
        self.publishers = {}
        self.clients = {}
        self.subscriptions = {}

    def get_clock(self):
        return _FakeClock()

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePublisher(topic)
        self.publishers[topic] = pub
        return pub

    def create_client(self, srv_type, name):
        cli = _FakeClient(name)
        self.clients[name] = cli
        return cli

    def create_subscription(self, msg_type, topic, cb, qos):
        self.subscriptions[topic] = cb
        return SimpleNamespace(topic=topic)


class _FakeBridge:
    def __init__(self, *, localized=False):
        self.node = _FakeNode()
        self.localized = localized
        self.stage = "STAGE_B_TRACKING" if localized else "STAGE_A_SEARCHING"
        self.travel_m = 0.0
        self.double_lock_hits = 2 if localized else 0
        self.clear_calls = 0

    def snapshot(self):
        if self.localized:
            return {
                "localization": {
                    "navigation_state": "OK",
                    "stage": "STAGE_B_TRACKING",
                    "travel_m": self.travel_m,
                    "double_lock_hits": 2,
                },
                "current_pose": {"x": 1.0, "y": 2.0, "yaw": 0.0, "frame": "map", "stamp": 1.0},
                "stage": "STAGE_B_TRACKING",
                "travel_m": self.travel_m,
                "double_lock_hits": 2,
            }
        return {
            "localization": {
                "navigation_state": "DEGRADED",
                "stage": self.stage,
                "travel_m": self.travel_m,
                "double_lock_hits": self.double_lock_hits,
            },
            "current_pose": None,
            "stage": self.stage,
            "travel_m": self.travel_m,
            "double_lock_hits": self.double_lock_hits,
        }

    def clear_localization(self):
        self.clear_calls += 1
        self.localized = False
        self.stage = "STAGE_A_SEARCHING"
        self.travel_m = 0.0
        self.double_lock_hits = 0
        return "cleared"


class _FakeWorkflow:
    def __init__(self, *, nav_enabled=True, phase="ready", mode="localization", inputs_phase="running"):
        self.nav_enabled = nav_enabled
        self.phase = phase
        self.mode = mode
        self.inputs_phase = inputs_phase
        self.meta_path = None

    def snapshot(self):
        return {
            "session_id": "sess-1",
            "map_id": "map-1",
            "map_version": "v1",
            "phase": self.phase,
            "mode": self.mode,
            "nav_enabled": self.nav_enabled,
            "inputs": {"phase": self.inputs_phase},
        }


class _FakeField:
    def __init__(self, *, stack_ready=False, localized=False):
        self.lock = threading.Lock()
        self.stack_ready = stack_ready
        self.armed = False
        self.revoked = False
        self.pause_inflight = 0
        self.pause_order = 0
        self.session = "sess-1"
        self.events = []
        self.robot = SimpleNamespace(
            localization_state="OK" if localized else "DEGRADED",
            active_task_id="",
        )
        self.pause_calls = 0

    def snapshot(self):
        return {
            "stack_ready": self.stack_ready,
            "armed": self.armed,
            "ready": self.stack_ready,
        }

    def configuration_epoch(self):
        return 1

    def begin_priority_pause(self, text, source, order):
        self.pause_calls += 1
        return 1

    def priority_pause(self, seq, epoch=1):
        return {"success": True, "message": "已暂停导航并解除底盘控制。"}


class _FakeRosBackend:
    def __init__(self):
        self.preview_calls = []
        self.motion = _FakeClient("/nav_executive/agent_motion")
        self.timeout_s = 2.0

    def call(self, name, args):
        if name == "preview_route":
            self.preview_calls.append(dict(args))
            return {"length_m": 12.5, "est_duration_s": 18.0, "error": ""}
        raise AssertionError(f"Unexpected ROS backend call: {name}")


def _build_env(monkeypatch, *, localized=False, stack_ready=False, nav_enabled=True, lock_at_dist_m=1.2):
    monkeypatch.setattr(ar_mod, "_announce_voice", lambda text: None)
    monkeypatch.setattr(ar_mod, "LEG_DWELL_S", 0.05)

    bridge = _FakeBridge(localized=localized)
    workflow = _FakeWorkflow(nav_enabled=nav_enabled)
    field = _FakeField(stack_ready=stack_ready, localized=localized)

    sim_state = {"x": 0.0, "y": 0.0, "yaw": 0.0, "dist": 0.0}
    fake_fp = _FakeFollowPathClient(ready=True)
    monkeypatch.setattr(ar_mod, "ActionClient", lambda node, action_type, name: fake_fp)
    reloc = AutoRelocalizer(ROOT, bridge, workflow, field=field)

    def refresh_sensors():
        now = time.monotonic()
        with reloc._data_lock:
            reloc._latest_nav_odom = (now, (sim_state["x"], sim_state["y"]), sim_state["yaw"])
            reloc._latest_base = (
                now,
                SimpleNamespace(connected=True, ready=True, fault="", basic_state=4, roll_deg=0.5, pitch_deg=0.5),
            )

    refresh_sensors()

    def on_follow_path_goal(goal, gh):
        def _simulate_mppi():
            poses = goal.path.poses
            for ps in poses[1:]:
                if gh.canceled:
                    return
                time.sleep(0.02)
                nx, ny = float(ps.pose.position.x), float(ps.pose.position.y)
                step = float(np.hypot(nx - sim_state["x"], ny - sim_state["y"]))
                sim_state["x"], sim_state["y"] = nx, ny
                sim_state["dist"] += step
                bridge.travel_m = sim_state["dist"]
                refresh_sensors()
                if lock_at_dist_m is not None and not bridge.localized and sim_state["dist"] >= lock_at_dist_m:
                    bridge.localized = True
                    bridge.stage = "STAGE_B_TRACKING"
                    field.robot.localization_state = "OK"

                    def _activate_global_nav():
                        time.sleep(0.05)
                        field.stack_ready = True

                    threading.Thread(target=_activate_global_nav, daemon=True).start()
                    return
            if not gh.canceled:
                gh.result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))

        threading.Thread(target=_simulate_mppi, daemon=True).start()

    fake_fp.on_goal = on_follow_path_goal

    app = SimpleNamespace(
        root=ROOT,
        control=threading.Lock(),
        closing=threading.Event(),
        bridge=bridge,
        workflow=workflow,
        field=field,
        relocalizer=reloc,
    )
    agent = WebAgent(app)
    ros_backend = _FakeRosBackend()
    agent.ros = ros_backend
    return app, agent, ros_backend, bridge, workflow, field, reloc, fake_fp, sim_state


def test_choose_local_target_avoids_obstacle_wall_and_never_picks_rear_blind_zone():
    # Semi-circular obstacle wall covering entire forward +-90 deg at radius 0.9 m, rear completely empty!
    angs = np.linspace(-np.pi / 2.0, np.pi / 2.0, 61)
    obs = np.column_stack((0.9 * np.cos(angs), 0.9 * np.sin(angs), np.zeros_like(angs))).astype(np.float32)
    # Must return None (triggering safe in-place turn) rather than picking unseen rear blind zone!
    assert choose_local_target((0.0, 0.0), 0.0, obs, None, []) is None

    # Narrow obstacle directly ahead at x = 0.9 m, y in [-0.4, 0.4] -> picks open forward-diagonal within +-75 deg
    ys = np.linspace(-0.4, 0.4, 17)
    obs2 = np.column_stack((np.full_like(ys, 0.9), ys, np.zeros_like(ys))).astype(np.float32)
    choice = choose_local_target((0.0, 0.0), 0.0, obs2, None, [])
    assert choice is not None
    tx, ty, theta, dist = choice
    assert dist >= 2.0
    assert 0.35 <= abs(theta) <= np.radians(76.0), f"Must stay inside forward +-75 deg FoV, got theta={np.degrees(theta):.1f} deg"


def test_choose_local_target_caps_distance_to_confirmed_free_ground():
    # Confirmed free ground only extends to x = 1.6 m ahead; beyond 1.6 m is unseen void (no obstacles, no free pts)
    xs = np.linspace(0.45, 1.60, 14)
    ys = np.linspace(-0.4, 0.4, 9)
    gx, gy = np.meshgrid(xs, ys)
    free = np.column_stack((gx.ravel(), gy.ravel(), np.zeros(gx.size))).astype(np.float32)
    choice = choose_local_target((0.0, 0.0), 0.0, None, free, [])
    assert choice is not None
    _, _, theta, dist = choice
    assert abs(theta) <= 0.3
    assert 1.3 <= dist <= 1.75, f"Should cap to confirmed_free extent (~1.6m), got {dist:.2f}m"


def test_planar_projection_zero_jump_from_stage_a_to_stage_b():
    proj = PlanarProjection(velocity_window=0.0)
    # Stage A: identity map alignment
    r1 = proj.project(
        1.0, np.array([2.0, 0.5, 0.0]), Rotation.from_euler("z", 0.2),
        Rotation.identity(), np.zeros(3), np.array([0.4, 0.0, 0.0]), np.zeros(3),
    )
    # Stage B: BTC locks with non-trivial map->odom (yaw=1.2 rad, translation=[10, -5, 0])
    r_btc = Rotation.from_euler("z", 1.2)
    t_btc = np.array([10.0, -5.0, 0.0])
    r2 = proj.project(
        1.05, np.array([2.02, 0.5, 0.0]), Rotation.from_euler("z", 0.2),
        r_btc, t_btc, np.array([0.4, 0.0, 0.0]), np.zeros(3),
    )
    # nav_odom->nav_base position & yaw must remain completely continuous!
    assert np.allclose(r2["position"], np.array([2.02, 0.5]), atol=1e-6)
    assert abs(r2["yaw"] - 0.2) < 1e-6
    # map->nav_odom correction must reproduce exact map_position
    c_rot = Rotation.from_euler("z", r2["correction_yaw"])
    reconstructed = c_rot.apply([r2["position"][0], r2["position"][1], 0.0])[:2] + r2["correction_xy"]
    assert np.allclose(reconstructed, r2["map_position"][:2], atol=1e-6)


def test_is_explicit_go_intent_cases():
    for go_text in ("去厨房", "导航去东门", "带我去教学楼", "前往南门", "回办公室", "返回起点"):
        assert is_explicit_go_intent(go_text), f"Expected go intent for {go_text!r}"
    for query_text in (
        "去厨房有多远",
        "去东门要多久",
        "怎么去厨房",
        "厨房在哪",
        "预览去厨房的路线",
        "别去厨房",
        "找到自己位置",
        "定位一下",
        "",
    ):
        assert not is_explicit_go_intent(query_text), f"Expected non-go for {query_text!r}"


def test_cold_start_explicit_relocalize_blocked_without_nav_enabled(monkeypatch):
    app, agent, _, bridge, _, _, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=False
    )
    turn = Turn(agent, "c1", {"order": 1, "text": "找到自己位置"}, threading.Event())
    res = turn.call("auto_relocalize", {"action": "start"})
    assert res["success"] is False
    assert "开启导航" in res["error"]
    assert bridge.node.clients["/lite3_base_bridge/arm"].calls == 0
    assert len(fake_fp.goals) == 0


def test_cold_start_explicit_relocalize_uses_nav2_follow_path(monkeypatch):
    app, agent, _, bridge, _, field, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True
    )
    turn = Turn(agent, "c1", {"order": 1, "text": "找到自己位置，定位"}, threading.Event())
    res = turn.call("auto_relocalize", {"action": "start"})

    assert res["success"] is True
    assert res["localized"] is True
    assert res["nav_ready"] is True
    assert res["stage"] == "btc_locked"
    assert bridge.node.clients["/lite3_base_bridge/arm"].calls == 1
    assert bridge.node.clients["/lite3_base_bridge/disarm"].calls >= 1

    # Must drive via Nav2 /follow_path in nav_odom, NEVER publishing custom non-zero Twist directly
    assert len(fake_fp.goals) >= 1
    g = fake_fp.goals[0]
    assert g.path.header.frame_id == "nav_odom"
    assert g.controller_id == "FollowPath"
    assert g.goal_checker_id == "general_goal_checker"
    assert fake_fp.handles[0].canceled is True, "Must cancel /follow_path immediately when BTC locks"
    assert all(m == (0.0, 0.0) for m in bridge.node.publishers[CMD_VEL_TOPIC].messages)


def test_cold_start_direct_navigation_relocalizes_then_previews(monkeypatch):
    app, agent, ros_backend, bridge, _, field, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True
    )
    turn = Turn(agent, "c1", {"order": 1, "text": "导航去厨房"}, threading.Event())
    res = turn.call("preview_route", {"place_id": "kitchen"})

    assert res.get("error") == ""
    assert res["length_m"] == 12.5
    assert ros_backend.preview_calls == [{"place_id": "kitchen"}]
    assert bridge.localized is True
    assert field.stack_ready is True
    assert len(fake_fp.goals) >= 1
    assert bridge.node.clients["/lite3_base_bridge/disarm"].calls >= 1


def test_cold_start_direct_navigation_blocked_without_nav_enabled(monkeypatch):
    app, agent, ros_backend, bridge, _, _, _, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=False
    )
    turn = Turn(agent, "c1", {"order": 1, "text": "去厨房"}, threading.Event())
    res = turn.call("preview_route", {"place_id": "kitchen"})

    assert "开启导航" in res["error"]
    assert ros_backend.preview_calls == []
    assert len(fake_fp.goals) == 0


def test_cold_start_pure_distance_query_never_moves_robot(monkeypatch):
    app, agent, ros_backend, bridge, _, _, _, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True
    )
    turn = Turn(agent, "c1", {"order": 1, "text": "去厨房有多远"}, threading.Event())
    res = turn.call("preview_route", {"place_id": "kitchen"})

    assert "尚未完成定位" in res["error"]
    assert ros_backend.preview_calls == []
    assert len(fake_fp.goals) == 0


def test_already_localized_navigation_zero_impact(monkeypatch):
    app, agent, ros_backend, bridge, _, _, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=True, stack_ready=True, nav_enabled=True
    )
    called = {"run": 0}
    monkeypatch.setattr(reloc, "run", lambda **kw: called.__setitem__("run", called["run"] + 1))

    turn = Turn(agent, "c1", {"order": 1, "text": "去厨房"}, threading.Event())
    res = turn.call("preview_route", {"place_id": "kitchen"})

    assert res["length_m"] == 12.5
    assert called["run"] == 0
    assert len(fake_fp.goals) == 0
    assert ros_backend.preview_calls == [{"place_id": "kitchen"}]


def test_already_localized_relocalize_and_force_reset(monkeypatch):
    app, agent, _, bridge, workflow, field, reloc, fake_fp, sim_state = _build_env(
        monkeypatch, localized=True, stack_ready=True, nav_enabled=False
    )
    turn1 = Turn(agent, "c1", {"order": 1, "text": "定位一下"}, threading.Event())
    res1 = turn1.call("auto_relocalize", {"action": "start", "force_reset": False})
    assert res1["success"] is True
    assert res1["stage"] == "already_localized"
    assert bridge.clear_calls == 0
    assert len(fake_fp.goals) == 0

    workflow.nav_enabled = True
    field.stack_ready = False
    sim_state["dist"] = 0.0
    turn2 = Turn(agent, "c1", {"order": 2, "text": "清除定位重新找位置"}, threading.Event())
    res2 = turn2.call("auto_relocalize", {"action": "start", "force_reset": True})
    assert res2["success"] is True
    assert res2["stage"] == "btc_locked"
    assert bridge.clear_calls == 1
    assert workflow.nav_enabled is True
    assert len(fake_fp.goals) >= 1
    assert bridge.node.clients["/lite3_base_bridge/disarm"].calls >= 1


def test_urgent_stop_cancels_active_follow_path_and_disarms(monkeypatch):
    app, agent, _, bridge, _, _, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True, lock_at_dist_m=None
    )
    out = {}

    def _worker():
        turn = Turn(agent, "c1", {"order": 1, "text": "找到自己位置"}, threading.Event())
        out["res"] = turn.call("auto_relocalize", {"action": "start"})

    t = threading.Thread(target=_worker, daemon=True)
    t.start()

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if reloc.is_active() and len(fake_fp.handles) > 0:
            break
        time.sleep(0.02)
    assert reloc.is_active() and len(fake_fp.handles) > 0

    stop_turn = Turn(agent, "c1", {"order": 2, "text": "停下"}, threading.Event())
    reply = agent.reply(agent.conversation("c1"), stop_turn, True, {"text": "停下", "source": "voice"}, lambda _: None)
    t.join(timeout=5.0)
    assert not t.is_alive()
    assert "自动重定位" in reply
    assert out["res"]["success"] is False
    assert out["res"]["stage"] == "canceled"
    assert fake_fp.handles[0].canceled is True
    assert bridge.node.clients["/lite3_base_bridge/disarm"].calls >= 1
    assert bridge.node.publishers[CMD_VEL_TOPIC].messages[-1] == (0.0, 0.0)


def test_traversability_fallback_matches_rotated_nav_odom_after_clear():
    from outdoor_navigation.local_traversability_25d import transform_to_hybrid
    # Suppose Stage B previously locked at yaw=+90 deg, then /localization/clear reset to Stage A:
    # nav_odom is rotated +90 deg relative to odom, so delta_yaw = +pi/2 and t_odom_nav = R_z(-pi/2).
    delta_yaw = np.pi / 2.0
    r_odom_nav = Rotation.from_euler("z", -delta_yaw)
    r_odom_sensor = Rotation.identity()
    p_odom_sensor = np.array([1.0, 0.0, 0.44])
    pts_sensor = np.array([[2.0, 0.0, -0.44]])  # point at (3.0, 0.0, 0.0) in odom
    hybrid = transform_to_hybrid(
        pts_sensor, r_odom_sensor, p_odom_sensor, r_odom_nav, np.zeros(3), r_odom_sensor, p_odom_sensor
    )
    # In nav_odom (rotated +90 deg from odom), (3.0, 0.0) must map to (0.0, 3.0) with z=0.0!
    assert np.allclose(hybrid[0], [0.0, 3.0, 0.0], atol=1e-6)


def test_stale_cancel_event_does_not_abort_subsequent_wait_nav_ready(monkeypatch):
    app, agent, ros_backend, bridge, _, field, reloc, _, _ = _build_env(
        monkeypatch, localized=True, stack_ready=False, nav_enabled=True
    )
    # Simulate a previously canceled relocalize leaving cancel_event set
    reloc.cancel_event.set()

    def _activate():
        time.sleep(0.05)
        field.stack_ready = True

    threading.Thread(target=_activate, daemon=True).start()
    turn = Turn(agent, "c1", {"order": 1, "text": "去厨房"}, threading.Event())
    res = turn.call("preview_route", {"place_id": "kitchen"})
    assert res.get("error") == ""
    assert res["length_m"] == 12.5


def test_cold_start_disambiguation_followup_preserves_go_intent(monkeypatch):
    app, agent, ros_backend, bridge, _, field, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True
    )
    chat = agent.conversation("c1")
    # Simulate Turn 1 ("去东门") hitting ambiguous find_place
    chat.pending_go_intent = True
    # Turn 2: user replies just "东门"
    with agent.request("c1", {"order": 2, "text": "东门"}) as (_, turn2, _):
        assert turn2.inherited_go is True
        assert chat.pending_go_intent is False
        res = turn2.call("preview_route", {"place_id": "east_gate"})
    assert res.get("error") == ""
    assert len(fake_fp.goals) >= 1
    assert ros_backend.preview_calls == [{"place_id": "east_gate"}]


def test_voice_turn_never_calls_announce_or_breaks_external_reply_prefix(monkeypatch):
    from application.voice.external_reply import ExternalReply
    announced = []
    app, agent, ros_backend, bridge, _, field, reloc, fake_fp, _ = _build_env(
        monkeypatch, localized=False, stack_ready=False, nav_enabled=True
    )
    # Re-patch _announce_voice to fail loudly if ever called during an agent turn
    monkeypatch.setattr(ar_mod, "_announce_voice", lambda text: announced.append(text))

    ext = ExternalReply()
    turn = Turn(agent, "c1", {"order": 1, "text": "找到自己位置", "source": "voice"}, threading.Event())
    turn.progress = lambda text: ext.update(text, False)

    res = turn.call("auto_relocalize", {"action": "start"})
    assert res["success"] is True
    assert announced == [], f"Must never call /announce during active voice turn, got {announced}"
    # Subsequent final LLM reply must still satisfy ExternalReply monotonic prefix invariant
    ext.update("已经找到当前位置，定位完成，可以开始导航了。", True)
    assert ext.finished is True
