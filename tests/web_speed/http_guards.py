"""Exercise the real HTTP handler on loopback with stub field and model state."""
import json
from threading import Event, Lock, Thread
from time import monotonic
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from server import Handler, ThreadingHTTPServer


state = dict(phase="field_navigating", session_id="session", map_version="map",
             inputs={"phase": "running"})
calls = []
SESSION_EPOCH = object()
config_started = Event()
release_config = Event()
block_config = Event()
stopped = Event()
context = {"session_id": "session", "map_version": "map"}
speed = {**context, "forward_m_s": .8}
mode = {**context, "high_speed": True}


def set_speed(value, *, epoch):
    assert epoch is SESSION_EPOCH
    calls.append(("speed", value))
    return {"success": True, "forward_m_s": value}


def set_high_speed_mode(enabled, *, epoch):
    assert epoch is SESSION_EPOCH
    if not isinstance(enabled, bool):
        raise ValueError("Expected bool")
    if block_config.is_set():
        config_started.set()
        assert release_config.wait(4)
        if stopped.is_set():
            raise RuntimeError("Configuration session revoked")
    calls.append(("mode", enabled))
    return {"success": True, "high_speed": enabled}


with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as app:
    app.hosts = {"127.0.0.1"}
    app.control = Lock()
    app.field = SimpleNamespace(set_speed=set_speed, set_high_speed_mode=set_high_speed_mode,
                                configuration_epoch=lambda: SESSION_EPOCH)
    app.model = SimpleNamespace(snapshot=lambda: {"phase": "off"})
    app.workflow = SimpleNamespace(closing=Event(), snapshot=lambda: state,
                                   lock=Lock(), stop_field=stopped.set)
    app.field.snapshot = lambda: {}
    app.bridge = SimpleNamespace(snapshot=lambda: {})
    app.use_sim_time = app.local_control = False
    app.field_owner = "test-owner"
    app.field_deadline = monotonic() + 20
    host, port = app.server_address
    worker = Thread(target=app.serve_forever)
    worker.start()
    try:
        def post(action, data, owner="test-owner"):
            url = f"http://{host}:{port}/api/v1/field/{action}"
            request = Request(url, data=json.dumps(data).encode(), headers={
                "Content-Type": "application/json", "X-Console-Client": owner,
            })
            try:
                with urlopen(request, timeout=5) as response:
                    return response.status, json.load(response)
            except HTTPError as error:
                return error.code, json.load(error)

        for action, payload in (("speed", speed), ("mode", mode)):
            assert post(action, payload, "other-owner")[0] == 403
            assert post(action, {**payload, "session_id": "stale"})[0] == 409
            assert post(action, {**payload, "map_version": "old"})[0] == 409
            state["phase"] = "field_starting"
            assert post(action, payload)[0] == 409
            state["phase"] = "field_navigating"
            state["inputs"]["phase"] = "stopped"
            assert post(action, payload)[0] == 409
            state["inputs"]["phase"] = "running"
            app.field_deadline = monotonic() - 1
            assert post(action, payload)[0] == 403
            app.field_deadline = monotonic() + 20
        assert calls == []
        assert post("mode", {**mode, "high_speed": "true"})[0] == 400
        assert post("speed", speed) == (200, {"success": True, "forward_m_s": .8})
        assert post("mode", mode) == (200, {"success": True, "high_speed": True})
        assert post("mode", {**mode, "high_speed": False}) == (200, {"success": True, "high_speed": False})
        assert calls == [("speed", .8), ("mode", True), ("mode", False)]

        block_config.set()
        response = []
        configure = Thread(target=lambda: response.append(post("mode", mode)))
        configure.start()
        try:
            assert config_started.wait(2)
            state_request = Request(f"http://{host}:{port}/api/v1/state",
                                    headers={"X-Console-Client": "test-owner"})
            previous_deadline = app.field_deadline
            with urlopen(state_request, timeout=2) as reply:
                assert json.load(reply)["field"]["owner"]
            assert app.field_deadline != previous_deadline
            assert post("stop", {"session_id": "stale"}, "other-owner") == (202, {"accepted": True})
            assert stopped.is_set() and app.field_owner is None
        finally:
            release_config.set()
            configure.join(timeout=5)
        assert response and response[0][0] == 409, response
    finally:
        app.shutdown()
        worker.join()
print("HTTP owner, lease, map, session and live inputs enforced; status and stop stay responsive.")
