"""Unified HTTP entry point for the RobotDog pure-v2 BTC + 2.5D web console."""
import json
from math import isfinite
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import signal
import sys
from threading import Event, Lock, Thread
from urllib.parse import parse_qs, unquote, urlsplit

ROOT = Path(__file__).parents[2]
STATIC = Path(__file__).with_name("static")
sys.path.insert(0, str(ROOT / "application"))
from map_store import bundle_path, list_maps, read_bundle, save_annotations
from model_runtime import ModelRuntime
from web_agent import WebAgent
from voice_bridge import VoiceService, proxy_websocket
from voice import review as voice_review


class ApiError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def pose_fields(data):
    pose = {key: float(data[key]) for key in ("x", "y", "yaw")}
    if not all(isfinite(value) for value in pose.values()):
        raise ValueError("位姿必须为有限的 x、y 和 yaw")
    return pose


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        if args and isinstance(args[0], str) and args[0].startswith("GET /api/v1/state "):
            return
        super().log_message(format, *args)

    def respond(self, value, status=200, mime="application/json; charset=utf-8", extra_headers=None):
        body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; style-src 'self'; img-src 'self' data: blob:; frame-ancestors 'none'; base-uri 'none'",
        )
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, str(v))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def _root(self) -> Path:
        return getattr(self.server, "root", ROOT)

    def dispatch(self):
        target = urlsplit(self.path)
        try:
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            if origin is not None and host and origin not in (f"http://{host}", f"https://{host}"):
                raise ApiError(403, "工作台只接受同源请求")

            static = {
                "/": ("index.html", "text/html; charset=utf-8"),
                "/console.css": ("console.css", "text/css; charset=utf-8"),
                "/console.js": ("console.js", "text/javascript; charset=utf-8"),
                "/voice-review.js": ("voice-review.js", "text/javascript; charset=utf-8"),
                "/voice.js": ("voice.js", "text/javascript; charset=utf-8"),
            }
            if self.command == "GET" and target.path in static:
                file, mime = static[target.path]
                self.respond((STATIC / file).read_bytes(), mime=mime)
                return
            if not target.path.startswith("/api/v1/"):
                raise ApiError(404, "接口不存在")
            parts = [unquote(part) for part in target.path[len("/api/v1/"):].split("/")]
            if self.command == "GET":
                self.read_api(parts, target.query)
                return

            size = int(self.headers.get("Content-Length", "0"))
            if size < 0 or size > 1024 * 1024:
                raise ApiError(413, "请求体大小超出限制")
            if size == 0:
                data = {}
            else:
                if self.headers.get_content_type() != "application/json":
                    raise ApiError(415, "需要 application/json")
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("请求体必须是 JSON 对象")

            if self.command == "PUT" and len(parts) == 3 and parts[0] == "maps" and parts[2] == "annotations":
                reload_active = False
                with self.server.control:
                    if self.server.workflow:
                        active = self.server.workflow.snapshot()
                        if active.get("nav_enabled") and active.get("map_id") == parts[1]:
                            raise ApiError(409, "请先点击「停止导航（接管）」再保存活动地图的标注")
                        reload_active = (active.get("phase") == "ready" and active.get("map_id") == parts[1])
                    result = save_annotations(bundle_path(self._root(), parts[1]), data)
                if reload_active and self.server.workflow:
                    self.server.workflow.reload_nav_places()
                self.respond(result)
            elif self.command == "POST":
                self.write_api(parts, data)
            else:
                raise ApiError(404, "接口不存在")
        except ApiError as error:
            self.respond({"message": str(error)}, error.status)
        except FileNotFoundError:
            self.respond({"message": "地图或地图文件不存在"}, 404)
        except (ValueError, TypeError, KeyError) as error:
            self.respond({"message": f"请求或地图数据无效：{error}"}, 400)
        except TimeoutError as error:
            self.respond({"message": str(error)}, 504)
        except RuntimeError as error:
            self.respond({"message": str(error)}, 409)

    do_GET = do_PUT = do_POST = dispatch

    def read_api(self, parts, query):
        app = self.server
        root = self._root()
        if parts[0] == "voice-review":
            vr_root = root / "runs/voice_review"
            if len(parts) == 1:
                self.respond({"sessions": voice_review.sessions(vr_root)})
                return
            folder = voice_review.session_path(vr_root, parts[1])
            if len(parts) == 2:
                self.respond(voice_review.detail(folder))
            elif len(parts) == 3 and parts[2] == "clip.wav":
                params = parse_qs(query)
                clip = voice_review.clip(
                    folder, params["track"][0], float(params["start"][0]), float(params["seconds"][0]),
                )
                self.respond(clip, mime="audio/wav")
            else:
                raise ApiError(404, "录音不存在")
            return

        if parts == ["maps"]:
            self.respond({"maps": list_maps(root)})
        elif parts == ["state"]:
            state = {
                "phase": "idle", "mode": "idle", "map_id": None,
                "map_version": None, "session_id": None, "message": "",
                "nav_enabled": False, "nav_startup": {"phase": "idle", "message": ""},
                "mapping_active": False, "mapping_mode": None,
                "inputs": {"phase": "off", "message": "仅浏览与标注", "can_restart": False},
            }
            bridge = {
                "pose": None, "current_pose": None, "localization": None,
                "stage": None, "double_lock_hits": None, "travel_m": None,
                "ov30": None, "rmse": None, "deg_lambda_min": None, "active_tiles": None,
                "mapping_status": None, "live_map_meta": None, "mapping_grid": None,
                "static_map": None, "map_ready": False,
            }
            field = {
                "enabled": app.field is not None, "active": False, "owner": True,
                "ready": False, "stack_ready": False, "armed": False,
                "base_connected": False, "base_ready": False,
                "message": "", "events": [], "path": [],
            }
            with app.control:
                if app.workflow:
                    with app.workflow.lock:
                        state = app.workflow.snapshot()
                        bridge = app.bridge.snapshot() if app.bridge else bridge
                    if app.field and state["phase"] == "ready":
                        field.update(app.field.snapshot(), active=bool(state.get("nav_enabled")), owner=True)
                    if state.get("field_stop_message") and not state.get("nav_enabled"):
                        field["message"] = state["field_stop_message"]
                model = app.model.snapshot()
                voice = app.voice.snapshot()
            models_unloaded = bool(model.get("unloaded")) and voice.get("phase") == "unloaded"
            self.respond({
                **state,
                **bridge,
                "operation_enabled": app.workflow is not None,
                "use_sim_time": app.use_sim_time,
                "field": field,
                "relocalizer": app.relocalizer.snapshot() if getattr(app, "relocalizer", None) else None,
                "voice_models": voice,
                "model": {**model, "enabled": True},
                "models_unloaded": models_unloaded,
            })
        elif parts == ["voice", "ws"]:
            values = {key: value[0] for key, value in parse_qs(query).items()}
            proxy_websocket(self, None, client_id=values.get("client_id"))
        elif parts == ["camera", "preview.jpg"] and app.workflow:
            preview = app.workflow.camera_preview_bytes()
            if preview is None:
                raise ApiError(404, "尚无相机实时预览帧")
            data, _age = preview
            self.respond(data, mime="image/jpeg")
        elif parts == ["traversability.png"] and app.bridge:
            result = app.bridge.traversability_png()
            if result is None:
                self.respond(b"", status=204, mime="image/png")
            else:
                png_bytes, meta = result
                self.respond(png_bytes, mime="image/png", extra_headers={"X-Trav-Meta": json.dumps(meta)})
        elif parts == ["live-map.png"] and app.bridge:
            params = parse_qs(query)
            seq = int(params["seq"][0]) if "seq" in params else None
            result = app.bridge.live_map_png(seq)
            if result is None:
                raise ApiError(404, "尚无当前会话的实时建图预览")
            png_bytes, meta = result
            extra = {"X-Live-Map-Meta": json.dumps(meta)} if meta else None
            self.respond(png_bytes, mime="image/png", extra_headers=extra)
        elif parts[0] == "maps" and len(parts) in (2, 3):
            view, _, raster, overview, _, _ = read_bundle(bundle_path(root, parts[1]))
            if len(parts) == 2:
                self.respond(view)
            elif parts[2] == "overview.png":
                self.respond(overview.read_bytes(), mime="image/png")
            elif parts[2] == "raster.pgm":
                self.respond(raster.read_bytes(), mime="image/x-portable-graymap")
            else:
                raise ApiError(404, "接口不存在")
        else:
            raise ApiError(404, "接口不存在")

    def _require_models_unloaded(self):
        app = self.server
        app.model.require_unloaded()
        if app.voice.snapshot().get("phase") != "unloaded":
            raise ApiError(409, "请先点击「卸载模型」停止语音模型与 Qwen，释放显存后再开始建图。")

    def write_api(self, parts, data):
        app = self.server
        root = self._root()

        # ------------------------------------------------------------------
        # Agent chat / voice stream (compatible with tests/voice_web)
        # ------------------------------------------------------------------
        legacy_chat = parts == ["field", "chat"] and hasattr(app, "agent")
        if legacy_chat or parts in (["agent", "chat"], ["agent", "interrupt"], ["agent", "order"]):
            client = self.headers.get("X-Console-Client", "") or "web-client"
            if parts == ["agent", "order"]:
                self.respond({"order": app.agent.issue_order()})
                return
            if legacy_chat and not data.get("order"):
                data["order"] = app.agent.issue_order()
            order = data.get("order")
            if type(order) is not int or not 0 < order <= 2**53 - 1:
                raise ValueError("无效的指令序号。")
            if parts[-1] == "interrupt":
                app.agent.interrupt(client, order)
                self.respond({"success": True})
                return
            text = data.get("text")
            if not isinstance(text, str) or not 0 < len(text.strip()) <= 2048:
                raise ValueError("请输入不超过 2048 字符的指令。")
            data["text"] = text.strip()
            with app.agent.request(client, data) as request:
                if legacy_chat:
                    reply = app.agent.reply(*request, data, lambda _: None)
                    self.respond({"success": True, "user_seq": order, "reply": reply})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True

                def frame(**fields):
                    self.wfile.write((json.dumps(fields, ensure_ascii=False) + "\n").encode())
                    self.wfile.flush()

                try:
                    frame(type="accepted", order=order)
                    options = ({"on_first_tool": lambda: frame(type="tool_notice")}
                               if data.get("speak_tool_notice") is True else {})
                    reply = app.agent.reply(*request, data, lambda text: frame(type="progress", text=text), **options)
                    frame(type="final", text=reply)
                except (BrokenPipeError, ConnectionResetError):
                    return
                except Exception as exc:
                    try:
                        frame(type="error", message=str(exc))
                    except (BrokenPipeError, ConnectionResetError):
                        pass
            return

        # ------------------------------------------------------------------
        # Unified Model Load / Unload (Qwen + Voice together)
        # ------------------------------------------------------------------
        if parts == ["models", "load"]:
            with app.control:
                if app.workflow and app.workflow.mapping_active():
                    raise ApiError(409, "正在建图或封版，请先完成建图后再加载模型。")
                qwen_state = app.model.start()
            Thread(target=self._preload_voice_bg, name="voice-preload", daemon=True).start()
            self.respond({"accepted": True, "model": qwen_state, "voice": app.voice.snapshot(),
                          "message": "正在加载 Qwen 与语音模型（ASR/TTS）…"}, 202)
            return

        if parts == ["models", "unload"]:
            errors = []
            try:
                app.voice.unload(force=True)
            except Exception as exc:
                errors.append(f"语音：{exc}")
            try:
                qwen_state = app.model.stop()
            except Exception as exc:
                qwen_state = app.model.snapshot()
                errors.append(f"Qwen：{exc}")
            if errors:
                raise RuntimeError("；".join(errors))
            self.respond({"accepted": True, "model": qwen_state, "voice": app.voice.snapshot(),
                          "message": "已发起卸载语音模型与 Qwen。"}, 202)
            return

        if parts in (["model", "start"], ["model", "stop"]):
            with app.control:
                if parts[1] == "start":
                    if app.workflow and app.workflow.mapping_active():
                        raise ApiError(409, "正在建图或封版，请先完成建图后再加载模型。")
                    result = app.model.start()
                else:
                    result = app.model.stop()
            self.respond(result, 202)
            return

        if parts == ["voice", "start"]:
            result = app.voice.ensure()
            self.respond(result, 202)
            return

        if parts == ["voice", "unload"]:
            app.voice.unload(force=True)
            self.respond({"success": True})
            return

        # ------------------------------------------------------------------
        # Unified Navigation Start / Stop (Takeover) & Field Controls
        # ------------------------------------------------------------------
        if parts in (["navigation", "start"], ["field", "start"]):
            if not app.workflow:
                raise ApiError(503, "会话控制未启用。")
            result = app.workflow.start_navigation()
            self.respond(result, 200)
            return

        if parts in (["navigation", "stop"], ["field", "stop"]):
            if not app.workflow:
                raise ApiError(503, "会话控制未启用。")
            with app.control:
                app.agent.cancel_all_active_locked()
            result = app.workflow.stop_navigation()
            self.respond(result, 200)
            return

        if parts[0] == "field":
            self.field_api(parts[1:], data)
            return

        if not app.workflow:
            raise ApiError(503, "会话控制未启用；当前仅提供地图浏览与标注。")

        # ------------------------------------------------------------------
        # Independent Sensor Reconnect (allowed in ANY state!)
        # ------------------------------------------------------------------
        if parts == ["inputs", "restart"]:
            target = data.get("target", "all")
            result = app.workflow.restart_inputs(target=target)
            self.respond(result, 202)
            return

        # ------------------------------------------------------------------
        # Map Session, New/Continue Mapping, BTC Re-localization, Route Preview
        # ------------------------------------------------------------------
        with app.control:
            if parts == ["session", "load"]:
                app.workflow.load(bundle_path(root, data["map_id"]))
                app.generation += 1
                self.respond({"accepted": True}, 202)
                return

            if parts == ["session", "mapping"]:
                self._require_models_unloaded()
                app.workflow.start_mapping(data["name"])
                app.generation += 1
                self.respond({"accepted": True}, 202)
                return

            if parts == ["session", "continue_mapping"]:
                self._require_models_unloaded()
                meta_path = bundle_path(root, data["map_id"])
                app.workflow.start_continue_mapping(meta_path)
                app.generation += 1
                self.respond({"accepted": True}, 202)
                return

            state = app.workflow.snapshot()
            if parts == ["session", "finish"]:
                if state["phase"] == "continue_waiting_lock":
                    raise ApiError(409, "二次建图尚未完成 BTC 双锁定位，请先移动机器狗完成重定位后再封版。")
                if state["phase"] != "mapping":
                    raise ApiError(409, "当前不在建图状态。")
                app.workflow.finish_mapping()
                app.generation += 1
                self.respond({"accepted": True}, 202)
                return

            if state["phase"] != "ready" or state["mode"] != "localization":
                raise ApiError(409, "请先加载一张导航地图。")

            if parts == ["localization", "clear"]:
                result = app.workflow.clear_pose()
                app.generation += 1
                self.respond(result, 202)
                return

            if parts == ["plan"]:
                path = bundle_path(root, state["map_id"])
                view, annotations, _, _, _, _ = read_bundle(path)
                prompt = data["prompt"].strip()
                if not prompt or len(prompt) > 2048:
                    raise ValueError("请输入不超过 2048 字符的规划请求")
                start = pose_fields(data["start"]) if "start" in data else None
                generation = app.generation
            else:
                raise ApiError(404, "接口不存在")

        from planner_agent import plan_prompt

        def current_pose():
            if app.generation != generation:
                raise RuntimeError("定位或会话已变化，本次规划已作废")
            return app.bridge.snapshot()["current_pose"]

        result = plan_prompt(prompt, annotations, start if start is not None else current_pose, view["frame"], app.bridge)
        self.respond({**result, "map_id": view["id"], "map_version": view["version"]})

    def _preload_voice_bg(self):
        try:
            self.server.voice.preload()
        except Exception as exc:
            print(f"[web_console] voice preload error: {exc}", flush=True)

    def field_api(self, action, data):
        app = self.server
        if not app.field or not app.workflow:
            raise ApiError(503, "当前工作台未启用导航控制。")
        configure = None
        with app.control:
            if app.workflow.closing.is_set():
                raise ApiError(503, "工作台正在关闭")
            state = app.workflow.snapshot()
            if state["phase"] != "ready" or state["mode"] != "localization":
                raise ApiError(409, "请先加载一张导航地图。")
            if action == ["arm"]:
                result = app.field.arm()
            elif action == ["pause"]:
                order = data["order"] if "order" in data else app.agent.issue_order()
                app.agent.cancel_all_active_locked()
                if getattr(app, "relocalizer", None) and app.relocalizer.is_active():
                    app.relocalizer.cancel("操作员点击暂停，已停止自动重定位并解除底盘控制。")
                epoch = app.field.configuration_epoch()
                sequence = app.field.begin_priority_pause("暂停导航", "button", order)
                configure = app.field.priority_pause, sequence, epoch
            elif action == ["resume"]:
                if not state.get("nav_enabled"):
                    raise ApiError(409, "请先点击「开启导航」再恢复任务。")
                configure = app.field.resume, None, app.field.configuration_epoch()
            elif action == ["mode"]:
                configure = app.field.set_high_speed_mode, data["high_speed"], app.field.configuration_epoch()
            elif action == ["speed"]:
                configure = app.field.set_speed, data["forward_m_s"], app.field.configuration_epoch()
            else:
                raise ApiError(404, "接口不存在")
            if configure is None:
                code = 200 if result["success"] else 409
        if configure is not None:
            operation, value, epoch = configure
            result = operation(value, epoch=epoch)
            code = 200 if result["success"] else 409
        self.respond(result, code)


def main():
    bind = os.environ.get("ROBOTDOG_WEB_BIND", "0.0.0.0")
    port = int(os.environ.get("ROBOTDOG_WEB_PORT", "8770"))
    input_mode = os.environ.get("ROBOTDOG_WEB_INPUT", "off")
    autoload_models = os.environ.get("ROBOTDOG_WEB_AUTOLOAD_MODELS", "0") == "1"

    ThreadingHTTPServer.allow_reuse_address = True
    with ThreadingHTTPServer((bind, port), Handler) as server:
        server.root = ROOT
        server.local_control = True
        server.control, server.generation = Lock(), 0
        server.bridge = server.workflow = server.field = server.relocalizer = None
        server.model = ModelRuntime()
        server.voice = VoiceService(ROOT)
        server.use_sim_time = os.environ.get("ROBOTDOG_WEB_SIM_TIME") == "1"
        closing = Event()
        server.closing = closing
        server.agent = WebAgent(server)
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        signal.signal(signal.SIGHUP, signal.default_int_handler)
        try:
            if autoload_models:
                server.model.start()
                try:
                    server.voice.preload()
                except (OSError, RuntimeError) as error:
                    print(f"语音预加载失败：{error}", flush=True)
            if input_mode != "off":
                sys.path.insert(0, str(ROOT / "application/scripts"))
                from ros_bridge import Bridge
                from workflow import Workflow
                from field_agent import FieldAgent
                from auto_relocalizer import AutoRelocalizer

                server.bridge = Bridge(use_sim_time=server.use_sim_time)
                server.field = FieldAgent(server.bridge)
                server.workflow = Workflow(
                    ROOT, server.bridge, use_sim_time=server.use_sim_time,
                    live=(input_mode == "live"), field_agent=server.field,
                )
                server.relocalizer = AutoRelocalizer(
                    ROOT, server.bridge, server.workflow, field=server.field,
                )
                server.workflow.relocalizer = server.relocalizer

            print(f"RobotDog unified web console (BTC v2): http://{bind}:{port}/ (inputs: {input_mode})", flush=True)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            closing.set()
            try:
                if server.relocalizer:
                    server.relocalizer.cancel("工作台正在关闭。")
                if server.workflow:
                    server.workflow.close()
            finally:
                if server.bridge:
                    server.bridge.close()
                server.voice.close()
                server.model.close()


if __name__ == "__main__":
    main()
