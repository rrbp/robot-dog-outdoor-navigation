"""Own the optional voice service and tunnel its WebSocket through the console."""
import json
import os
from pathlib import Path
import selectors
import signal
import socket
import subprocess
from threading import Lock
from time import monotonic, sleep
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

VOICE_ADDRESS = ("127.0.0.1", 8781)


class VoiceService:
    def __init__(self, root):
        self.root = Path(root)
        self.lock = Lock()
        self.process = self.log = self.owner_fd = None
        self.http = build_opener(ProxyHandler({}))

    def health(self):
        with self.http.open("http://127.0.0.1:8781/health", timeout=1) as response:
            return json.load(response)

    def _reap(self):
        if self.process is not None and self.process.poll() is not None:
            self.process = None
            if self.owner_fd is not None:
                try:
                    os.close(self.owner_fd)
                except OSError:
                    pass
                self.owner_fd = None
            if self.log is not None:
                try:
                    self.log.close()
                except OSError:
                    pass
                self.log = None

    def preload(self):
        """Start the loopback voice service (warms ASR/TTS weights without opening an audio session)."""
        with self.lock:
            self._reap()
            if self.process is not None:
                return
            try:
                status = self.health()
            except (URLError, TimeoutError, ConnectionError, OSError):
                directory = self.root / "runs/voice_console"
                directory.mkdir(parents=True, exist_ok=True)
                self.log = (directory / "service.log").open("ab", buffering=0)
                read_fd, self.owner_fd = os.pipe()
                try:
                    self.process = subprocess.Popen(
                        ["bash", "tests/voice_web/run.sh"], cwd=self.root,
                        stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True,
                        env={**os.environ, "DOGNAV_VOICE_OWNER_FD": str(read_fd)}, pass_fds=(read_fd,),
                    )
                except BaseException:
                    os.close(self.owner_fd)
                    self.owner_fd = None
                    self.log.close()
                    self.log = None
                    raise
                finally:
                    os.close(read_fd)
            else:
                self._require_compatible(status)

    @staticmethod
    def _require_compatible(status):
        if "direct_agent_v1" not in status.get("capabilities", ()):
            raise RuntimeError("正在运行的语音服务版本较旧，请重启 tests/voice_web/run.sh")

    def snapshot(self):
        try:
            with self.http.open("http://127.0.0.1:8782/health", timeout=0.25) as response:
                worker = json.load(response)
            return {
                "phase": worker["models"],
                "message": worker.get("message", ""),
                "owned": self.process is not None,
            }
        except (OSError, ValueError, KeyError):
            process = self.process
            if process is None:
                # Check whether an external 8781 server is running while 8782 is starting.
                try:
                    st = self.health()
                except (OSError, ValueError):
                    return {"phase": "unloaded", "owned": False, "message": ""}
                err = st.get("worker_error")
                return {"phase": "error" if err else "loading", "owned": False, "message": err or ""}
            if process.poll() is not None:
                return {"phase": "error", "owned": True, "message": f"语音服务退出，退出码 {process.returncode}"}
            try:
                error = self.health().get("worker_error")
            except (OSError, ValueError):
                error = None
            return {"phase": "error" if error else "loading", "message": error or "", "owned": True}

    def ensure(self):
        self.preload()
        deadline = monotonic() + 15
        while True:
            try:
                status = self.health()
                break
            except (URLError, TimeoutError, ConnectionError, OSError):
                process = self.process
                if process is None or process.poll() is not None or monotonic() >= deadline:
                    raise RuntimeError("语音服务尚未监听，请查看 runs/voice_console/service.log")
                sleep(0.1)
        self._require_compatible(status)
        if status.get("worker_error"):
            raise RuntimeError(status["worker_error"])
        return {"success": True, "websocket": "/api/v1/voice/ws"}

    def unload(self, *, force=True):
        with self.lock:
            self._reap()
            if self.process is None:
                snap = self.snapshot()
                if snap["phase"] != "unloaded":
                    if force:
                        # Best-effort: cannot safely kill unmanaged external processes; report clearly.
                        raise RuntimeError("语音服务由其他终端启动，请在其启动终端停止。")
                    raise RuntimeError("语音服务由其他程序启动，请从其启动处卸载。")
                return
            if not force:
                try:
                    if self.health().get("busy"):
                        raise RuntimeError("请先结束正在使用的语音会话，再卸载模型")
                except (URLError, TimeoutError, ConnectionError, OSError):
                    pass
            self._close_owned()

    def _close_owned(self):
        if self.process is not None:
            if self.process.poll() is None:
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.process.wait(timeout=3)
            self._reap()

    def close(self):
        with self.lock:
            self._close_owned()


def proxy_websocket(handler, validate, address=VOICE_ADDRESS, client_id=None):
    """Keep the browser on port 8770; audio remains between Thor's two processes."""
    if (handler.headers.get("Upgrade", "").lower() != "websocket"
            or handler.headers.get("Sec-WebSocket-Version") != "13"
            or not handler.headers.get("Sec-WebSocket-Key")):
        raise ValueError("需要 WebSocket 连接")
    try:
        upstream = socket.create_connection(address, timeout=3)
    except OSError as error:
        raise RuntimeError(f"无法连接语音服务：{error}") from error
    with upstream:
        from urllib.parse import urlencode
        path = "/ws?" + urlencode({"client_id": client_id}) if client_id else "/ws"
        headers = [f"GET {path} HTTP/1.1", "Upgrade: websocket", "Connection: Upgrade"]
        for key in ("Host", "Origin", "Sec-WebSocket-Key", "Sec-WebSocket-Version"):
            value = handler.headers.get(key)
            if value is not None:
                headers.append(f"{key}: {value}")
        upstream.sendall(("\r\n".join(headers) + "\r\n\r\n").encode("latin-1"))
        response = b""
        while b"\r\n\r\n" not in response:
            chunk = upstream.recv(4096)
            if not chunk or len(response) > 16384:
                raise RuntimeError("语音服务握手失败")
            response += chunk
        if not response.startswith(b"HTTP/1.1 101 "):
            raise RuntimeError("语音服务拒绝 WebSocket 连接")
        handler.close_connection = True
        handler.wfile.write(response)
        handler.wfile.flush()
        upstream.settimeout(3)
        with selectors.DefaultSelector() as selector:
            selector.register(handler.connection, selectors.EVENT_READ, upstream)
            selector.register(upstream, selectors.EVENT_READ, handler.connection)
            try:
                while not handler.server.closing.is_set():
                    if validate is not None:
                        validate()
                    for key, _ in selector.select(0.5):
                        data = key.fileobj.recv(65536)
                        if not data:
                            return
                        key.data.sendall(data)
            except (OSError, RuntimeError, ValueError) as error:
                handler.log_message("voice connection closed: %s", error)
            except Exception as error:
                handler.log_message("voice context ended: %s", error)
