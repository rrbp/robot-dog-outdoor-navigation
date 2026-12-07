"""Control the shared Thor model and verify its absence before mapping."""

import json
import os
from pathlib import Path
import socket
import subprocess
from threading import Event, Lock, Thread
from time import monotonic
from urllib.request import ProxyHandler, build_opener


MODEL_NAME = "Qwen3.5-4B"
MODEL_URL = "http://127.0.0.1:8000/v1/models"
CONTAINER = "dognav-vllm"
IMAGE = "ghcr.io/nvidia-ai-iot/vllm:latest-jetson-thor"
MODEL_PATH = f"/models/{MODEL_NAME}"
IDLE = "模型未加载，点击按钮启动。"
READY = "本地模型已就绪。"
LOCAL_HTTP = build_opener(ProxyHandler({}))
DOCKER_START_TIMEOUT_S = 90.0
DOCKER_STOP_TIMEOUT_S = 35.0
LOAD_READY_TIMEOUT_S = 600.0


def available_models():
    try:
        with LOCAL_HTTP.open(MODEL_URL, timeout=2) as response:
            return [model["id"] for model in json.load(response)["data"]]
    except (OSError, ValueError, KeyError, TypeError):
        return []


def docker(*args, timeout=5):
    return subprocess.run(["docker", *args], capture_output=True, text=True, timeout=timeout)


def docker_interruptible(*args, timeout_s=DOCKER_START_TIMEOUT_S, cancel_event=None):
    """Run a docker CLI command with a hard timeout and responsive cancellation."""
    proc = subprocess.Popen(
        ["docker", *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    deadline = monotonic() + timeout_s
    while True:
        rc = proc.poll()
        if rc is not None:
            out, err = proc.communicate()
            return subprocess.CompletedProcess(["docker", *args], rc, out, err)
        if cancel_event is not None and cancel_event.is_set():
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
            return None
        if monotonic() >= deadline:
            proc.kill()
            out, err = proc.communicate()
            raise subprocess.TimeoutExpired(["docker", *args], timeout_s, output=out, stderr=err)
        if cancel_event is not None:
            cancel_event.wait(0.25)
        else:
            Event().wait(0.25)


def inspect_container():
    result = docker("container", "inspect", CONTAINER)
    if result.returncode == 0:
        container = json.loads(result.stdout)[0]
        state = container["State"]
        command = container["Config"]["Cmd"] or []
        return (container["Id"], command[:3] == ["vllm", "serve", MODEL_PATH],
                state["Running"] or state["Restarting"] or state["Status"] == "removing")
    if "No such container" in result.stderr or "No such object" in result.stderr:
        return None, False, False
    raise RuntimeError(f"无法读取板端模型容器：{result.stderr.strip()}")


def container_uses_prefix_cache(container_id):
    result = docker("inspect", "--format", "{{json .Config.Cmd}}", container_id)
    if result.returncode:
        raise RuntimeError(f"无法校验模型启动参数：{result.stderr.strip()}")
    args = json.loads(result.stdout)
    return "--enable-prefix-caching" in args and ("--mamba-cache-mode", "align") in zip(args, args[1:])


def port_in_use():
    try:
        with socket.create_connection(("127.0.0.1", 8000), timeout=1):
            return True
    except ConnectionRefusedError:
        return False


class ModelRuntime:
    def __init__(self):
        self.lock = Lock()
        self.wake, self.cancel_load, self.closed = Event(), Event(), Event()
        self.state = dict(phase="checking", message="正在检查板端模型服务…", unloaded=False, can_stop=False)
        self.request = None
        self.started_by_console = False
        self.prefix_epoch = 0
        self.prefix_info = None
        self.passive_loading_since = None
        self.worker = Thread(target=self._monitor, name="local-model-monitor", daemon=True)
        self.worker.start()

    def snapshot(self):
        with self.lock:
            state = self.state.copy()
            if state["phase"] == "ready" and self.prefix_info:
                state["message"] += " " + self.prefix_info
            return state

    def start(self):
        with self.lock:
            phase = self.state["phase"]
            if self.closed.is_set() or phase == "stopping":
                raise RuntimeError("模型正在卸载或工作台正在关闭，请稍后再试。")
            if self.request != "load" and phase != "ready":
                self.cancel_load.clear()
                self.passive_loading_since = None
                self.request = "load"
                self.state.update(phase="checking", message="正在检查板端模型服务…", unloaded=False, can_stop=True)
                self.wake.set()
            return self.state.copy()

    def stop(self):
        with self.lock:
            if self.closed.is_set():
                raise RuntimeError("工作台正在关闭。")
            self.cancel_load.set()
            self.passive_loading_since = None
            self.request = "stop"
            self.state.update(phase="stopping", message="正在取消加载或卸载模型，等待容器退出…",
                              unloaded=False, can_stop=False)
            self.wake.set()
            return self.state.copy()

    def require_unloaded(self):
        with self.lock:
            if self.request:
                raise RuntimeError("请先取消加载或卸载模型，等待确认卸载后再建图。")
        try:
            _, managed, active = inspect_container()
            if active or port_in_use():
                message = ("请先卸载模型，确认容器已退出后再建图。" if active and managed
                           else "发现外部模型容器或 8000 端口服务；请在其启动处停止后再建图。")
                raise RuntimeError(message)
        except (OSError, ValueError, subprocess.TimeoutExpired) as error:
            raise RuntimeError(f"无法确认模型已卸载，未开始建图：{error}") from error

    def close(self):
        self.closed.set()
        self.cancel_load.set()
        self.wake.set()
        if self.worker.is_alive():
            self.worker.join(timeout=5)
        keep = os.environ.get("ROBOTDOG_WEB_KEEP_MODEL", "0") == "1"
        if self.started_by_console and not keep:
            try:
                container_id, managed, active = inspect_container()
                if active and managed:
                    print(f"[Qwen] 控制台退出，正在自动停止本次启动的容器 {CONTAINER}…", flush=True)
                    docker("stop", "--time", "10", container_id, timeout=20)
            except Exception as exc:
                print(f"[Qwen] 退出时停止容器失败：{exc}", flush=True)
            finally:
                self.started_by_console = False

    def _monitor(self):
        while not self.closed.is_set():
            self.wake.clear()
            with self.lock:
                request = self.request
                previous = self.state.copy()
            try:
                if request == "load":
                    self._load()
                elif request == "stop":
                    self._stop()
                with self.lock:
                    if self.request != request:
                        continue
                _, managed, active = inspect_container()
                listening = port_in_use()
                unloaded = not (active or listening)
                can_stop = managed and active
                if listening and MODEL_NAME in available_models():
                    self.passive_loading_since = None
                    phase, message = "ready", READY
                    if not can_stop:
                        message = "检测到外部模型服务；请在其启动处卸载。"
                elif active and managed:
                    if previous["phase"] == "error" and request is None:
                        phase, message = "error", previous["message"]
                    else:
                        now = monotonic()
                        if self.passive_loading_since is None:
                            self.passive_loading_since = now
                        if now - self.passive_loading_since >= LOAD_READY_TIMEOUT_S:
                            phase = "error"
                            message = "已有模型容器超过 10 分钟仍未就绪，请查看 docker logs dognav-vllm 或点击「卸载模型」。"
                        else:
                            phase, message = "loading", "模型容器仍在运行，等待服务就绪…"
                elif not unloaded:
                    self.passive_loading_since = None
                    phase, message = "error", "外部模型容器或 8000 端口服务仍在运行；请在其启动处停止。"
                elif request is None and previous["phase"] == "error":
                    self.passive_loading_since = None
                    phase, message = "error", previous["message"]
                else:
                    self.passive_loading_since = None
                    phase, message = "idle", IDLE
            except subprocess.TimeoutExpired as error:
                self.passive_loading_since = None
                phase = "error"
                message = f"Docker 命令超时（{error.timeout}s），请检查 docker 状态或稍后重试。"
                unloaded, can_stop = False, request is not None or previous["can_stop"]
            except (OSError, ValueError, RuntimeError) as error:
                self.passive_loading_since = None
                phase, message, unloaded, can_stop = "error", str(error), False, request is not None or previous["can_stop"]
            with self.lock:
                if self.request == request:
                    self.request = None
                    self.state.update(phase=phase, message=message, unloaded=unloaded, can_stop=can_stop)
            if phase == "ready":
                self._start_prefix_warmup()
            else:
                with self.lock:
                    self.prefix_epoch += 1
                    self.prefix_info = None
                    self.state.pop("prefix_cache", None)
            self.wake.wait(2)

    def _start_prefix_warmup(self):
        with self.lock:
            if self.prefix_info is not None:
                return
            epoch = self.prefix_epoch
            self.prefix_info = self.state["prefix_cache"] = "正在后台预热固定前缀。"

        def warm():
            from urllib.error import HTTPError
            try:
                from prefix_cache import prefill
                result = prefill(MODEL_NAME, MODEL_URL.split("/v1/")[0],
                                 lambda: self.closed.is_set() or self.request == "stop" or self.prefix_epoch != epoch)
            except Exception as exc:
                detail = exc.read().decode(errors="replace")[:500] if isinstance(exc, HTTPError) else str(exc)
                result = f"固定前缀预热失败：{detail}"
            if result:
                print(f"[Qwen] {result}", flush=True)
            with self.lock:
                if self.prefix_epoch == epoch:
                    self.state["prefix_cache"] = self.prefix_info = result

        Thread(target=warm, name="qwen-prefix-prefill", daemon=True).start()

    def _stop(self):
        container_id, managed, active = inspect_container()
        if active and managed:
            result = docker("stop", "--time", "10", container_id, timeout=DOCKER_STOP_TIMEOUT_S)
            if result.returncode:
                raise RuntimeError(f"卸载模型失败：{result.stderr.strip()}")
        _, _, active = inspect_container()
        if active or port_in_use():
            raise RuntimeError("尚未确认模型已退出；若由其他工具启动，请在其启动处停止。")
        self.started_by_console = False

    def _load(self):
        # Start the overall deadline BEFORE invoking docker start/run so hung Docker calls are bounded too.
        deadline = monotonic() + LOAD_READY_TIMEOUT_S
        if self.cancel_load.is_set():
            return
        models = available_models()
        if MODEL_NAME in models or self.cancel_load.is_set():
            return
        if models:
            raise RuntimeError("8000 端口正在提供其他模型，未替换现有服务。")

        container_id, managed, active = inspect_container()
        if container_id and not managed:
            raise RuntimeError("同名容器不属于预期模型，未启动或替换它。")
        if not active:
            if port_in_use():
                raise RuntimeError("8000 端口已被占用，未启动模型容器。")
            if self.cancel_load.is_set():
                return
            if container_id and not container_uses_prefix_cache(container_id):
                result = docker("rename", container_id, f"{CONTAINER}-pre-apc-{container_id[:12]}", timeout=15)
                if result.returncode:
                    raise RuntimeError(f"归档旧模型容器失败：{result.stderr.strip()}")
                container_id = None
            with self.lock:
                if self.request == "load":
                    self.state.update(phase="loading", message="正在启动本地模型容器…")
            if container_id:
                result = docker_interruptible(
                    "start", container_id,
                    timeout_s=min(DOCKER_START_TIMEOUT_S, max(5.0, deadline - monotonic())),
                    cancel_event=self.cancel_load,
                )
                if result is None:
                    return
                if result.returncode:
                    raise RuntimeError(f"启动已有模型容器失败：{result.stderr.strip()}")
                self.started_by_console = True
            else:
                home = Path.home()
                if not (home / "models" / MODEL_NAME / "config.json").is_file():
                    raise RuntimeError(f"板端缺少已安装的 {MODEL_NAME}，未下载模型。")
                if self.cancel_load.is_set():
                    return
                result = docker_interruptible(
                    "run", "-d", "--pull=never", "--name", CONTAINER,
                    "--runtime", "nvidia", "--network", "host", "--ipc", "host",
                    "-e", "HF_HUB_OFFLINE=1",
                    "-v", f"{home / 'models'}:/models:ro",
                    "-v", f"{home / '.cache/dognav-vllm'}:/root/.cache",
                    IMAGE, "vllm", "serve", MODEL_PATH, "--served-model-name", MODEL_NAME,
                    "--host", "127.0.0.1", "--port", "8000",
                    "--enable-auto-tool-choice", "--tool-call-parser", "qwen3_coder",
                    "--reasoning-parser", "qwen3", "--language-model-only",
                    "--enable-prefix-caching", "--mamba-cache-mode", "align",
                    "--max-model-len", "16384", "--gpu-memory-utilization", os.environ.get("GPU_UTIL", "0.30"),
                    timeout_s=min(DOCKER_START_TIMEOUT_S, max(5.0, deadline - monotonic())),
                    cancel_event=self.cancel_load,
                )
                if result is None:
                    return
                if result.returncode:
                    raise RuntimeError(f"创建本地模型容器失败（未自动拉取镜像）：{result.stderr.strip()}")
                self.started_by_console = True

        with self.lock:
            if self.request == "load":
                self.state.update(phase="loading", message="正在等待本地模型就绪，通常需要数分钟…")
        while not self.cancel_load.is_set():
            models = available_models()
            if MODEL_NAME in models:
                return
            if models:
                raise RuntimeError("8000 端口正在提供其他模型，未停止任何服务。")
            _, managed, active = inspect_container()
            if not (managed and active):
                raise RuntimeError("模型容器已退出或不可访问，请查看 docker logs dognav-vllm。")
            if monotonic() >= deadline:
                raise RuntimeError("模型 10 分钟内未就绪；容器未停止，可查看 docker logs dognav-vllm。")
            self.cancel_load.wait(2)
