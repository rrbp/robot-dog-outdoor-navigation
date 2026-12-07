"""Unified workflow manager: independent sensor processes, verified /map, persistent Nav2, and pure-v2 BTC SLAM."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
from math import isfinite
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
from threading import Event, RLock, Thread
import time
from time import monotonic, sleep, time as wall_time
from uuid import uuid4

import yaml

from map_store import read_bundle
from outdoor_navigation.map_catalog import export_catalog
from outdoor_navigation.launch_outcome import require_clean_exit


FIELD_BAG_TOPICS = (
    "/sensors/lidar/points", "/navigation/ground", "/navigation/terrain_obstacles",
    "/navigation/planar_obstacles", "/navigation/planar_clearing", "/navigation/planar_terrain",
    "/navigation/odom", "/navigation/projection", "/navigation/execution",
    "/navigation/terrain_obstacles/lidar", "/navigation/terrain_obstacles/rgbd",
    "/navigation/terrain_diagnostics", "/navigation/controller_diagnostics",
    "/navigation/controller_reference", "/navigation/map_correction",
    "/sensors/imu/data", "/speed_limit",
    "/camera/color/image_raw", "/camera/aligned_depth_to_color/image_raw",
    "/camera/color/camera_info",
    "/tf", "/tf_static", "/lio/odom", "/odom", "/dog/base_state", "/dog/leg_odom",
    "/dog/control_mode", "/parameter_events", "/navigation/obstacles", "/local_costmap/published_footprint",
    "/local_costmap/costmap_raw", "/local_costmap/costmap_raw_updates",
    "/global_costmap/costmap_raw", "/global_costmap/costmap_raw_updates",
    "/plan", "/plan_smoothed", "/cmd_vel_nav", "/cmd_vel_smoothed", "/grid_nav/cmd_vel",
    "/collision_monitor_state", "/navigation/path_decision", "/nav_executive/events",
    "/localization/state", "/localization/status", "/localization/pose",
    "/agent/user_text", "/agent/voice_text", "/agent/tool_trace", "/agent/reply",
    "/navigate_to_pose/_action/status", "/navigate_to_pose/_action/feedback",
    "/follow_path/_action/status", "/follow_path/_action/feedback",
)

SENSOR_NAMES = ("camera", "lidar", "imu")
SENSOR_HEARTBEATS = {
    "camera": "camera_live.json",
    "lidar": "lidar_live.json",
    "imu": "imu_live.json",
}
IMU_INIT_SAMPLES = 500
MAP_READY_TIMEOUT_S = 12.0
FINALIZE_TIMEOUT_S = 60.0
ODOM_AUTO_RESTART_COOLDOWN_S = 10.0
ODOM_AUTO_RESTART_MAX = 5
ODOM_STALE_TIMEOUT_S = 8.0
ODOM_FIRST_FRAME_TIMEOUT_S = 18.0
ODOM_HEALTHY_RESET_S = 30.0


def _kill_process_group(process, grace_s=5.0):
    """Send SIGINT then escalate to SIGKILL on the detached process group."""
    if process is None:
        return
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=grace_s)
        except subprocess.TimeoutExpired:
            pass
    deadline = monotonic() + 5.0
    while monotonic() < deadline:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            break
        process.poll()
        sleep(0.1)
    try:
        process.wait(timeout=1.0)
    except subprocess.TimeoutExpired:
        pass


def _valid_pose7(value):
    if not isinstance(value, (list, tuple)) or len(value) != 7:
        return None
    try:
        parsed = [float(v) for v in value]
    except (TypeError, ValueError):
        return None
    return parsed if all(isfinite(v) for v in parsed) else None


class Workflow:
    def __init__(self, root: Path, bridge, use_sim_time: bool, live: bool = False, field_agent=None):
        if int(os.environ.get("ROS_DOMAIN_ID", "0")) == 0:
            raise ValueError("The web console must use a dedicated nonzero ROS_DOMAIN_ID, not the field domain.")
        self.root, self.bridge = root.absolute(), bridge
        self.sim = str(use_sim_time).lower()
        self.runs = self.root / "runs/web_console"
        self.launch = Path(__file__).with_name("console_session.launch.py")
        self.lock, self.closing = RLock(), Event()
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="web-console-workflow")
        self.pending = None
        self.children = {}
        self.state = dict(
            phase="idle", mode="idle", map_id=None, map_version=None,
            message="", session_id=None, nav_enabled=False, mapping_mode=None,
        )
        self.meta_path = None
        self.candidate = None
        self.map_name = None
        self.mapping_mode = None
        self.source_map_dir = None
        self.target_map_id = None
        self.segformer_socket = None
        self.odometry_key = None
        self.odometry_started_mono = 0.0
        self.odometry_auto_restarts = 0
        self.odometry_last_restart_mono = 0.0
        self.odometry_healthy_since_mono = None
        self.odometry_sensors_ok_since_mono = None
        self.odometry_watchdog_pending = False
        self.field_agent = field_agent
        self.relocalizer = None
        self.nav_startup_path = None
        self.nav_enabled = False
        self.bag_lock = RLock()

        # Independent sensor subprocess supervision
        self.live_inputs = live
        self.inputs = dict(phase="external", message="等待外部话题输入（非实机传感器模式）。")
        self.inputs_dir = None
        self.sensor_procs = {}          # name -> (Popen, log_path)
        self.sensor_restarting = set()  # currently restarting sensor names
        self.pending_sensor_restarts = set()
        self.inputs_wake = Event()
        self.input_thread = None
        if live:
            self.inputs = dict(phase="starting", message="正在启动独立传感器进程（RGB-D / LiDAR / IMU）…")
            self.input_thread = Thread(target=self._live_inputs, name="web-console-inputs", daemon=True)
            self.input_thread.start()

    def _btc_config_path(self) -> Path:
        installed = self.root / "install/btc_slam/share/btc_slam/config/btc_jt128.yaml"
        if installed.is_file():
            return installed
        return self.root / "application/btc_slam/config/btc_jt128.yaml"

    # ------------------------------------------------------------------
    # State snapshot & diagnostics
    # ------------------------------------------------------------------
    def _read_nav_startup(self):
        path = self.nav_startup_path
        if path is None or not path.is_file():
            return {"phase": "idle", "message": ""}
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {"phase": "unknown", "message": ""}

    def snapshot(self):
        with self.lock:
            nav_startup = {"phase": "idle", "message": ""}

            # Promote continue_waiting_lock -> mapping as soon as btc_mapping_node confirms Stage A double-lock.
            if self.state["phase"] == "continue_waiting_lock" and self.bridge is not None:
                m_status = self.bridge.snapshot().get("mapping_status")
                if isinstance(m_status, dict) and m_status.get("phase") == "mapping":
                    self.state["phase"] = "mapping"
                    self.state["message"] = "BTC 双锁定位已确认，正在继续建图…"

            if self.state["phase"] == "ready":
                nav_startup = self._read_nav_startup()
                recorder = self.children.get("field_bag")
                if recorder and recorder[0].poll() is not None:
                    self._recording_failed(recorder[1], f"recorder exited ({recorder[0].returncode})")
                # Detect unexpected exits of core localization/navigation processes
                if self.pending is None or self.pending.done():
                    for role in ("odometry", "btc_localization", "map", "nav"):
                        item = self.children.get(role)
                        if item and item[0].poll() is not None:
                            proc, log = item
                            if self.nav_enabled:
                                self.nav_enabled = False
                                self.state["nav_enabled"] = False
                                if self.field_agent:
                                    self.field_agent.revoke()
                                Thread(target=self._safe_disarm_and_stop_bag, daemon=True).start()
                            if role == "nav":
                                self._set_phase(
                                    "ready",
                                    f"Nav2 导航进程异常退出（{proc.returncode}），可重新加载地图。日志：{log.relative_to(self.root)}",
                                )
                                nav_startup = {"phase": "failed", "message": f"nav exited ({proc.returncode})"}
                                self.children.pop("nav", None)
                            elif role == "odometry" and self._can_auto_recover_odometry():
                                if not self.odometry_watchdog_pending:
                                    self.odometry_watchdog_pending = True
                                    self.state["message"] = (
                                        f"里程计进程已退出（{proc.returncode}），等待传感器稳定后自动重启…"
                                        f"日志：{log.relative_to(self.root)}"
                                    )
                                    self.inputs_wake.set()
                            else:
                                self._set_phase("error", f"{role} 进程退出（{proc.returncode}）；日志：{log.relative_to(self.root)}")
                                self.bridge.set_context(self.state["session_id"], "", "", "idle")
                                self.bridge.invalidate_pose()
                            break
            elif (self.pending is None or self.pending.done()) and self.state["phase"] in ("mapping", "continue_waiting_lock"):
                for role in ("odometry", "btc_mapping"):
                    item = self.children.get(role)
                    if item and item[0].poll() is not None:
                        proc, log = item
                        self._set_phase("error", f"{role} exited ({proc.returncode}); see {log.relative_to(self.root)}")
                        self.bridge.set_context(self.state["session_id"], "", "", "idle")
                        self.bridge.invalidate_pose()
                        break

            inputs = self.inputs.copy()
            if self.live_inputs:
                diag = self._sensor_diagnostics()
                inputs["diagnostics"] = diag
                inputs["can_restart"] = not self.closing.is_set()
                if inputs["phase"] == "running":
                    inputs["message"] = diag["summary"]
            return {
                **self.state,
                "nav_enabled": self.nav_enabled,
                "nav_startup": nav_startup,
                "inputs": inputs,
                "mapping_active": self.mapping_active(),
            }

    def mapping_active(self):
        with self.lock:
            phase, mode = self.state["phase"], self.state["mode"]
            return (phase in {"mapping_starting", "continue_waiting_lock", "mapping", "finalizing"}
                    or (mode == "mapping" and (phase != "error" or "btc_mapping" in self.children)))

    def _set_inputs(self, phase, message):
        with self.lock:
            self.inputs.update(phase=phase, message=message)

    @staticmethod
    def _eth_status(interface="enP2p1s0"):
        carrier = False
        try:
            carrier = (Path("/sys/class/net") / interface / "carrier").read_text().strip() == "1"
        except OSError:
            pass
        ip_addr = None
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                packed = fcntl.ioctl(sock.fileno(), 0x8915, struct.pack("256s", interface.encode("utf-8")[:15]))
                ip_addr = socket.inet_ntoa(packed[20:24])
        except OSError:
            pass
        return {"interface": interface, "up": carrier, "ip": ip_addr}

    @staticmethod
    def _read_heartbeat(path: Path, now_s: float):
        if path is None or not path.is_file():
            return None, None
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            updated = float(data.get("updated_utc") or path.stat().st_mtime)
            return data, max(0.0, now_s - updated)
        except (OSError, ValueError, TypeError):
            return None, None

    def _sensor_proc_state(self, name):
        if name in self.sensor_restarting:
            return "restarting", None
        item = self.sensor_procs.get(name)
        if item is None:
            return "stopped", None
        rc = item[0].poll()
        return ("alive", None) if rc is None else ("exited", rc)

    def _sensor_diagnostics(self):
        now_s = wall_time()
        eth = self._eth_status("enP2p1s0")
        ts_raw = None
        ts_path = Path("/run/dognav-time-sync/status.json")
        if ts_path.is_file():
            try:
                ts_raw = json.loads(ts_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                pass
        if ts_raw:
            ts_ready = bool(ts_raw.get("ready"))
            time_sync = {
                "status": "ok" if ts_ready else "warn",
                "ready": ts_ready,
                "phase": ts_raw.get("phase") or "",
                "reason": ts_raw.get("reason") or "",
                "lidar_state": ts_raw.get("lidar_state") or "unavailable",
            }
        else:
            time_sync = {"status": "warn", "ready": False, "phase": "missing", "reason": "no_status", "lidar_state": "unavailable"}

        inp_dir = self.inputs_dir

        # LiDAR
        l_state, l_rc = self._sensor_proc_state("lidar")
        l_data, l_age = self._read_heartbeat(inp_dir / "lidar_live.json" if inp_dir else None, now_s)
        if l_state == "restarting":
            lidar = {"status": "restarting", "hz": None, "age_s": None, "clock_ok": None, "alive": False}
        elif l_state == "exited":
            lidar = {"status": "exited", "hz": None, "age_s": None, "clock_ok": None, "alive": False, "returncode": l_rc}
        elif l_data is None:
            lidar = {"status": "waiting", "hz": None, "age_s": None, "clock_ok": None, "alive": l_state == "alive"}
        else:
            hms = l_data.get("host_minus_source_s")
            clock_ok = (abs(float(hms)) < 5.0) if hms is not None else None
            lidar = {
                "status": "ok" if l_age < 4.5 else "stale",
                "hz": round(float(l_data.get("hz") or 0.0), 1),
                "age_s": round(l_age, 1),
                "clock_ok": clock_ok,
                "count": int(l_data.get("count") or 0),
                "alive": l_state == "alive",
            }

        # IMU
        i_state, i_rc = self._sensor_proc_state("imu")
        i_data, i_age = self._read_heartbeat(inp_dir / "imu_live.json" if inp_dir else None, now_s)
        if i_state == "restarting":
            imu = {"status": "restarting", "hz": None, "age_s": None, "alive": False}
        elif i_state == "exited":
            imu = {"status": "exited", "hz": None, "age_s": None, "alive": False, "returncode": i_rc}
        elif i_data is None:
            imu = {"status": "waiting", "hz": None, "age_s": None, "alive": i_state == "alive"}
        else:
            hz_val = i_data.get("recent_hz") if i_data.get("recent_hz") is not None else i_data.get("hz")
            imu = {
                "status": "ok" if i_age < 4.5 else "stale",
                "hz": round(float(hz_val or 0.0), 1),
                "age_s": round(i_age, 1),
                "count": int(i_data.get("count") or 0),
                "alive": i_state == "alive",
            }

        # Camera
        c_state, c_rc = self._sensor_proc_state("camera")
        c_data, c_age = self._read_heartbeat(inp_dir / "camera_live.json" if inp_dir else None, now_s)
        if c_state == "restarting":
            camera = {"status": "restarting", "hz": None, "age_s": None, "reconnects": 0, "alive": False}
        elif c_state == "exited":
            camera = {"status": "exited", "hz": None, "age_s": None, "reconnects": 0, "alive": False, "returncode": c_rc}
        elif c_data is None:
            camera = {"status": "waiting", "hz": None, "age_s": None, "reconnects": 0, "alive": c_state == "alive"}
        else:
            c_hz = (c_data.get("hz") or {}).get("rgb")
            camera = {
                "status": "ok" if c_age < 4.5 else "stale",
                "hz": round(float(c_hz), 1) if c_hz is not None else None,
                "age_s": round(c_age, 1),
                "reconnects": int(c_data.get("reconnects") or 0),
                "alive": c_state == "alive",
            }

        def fmt(label, item, extra=""):
            st = item["status"]
            if st == "ok":
                return f"{label} {item['hz'] or '?'}Hz{extra}"
            return f"{label} " + {
                "stale": "断流", "exited": f"已退出({item.get('returncode')})",
                "restarting": "重连中…", "waiting": "等待",
            }.get(st, st)

        parts = [
            f"网口 {'UP' if eth['up'] else 'DOWN'}",
            "PTP 已锁" if time_sync["ready"] else f"PTP {time_sync['reason'] or time_sync['phase']}",
            fmt("LiDAR", lidar, "(未锁钟)" if lidar.get("clock_ok") is False else ""),
            fmt("IMU", imu),
            fmt("RGB-D", camera, f"(重连{camera['reconnects']})" if camera.get("reconnects") else ""),
        ]
        return {
            "ethernet": eth,
            "time_sync": time_sync,
            "lidar": lidar,
            "imu": imu,
            "camera": camera,
            "summary": " · ".join(parts),
        }

    def camera_preview_bytes(self):
        with self.lock:
            inp_dir = self.inputs_dir
        if inp_dir is None:
            return None
        path = inp_dir / "camera_preview.jpg"
        if not path.is_file():
            return None
        try:
            age = max(0.0, wall_time() - path.stat().st_mtime)
            return path.read_bytes(), age
        except OSError:
            return None

    # ------------------------------------------------------------------
    # Independent sensor subprocess management
    # ------------------------------------------------------------------
    def _sensor_cmd(self, name):
        if name == "camera":
            return [str(self.root / ".venv_camera/bin/python"), "-u",
                    str(self.root / "application/live/nonmotion_camera_bridge.py")]
        if name == "imu":
            return ["/usr/bin/python3", "-u", str(self.root / "application/live/nonmotion_imu_bridge.py")]
        if name == "lidar":
            return [str(self.root / "build/native_sensors/nonmotion_lidar_bridge")]
        raise ValueError(f"未知传感器目标：{name}")

    def _spawn_sensor(self, name, output_dir: Path):
        cmd = self._sensor_cmd(name)
        log = output_dir / f"{name}.log"
        hb = output_dir / SENSOR_HEARTBEATS[name]
        try:
            hb.unlink()
        except OSError:
            pass
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open("ab") as stream:
            proc = subprocess.Popen(
                cmd, cwd=str(output_dir), stdin=subprocess.DEVNULL,
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
                env={**os.environ, "PYTHONUNBUFFERED": "1", "ROS_LOG_DIR": str(output_dir / "ros")},
            )
        with self.lock:
            self.sensor_procs[name] = (proc, log)
            self.sensor_restarting.discard(name)
        return proc

    def _stop_sensor(self, name):
        with self.lock:
            item = self.sensor_procs.pop(name, None)
        if item is not None:
            _kill_process_group(item[0], grace_s=3.0)

    def restart_inputs(self, target="all"):
        target = (target or "all").strip().lower()
        valid = {"all", "camera", "lidar", "imu", "odometry"}
        if target not in valid:
            raise ValueError(f"不支持的重连目标：{target}（可选：camera / lidar / imu / all / odometry）")
        if self.closing.is_set():
            raise RuntimeError("工作台正在关闭。")

        # Safety first: if navigation is armed, safely disarm & stop before restarting sensors/odometry.
        if self.nav_enabled:
            self.stop_navigation(f"重连 {target}，已先停止导航并解除底盘控制")

        if target == "odometry":
            with self.lock:
                if "odometry" not in self.children and self.meta_path is None:
                    raise RuntimeError("当前没有正在运行的里程计进程。")
                self.odometry_auto_restarts = 0
                self.odometry_watchdog_pending = False
                self._submit_bg(self._restart_odometry_only)
            return {"accepted": True, "target": "odometry", "message": "正在重启里程计…"}

        if not self.live_inputs:
            raise RuntimeError("当前不是实机传感器接入模式。")

        targets = list(SENSOR_NAMES) if target == "all" else [target]
        with self.lock:
            self.pending_sensor_restarts.update(targets)
            self.sensor_restarting.update(targets)
            if self.input_thread is None or not self.input_thread.is_alive():
                self.input_thread = Thread(target=self._live_inputs, name="web-console-inputs", daemon=True)
                self.input_thread.start()
            self.inputs_wake.set()
        labels = {"camera": "RGB-D", "lidar": "LiDAR", "imu": "IMU", "all": "全部传感器"}
        will_restart_odom = target in ("lidar", "imu", "all") and ("odometry" in self.children)
        suffix = "（完成后自动重启里程计）" if will_restart_odom else ""
        return {"accepted": True, "target": target, "message": f"正在重连 {labels[target]}{suffix}…"}

    def _submit_bg(self, fn):
        if self.pending is not None and not self.pending.done():
            raise RuntimeError("已有会话操作正在进行，请稍候。")
        self.pending = self.worker.submit(fn)

    def _can_auto_recover_odometry(self):
        return (
            self.live_inputs
            and self.state["phase"] == "ready"
            and self.state["mode"] != "mapping"
            and not self.nav_enabled
            and self.meta_path is not None
            and self.odometry_auto_restarts < ODOM_AUTO_RESTART_MAX
        )

    def _append_odometry_log(self, message: str):
        ts = time.strftime("%Y-%m-%d %H:%M:%S %Z")
        line = f"\n=== [web_console] {ts} {message} ===\n"
        print(f"[web_console] {message}", flush=True)
        with self.lock:
            sid = self.state.get("session_id")
        if not sid:
            return
        log = self.runs / sid / "odometry.log"
        try:
            log.parent.mkdir(parents=True, exist_ok=True)
            with log.open("a", encoding="utf-8") as stream:
                stream.write(line)
        except OSError as exc:
            print(f"[web_console] failed appending odometry.log: {exc}", flush=True)

    def _maybe_auto_restart_odometry(self):
        if self.closing.is_set():
            return
        now = monotonic()
        with self.lock:
            if not self._can_auto_recover_odometry():
                self.odometry_sensors_ok_since_mono = None
                return
            if "odometry" not in self.children:
                return
            if self.pending is not None and not self.pending.done():
                return
            proc, _log = self.children["odometry"]
            rc = proc.poll()
            started_mono = self.odometry_started_mono

        odom_age = self.bridge.odom_age_s() if hasattr(self.bridge, "odom_age_s") else None
        if rc is None and odom_age is not None and odom_age < 2.0:
            if self.odometry_healthy_since_mono is None:
                self.odometry_healthy_since_mono = now
            elif (now - self.odometry_healthy_since_mono) >= ODOM_HEALTHY_RESET_S:
                with self.lock:
                    self.odometry_auto_restarts = 0
            self.odometry_watchdog_pending = False
            return
        else:
            self.odometry_healthy_since_mono = None

        diag = self._sensor_diagnostics()
        lidar_ok = (diag["lidar"]["status"] == "ok") and (diag["lidar"].get("clock_ok") is True)
        imu_ok = diag["imu"]["status"] == "ok"
        if not (lidar_ok and imu_ok):
            self.odometry_sensors_ok_since_mono = None
            return
        if self.odometry_sensors_ok_since_mono is None:
            self.odometry_sensors_ok_since_mono = now
        sensors_ready_s = now - self.odometry_sensors_ok_since_mono

        reason = None
        if rc is not None:
            reason = f"odometry process exited (returncode={rc})"
        elif odom_age is not None and odom_age > ODOM_STALE_TIMEOUT_S and sensors_ready_s >= 3.0:
            reason = f"/lio/odom stale for {odom_age:.1f}s while LiDAR+IMU ok"
        elif odom_age is None:
            wait_s = now - max(started_mono, self.odometry_sensors_ok_since_mono)
            if wait_s > ODOM_FIRST_FRAME_TIMEOUT_S:
                reason = f"no /lio/odom received for {wait_s:.1f}s while LiDAR+IMU ok"

        if reason is None:
            return
        with self.lock:
            if not self._can_auto_recover_odometry():
                return
            if (now - self.odometry_last_restart_mono) < ODOM_AUTO_RESTART_COOLDOWN_S:
                return
            self.odometry_auto_restarts += 1
            attempt = self.odometry_auto_restarts
            self.odometry_last_restart_mono = now
            self.odometry_watchdog_pending = False

        self._append_odometry_log(f"auto-restarting odometry (#{attempt}/{ODOM_AUTO_RESTART_MAX}): {reason}")
        try:
            self._restart_odometry_only()
            with self.lock:
                if self.state["phase"] == "ready":
                    self.state["message"] = f"已自动重启里程计（第 {attempt} 次：{reason}），正在等待重定位…"
        except Exception as exc:
            self._append_odometry_log(f"auto-restart odometry failed (#{attempt}): {exc}")

    def _restart_odometry_only(self):
        with self.lock:
            meta_path = self.meta_path
            mode = self.state["mode"]
            candidate = self.candidate
        if mode == "mapping" and candidate is not None:
            extrinsics = candidate / "localization/extrinsics.yaml"
        elif meta_path is not None:
            meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
            extrinsics = meta_path.parent / meta.get("extrinsics", "localization/extrinsics.yaml")
            if not extrinsics.is_file():
                extrinsics = self.root / "application/config/extrinsics.yaml"
        else:
            return
        self._stop("odometry")
        self.odometry_key = None
        self._odometry(extrinsics, IMU_INIT_SAMPLES, preserve=False)

    def _live_inputs(self):
        field_path = self.root / "runs/outdoor_field/session.lock"
        record_path = self.root.parent / "Code/build_bench/.record.lock"
        field_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            while not self.closing.is_set():
                with field_path.open("a") as field_f, record_path.open("a") as record_f:
                    try:
                        owner = "Field navigation"
                        fcntl.flock(field_f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        owner = "Full sensor recording"
                        fcntl.flock(record_f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        self._set_inputs("busy", f"{owner} 正在占用传感器硬件锁（等待释放或结束录制）。")
                        self.inputs_wake.wait(1.0)
                        self.inputs_wake.clear()
                        continue

                    if self.closing.is_set():
                        return

                    output = self.runs / f"inputs_{uuid4().hex}"
                    output.mkdir(parents=True, exist_ok=True)
                    with self.lock:
                        self.inputs_dir = output
                        self.pending_sensor_restarts.clear()
                        self.sensor_restarting.clear()
                    self._set_inputs("starting", "正在分别启动 RGB-D、LiDAR 和 IMU 独立进程…")

                    try:
                        for name in SENSOR_NAMES:
                            if self.closing.is_set():
                                break
                            self._spawn_sensor(name, output)
                        self._set_inputs("running", "传感器进程已启动，正在等待首帧…")

                        while not self.closing.is_set():
                            self.inputs_wake.wait(0.35)
                            self.inputs_wake.clear()
                            if self.closing.is_set():
                                break
                            with self.lock:
                                todo = list(self.pending_sensor_restarts)
                                self.pending_sensor_restarts.clear()
                            for name in todo:
                                if self.closing.is_set():
                                    break
                                print(f"[web_console] restarting sensor: {name}", flush=True)
                                self._stop_sensor(name)
                                self._spawn_sensor(name, output)
                            if (not self.closing.is_set()) and any(n in ("lidar", "imu") for n in todo):
                                with self.lock:
                                    has_odom = "odometry" in self.children
                                    busy = self.pending is not None and not self.pending.done()
                                if has_odom and not busy:
                                    print(f"[web_console] sensor reconnect ({','.join(todo)}) -> restarting odometry", flush=True)
                                    try:
                                        self._restart_odometry_only()
                                    except Exception as exc:
                                        print(f"[web_console] auto-restart odometry failed: {exc}", flush=True)
                            try:
                                self._maybe_auto_restart_odometry()
                            except Exception as exc:
                                print(f"[web_console] odometry watchdog error: {exc}", flush=True)
                    finally:
                        for name in SENSOR_NAMES:
                            self._stop_sensor(name)
                        with self.lock:
                            if self.inputs_dir == output:
                                self.inputs_dir = None
                    return
        except (OSError, ImportError, RuntimeError) as error:
            if not self.closing.is_set():
                self._set_inputs("error", str(error))

    # ------------------------------------------------------------------
    # Public session & navigation operations
    # ------------------------------------------------------------------
    def _cancel_relocalizer(self, reason: str):
        reloc = getattr(self, "relocalizer", None)
        if reloc is not None and reloc.is_active():
            reloc.cancel(reason)

    def load(self, meta_path: Path):
        read_bundle(meta_path)
        self._cancel_relocalizer("切换地图，已停止自动重定位。")
        if self.nav_enabled:
            self.stop_navigation("切换地图，已先停止导航")
        with self.lock:
            self.odometry_auto_restarts = 0
            self.odometry_last_restart_mono = 0.0
            self.odometry_watchdog_pending = False
        self._submit("loading", "正在加载 v2 地图、校验 /map 并启动 BTC 定位与统一导航栈…", self._load, meta_path)

    def start_mapping(self, name: str):
        name = (name or "").strip()
        if not name:
            raise ValueError("请输入新地图名称。")
        self._cancel_relocalizer("开始建图，已停止自动重定位。")
        if self.nav_enabled:
            self.stop_navigation("开始建图，已先停止导航")
        self._submit("mapping_starting", "正在准备新的 BTC + 2.5D 建图会话…", self._start_mapping, name)

    def start_continue_mapping(self, meta_path: Path):
        view, *_ = read_bundle(meta_path)
        if not view.get("can_continue_mapping"):
            raise RuntimeError("该地图缺少 mapping_state/pose_graph.bin，无法继续建图。")
        self._cancel_relocalizer("继续建图，已停止自动重定位。")
        if self.nav_enabled:
            self.stop_navigation("继续建图，已先停止导航")
        self._submit(
            "mapping_starting",
            f"正在基于地图「{view['name']}」启动二次建图会话…",
            self._start_continue_mapping,
            meta_path,
        )

    def finish_mapping(self):
        with self.lock:
            cur = self.snapshot()["phase"]
            if cur == "continue_waiting_lock":
                raise RuntimeError("二次建图尚未完成 BTC 双锁定位，请先移动机器狗完成重定位后再封版。")
        self._submit("finalizing", "正在运行 GNC-LM 封版并导出 v2 双地图…", self._finish_mapping, required="mapping")

    def clear_pose(self):
        """Instant BTC relocalization reset via /localization/clear without restarting LIO or reloading map."""
        self._cancel_relocalizer("手动清除定位，已停止自动重定位。")
        if self.nav_enabled:
            self.stop_navigation("重新定位，已先停止导航")
        with self.lock:
            if self.closing.is_set() or (self.pending is not None and not self.pending.done()):
                raise RuntimeError("已有会话操作正在进行或控制台正在关闭。")
            if self.state["phase"] != "ready" or self.state["mode"] != "localization":
                raise RuntimeError("请先加载一张导航地图。")
        msg = self.bridge.clear_localization()
        with self.lock:
            self._set_phase("ready", "已触发 BTC 重新定位（Stage A 双锁搜索中），请移动机器人 ≥ 2 m。")
        return {"accepted": True, "message": msg or "已触发 BTC 重新定位"}

    def reload_nav_places(self):
        """Lightweight refresh of nav stack (place_registry + nav_executive) after saving active map annotations."""
        with self.lock:
            if self.state["phase"] != "ready" or self.nav_enabled or self.meta_path is None:
                return
            if self.pending is not None and not self.pending.done():
                return
            self.pending = self.worker.submit(self._reload_nav_only)

    def start_navigation(self):
        """Instant arm/enable on the already-running unified Nav2 stack (zero map/Nav2 reload)."""
        with self.lock:
            if self.closing.is_set():
                raise RuntimeError("工作台正在关闭。")
            if self.state["phase"] != "ready" or self.state["mode"] != "localization":
                raise RuntimeError("请先在地图库加载一张地图，再开启导航。")
            if not self.bridge.has_static_map():
                raise RuntimeError("地图 /map 尚未就绪，请重新加载地图。")
            self.state.pop("field_stop_message", None)
            nav_item = self.children.get("nav")
            if nav_item is None or nav_item[0].poll() is not None:
                self._launch_nav_locked()
            self.nav_enabled = True
            self.state["nav_enabled"] = True
            if self.field_agent:
                self.field_agent.enable()
            if self.live_inputs and "field_bag" not in self.children:
                self._start_field_bag()
            self._set_phase("ready", "导航已开启，可以发送目的地指令（语音或文字）。")

        armed_msg = ""
        if self.field_agent:
            try:
                res = self.field_agent.arm()
                armed_msg = res.get("message", "")
            except RuntimeError as exc:
                armed_msg = str(exc)
        return {
            "accepted": True,
            "nav_enabled": True,
            "message": f"导航已开启（{armed_msg}）" if armed_msg else "导航已开启，可以发送目的地指令。",
        }

    def stop_navigation(self, reason="操作员已停止导航（遥控接管）"):
        """Highest-priority immediate stop/takeover."""
        self._cancel_relocalizer(reason)
        with self.lock:
            was_nav = self.nav_enabled
            cur_phase = self.state["phase"]
            self.nav_enabled = False
            self.state["nav_enabled"] = False
            self.state["field_stop_message"] = reason
            if self.field_agent:
                self.field_agent.revoke()
            if cur_phase == "ready" and was_nav:
                self._set_phase("ready", f"{reason}；地图与定位保持运行。")

        stop_result = {"success": True, "message": reason}
        if self.field_agent:
            stop_result = self.field_agent.stop()
            print(f"[web_console] stop_navigation disarm/cancel: {stop_result}", flush=True)
            with self.lock:
                self.state["field_stop_message"] = stop_result.get("message", reason)

        Thread(target=self._stop_field_bag, name="stop-field-bag", daemon=True).start()

        if cur_phase in ("error", "loading", "mapping_starting", "continue_waiting_lock"):
            Thread(target=self._reset_session_to_idle, name="reset-session-idle", daemon=True).start()
            return {
                "accepted": True,
                "nav_enabled": False,
                "resetting": True,
                "success": True,
                "message": "已停止并正在清理会话，稍后可重新选择地图或建图。",
            }

        if not was_nav:
            return {
                "accepted": True,
                "nav_enabled": False,
                "success": stop_result.get("success", True),
                "message": "已发送底盘解除控制指令（当前处于待命状态，未授权运动）。",
            }

        return {"accepted": True, "nav_enabled": False, **stop_result}

    def _reset_session_to_idle(self):
        with self.lock:
            if self.field_agent:
                self.field_agent.revoke()
                self.field_agent.set_session(None)
        self._stop_field_bag()
        for role in ("nav", "btc_mapping", "btc_localization", "map", "odometry"):
            try:
                self._stop(role)
            except Exception as exc:
                print(f"[web_console] reset stop {role} error: {exc}", flush=True)
        self._cleanup_segformer_socket()
        with self.lock:
            self.nav_enabled = False
            self.odometry_key = None
            self.meta_path = None
            self.candidate = None
            self.mapping_mode = None
            self.source_map_dir = None
            self.target_map_id = None
            self.nav_startup_path = None
            self.state.update(
                phase="idle", mode="idle", map_id=None, map_version=None,
                session_id=None, nav_enabled=False, mapping_mode=None,
                message="会话已停止并重置，请选择地图点击「加载地图」。",
            )
            self.state.pop("field_recording", None)
            self.state.pop("field_stop_message", None)
            self.bridge.set_context(None, "", "", "idle")
            self.bridge.invalidate_pose()

    def _safe_disarm_and_stop_bag(self):
        if self.field_agent:
            try:
                self.field_agent.stop()
            except Exception:
                pass
        self._stop_field_bag()

    def _cleanup_segformer_socket(self):
        sock = self.segformer_socket
        self.segformer_socket = None
        if sock:
            try:
                Path(sock).unlink()
            except OSError:
                pass

    def close(self):
        self.closing.set()
        self.inputs_wake.set()
        self._cancel_relocalizer("工作台正在关闭。")
        if self.field_agent:
            self.field_agent.revoke()
            try:
                self.field_agent.stop()
            except Exception:
                pass
        stops = [
            self.worker.submit(self._stop_field_bag),
            *(self.worker.submit(self._stop, role) for role in ("nav", "btc_mapping", "btc_localization", "map", "odometry")),
        ]
        try:
            self.worker.shutdown(wait=True)
            for stop in stops:
                stop.result()
        finally:
            self._cleanup_segformer_socket()
            if self.input_thread is not None:
                self.input_thread.join(timeout=10)

    # ------------------------------------------------------------------
    # Internal workflow machinery
    # ------------------------------------------------------------------
    def _set_phase(self, phase, message):
        with self.lock:
            self.state.update(phase=phase, message=message, nav_enabled=self.nav_enabled)

    def _submit(self, phase, message, action, *args, required=None, preserve_pose=False):
        with self.lock:
            if self.closing.is_set() or (self.pending is not None and not self.pending.done()):
                raise RuntimeError("已有会话操作正在进行或控制台正在关闭。")
            current = self.snapshot()["phase"]
            if required and current != required:
                raise RuntimeError(f"当前状态为 {current}，无法执行此操作（需要 {required}）。")
            if not required and current in ("mapping", "continue_waiting_lock"):
                raise RuntimeError("请先点击「完成建图」结束当前建图会话。")
            self._set_phase(phase, message)
            if not preserve_pose:
                self.bridge.set_context(self.state["session_id"], "", "", "idle")
                self.bridge.invalidate_pose()
            self.pending = self.worker.submit(self._perform, action, args, preserve_pose)

    def _perform(self, action, args, preserve_pose):
        try:
            action(*args)
        except Exception as error:
            with self.lock:
                if not preserve_pose:
                    self.bridge.set_context(self.state["session_id"], "", "", "idle")
                    self.bridge.invalidate_pose()
                self.nav_enabled = False
                self._set_phase("ready" if preserve_pose else "error", str(error))

    def _session(self, map_id, version, frame, mode, session_id=None, staging_dir=None, mapping_mode=None):
        with self.lock:
            session_id = session_id or uuid4().hex
            self.state.update(
                session_id=session_id, mode=mode, map_id=map_id,
                map_version=version, nav_enabled=False, mapping_mode=mapping_mode,
            )
            self.state.pop("field_recording", None)
            self.state.pop("field_stop_message", None)
            self.bridge.set_context(session_id, version, frame, mode, staging_dir=staging_dir)
        return session_id

    def _spawn(self, args, log, *, pass_fds=()):
        if self.closing.is_set():
            raise RuntimeError("The console is closing.")
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open("ab") as stream:
            return subprocess.Popen(
                args, cwd=self.root, stdin=subprocess.DEVNULL, stdout=stream,
                stderr=subprocess.STDOUT, start_new_session=True, pass_fds=pass_fds,
                env={**os.environ, "PYTHONUNBUFFERED": "1", "ROS_LOG_DIR": str(log.parent / "ros")},
            )

    def _launch(self, role, **kwargs):
        log = self.runs / self.state["session_id"] / f"{role}.log"
        args = [
            "ros2", "launch", "--noninteractive", str(self.launch),
            f"workspace:={self.root}", f"group:={role}", f"use_sim_time:={self.sim}",
            f"owner_pid:={os.getpid()}",
        ]
        if role in ("nav", "btc_mapping", "btc_localization"):
            args.append(f"output_dir:={log.parent}")
        if role == "btc_mapping":
            args.append(f"process_status_file:={log.with_suffix('.processes.jsonl')}")
        args.extend(f"{key}:={value}" for key, value in kwargs.items() if value is not None and str(value) != "")
        self.children[role] = (self._spawn(args, log), log)
        return log

    def _stop(self, role, *, require_clean=False):
        if role not in self.children:
            return
        process, log = self.children[role]
        if role in {"nav", "field", "planner", "map", "odometry"}:
            try:
                from outdoor_field_session import stop_process_group
                stop_process_group(process, lambda msg: print(msg, flush=True), f"web-{role}")
            except ProcessLookupError:
                process.wait()
            except ImportError:
                _kill_process_group(process, grace_s=8.0)
            self.children.pop(role, None)
            return

        timed_out = False
        is_mapping = (role == "btc_mapping")
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=45 if is_mapping else 15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
                timed_out = True

        # Ensure no orphaned children (btc_mapping_node / segformer_mask_service / btc_localization_node) survive.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            pass
        else:
            if require_clean:
                raise RuntimeError(f"未确认建图进程组 {process.pid} 已退出。日志：{log.relative_to(self.root)}")
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            reap_deadline = monotonic() + 5.0
            while monotonic() < reap_deadline:
                try:
                    os.killpg(process.pid, 0)
                except ProcessLookupError:
                    break
                sleep(0.1)
            kill_deadline = monotonic() + 5.0
            while monotonic() < kill_deadline:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    break
                sleep(0.1)
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                pass
            else:
                raise RuntimeError(f"未确认进程组 {process.pid} 已退出。日志：{log.relative_to(self.root)}")

        self.children.pop(role, None)
        if require_clean:
            if timed_out:
                raise RuntimeError(f"建图进程关闭超时，候选目录已保留。日志：{log.relative_to(self.root)}")
            require_clean_exit(log.with_suffix(".processes.jsonl"), process.returncode)

    def _odometry(self, extrinsics, imu_init_samples, *, preserve=False):
        key = extrinsics.read_bytes(), imu_init_samples
        if (not preserve or not self.odometry_key or key[0] != self.odometry_key[0]
                or key[1] != self.odometry_key[1]
                or "odometry" not in self.children or self.children["odometry"][0].poll() is not None):
            self._stop("odometry")
            if hasattr(self.bridge, "reset_odom_watch"):
                self.bridge.reset_odom_watch()
            self._launch("odometry", extrinsics=extrinsics, imu_init_samples=imu_init_samples)
            self.odometry_started_mono = monotonic()
            self.odometry_healthy_since_mono = None
            self.odometry_watchdog_pending = False
            self.odometry_key = key

    def _launch_map_verified(self, meta_path: Path, expected_frame: str):
        """Launch map_server and explicitly verify /map is received (retry once on lifecycle timeout)."""
        for attempt in (1, 2):
            self.bridge.reset_static_map_watch()
            log = self._launch("map", map_meta=meta_path)
            proc = self.children["map"][0]
            deadline = monotonic() + MAP_READY_TIMEOUT_S
            while monotonic() < deadline:
                if self.closing.is_set():
                    return
                if self.bridge.has_static_map(expected_frame):
                    print(f"[web_console] /map verified on attempt {attempt} (frame={expected_frame})", flush=True)
                    return
                if proc.poll() is not None:
                    break
                sleep(0.2)
            print(f"[web_console] /map not received on attempt {attempt}; stopping map_server", flush=True)
            self._stop("map")
            if attempt == 1 and not self.closing.is_set():
                self._set_phase("loading", "首次地图服务激活超时，正在自动重试发布 /map…")
                sleep(0.5)
        raise RuntimeError(f"地图服务未能成功发布 /map，未启动导航规划器。请查看 {log.relative_to(self.root)}")

    def _launch_nav_locked(self):
        self.nav_startup_path = self.runs / self.state["session_id"] / "nav_startup.json"
        self.nav_startup_path.parent.mkdir(parents=True, exist_ok=True)
        self.nav_startup_path.write_text(
            json.dumps({"phase": "waiting_localization", "message": ""}), encoding="utf-8",
        )
        start_base = "true" if (self.live_inputs and self.sim == "false") else "false"
        self._launch(
            "nav",
            map_meta=self.meta_path,
            startup_status_file=self.nav_startup_path,
            start_base_bridge=start_base,
        )

    def _reload_nav_only(self):
        with self.lock:
            if self.state["phase"] != "ready" or self.nav_enabled or self.meta_path is None:
                return
            meta = yaml.safe_load(self.meta_path.read_text(encoding="utf-8"))
            frame = meta.get("frame") or meta.get("frame_id") or "map"
        self._stop("nav")
        with self.lock:
            if self.closing.is_set() or self.state["phase"] != "ready":
                return
            self._launch_nav_locked()
            if self.field_agent:
                self.field_agent.set_session(self.state["session_id"], frame)
                self.field_agent.revoke()

    def _start_field_bag(self):
        with self.bag_lock:
            if "field_bag" in self.children and self.children["field_bag"][0].poll() is None:
                return
            output = self.runs / self.state["session_id"] / f"field_{uuid4().hex}"
            bag, log = output / "bag", output / "recorder.log"
            command = [
                "ros2", "bag", "record", "-s", "mcap", "--storage-preset-profile", "zstd_fast",
                "--max-bag-size", "1073741824", "--disable-keyboard-controls", "--include-hidden-topics",
                "-o", str(bag), "--topics", *FIELD_BAG_TOPICS,
            ]
            with self.lock:
                self.state["field_recording"] = {"status": "recording", "bag": str(bag.relative_to(self.root))}
            try:
                self.children["field_bag"] = self._spawn(command, log), log
            except OSError as error:
                self._recording_failed(log, str(error))

    def _recording_failed(self, log, reason):
        with self.lock:
            recording = self.state.get("field_recording")
            if recording and recording["status"] != "failed":
                message = f"{reason}; see {log.relative_to(self.root)}"
                self.state["field_recording"] = {**recording, "status": "failed", "message": message}
                print(f"Web field recording: {message}", flush=True)

    def _stop_field_bag(self):
        with self.bag_lock:
            recorder = self.children.get("field_bag")
            if recorder is None:
                return
            process, log = recorder
            try:
                self._stop("field_bag")
            except OSError as error:
                self._recording_failed(log, str(error))
                return
            if process.returncode != 0 or not (log.parent / "bag/metadata.yaml").is_file():
                self._recording_failed(log, f"bag flush unconfirmed ({process.returncode})")
            else:
                with self.lock:
                    recording = self.state.get("field_recording")
                    if recording and recording["status"] == "recording":
                        self.state["field_recording"] = {**recording, "status": "saved"}

    def _load(self, meta_path: Path, *, preserve_lio=False, initial_map_to_odom=None):
        read_bundle(meta_path)
        meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
        directory = meta_path.parent
        frame = meta.get("frame") or meta.get("frame_id") or "map"
        extrinsics = directory / meta.get("extrinsics", "localization/extrinsics.yaml")
        if not extrinsics.is_file():
            extrinsics = self.root / "application/config/extrinsics.yaml"

        if self.field_agent:
            self.field_agent.revoke()
            if "nav" in self.children:
                try:
                    self.field_agent.stop()
                except Exception:
                    pass
            self.field_agent.set_session(None)
        self._stop_field_bag()
        self._stop("nav")
        self._stop("btc_mapping")
        self._stop("btc_localization")
        self._stop("map")

        self.meta_path = meta_path
        self.candidate = None
        self.mapping_mode = None
        self.source_map_dir = None
        self.target_map_id = None
        self.nav_enabled = False
        session_id = self._session(directory.name, str(meta["map_version"]), frame, "localization")
        self._odometry(extrinsics, IMU_INIT_SAMPLES, preserve=preserve_lio)

        # Explicitly verify /map arrives before starting Nav2 (prevents dummy 5m x 5m costmap bug)
        self._set_phase("loading", "正在启动 map_server 并校验 /map 发布…")
        self._launch_map_verified(meta_path, frame)

        self._set_phase("loading", "正在启动 BTC 定位与统一 Nav2 导航栈…")
        pose7 = _valid_pose7(initial_map_to_odom)
        self._launch(
            "btc_localization",
            map_dir=directory,
            btc_config=self._btc_config_path(),
            map_frame=frame,
            initial_map_to_odom=json.dumps(pose7) if pose7 is not None else "",
        )
        with self.lock:
            self._launch_nav_locked()
            if self.field_agent:
                self.field_agent.set_session(session_id, frame)
                self.field_agent.revoke()
        if pose7 is not None:
            self._set_phase("ready", "新地图已封版并无缝切入 BTC Stage B 定位；点击「开启导航」即可授权运动。")
        else:
            self._set_phase("ready", "地图已加载（/map 已确认），等待 BTC 双锁定位；点击「开启导航」即可授权运动。")

    def _prepare_mapping_common(self, *, mode: str, map_id: str, display_name: str, frame: str,
                                extrinsics_src: Path, source_map_dir: Path | None):
        session_id = uuid4().hex
        staging_name = map_id if mode == "new" else f"continue_{map_id}_{session_id[:12]}"
        staging_dir = self.root / "maps/.web_console_staging" / staging_name
        localization_dir = staging_dir / "localization"
        localization_dir.mkdir(parents=True, exist_ok=True)
        extrinsics = localization_dir / "extrinsics.yaml"
        shutil.copyfile(extrinsics_src, extrinsics)

        if self.field_agent:
            self.field_agent.revoke()
            self.field_agent.set_session(None)
        self._stop_field_bag()
        self._stop("nav")
        self._stop("btc_mapping")
        self._stop("btc_localization")
        self._stop("map")
        self._stop("odometry")
        self._cleanup_segformer_socket()

        segformer_socket = f"/tmp/btc_segformer_{session_id[:12]}.sock"
        try:
            Path(segformer_socket).unlink()
        except OSError:
            pass
        self.segformer_socket = segformer_socket

        version = f"{mode}_{session_id}"
        self._session(
            map_id, version, frame, "mapping",
            session_id=session_id, staging_dir=staging_dir, mapping_mode=mode,
        )
        self.candidate = staging_dir
        self.map_name = display_name
        self.mapping_mode = mode
        self.source_map_dir = source_map_dir
        self.target_map_id = map_id

        self._odometry(extrinsics, IMU_INIT_SAMPLES)
        self._launch(
            "btc_mapping",
            mode=mode,
            source_map_dir=str(source_map_dir) if source_map_dir is not None else "",
            staging_dir=staging_dir,
            map_id=map_id,
            display_name=display_name,
            btc_config=self._btc_config_path(),
            extrinsics_path=extrinsics,
            segformer_socket=segformer_socket,
            map_frame=frame,
        )

    def _start_mapping(self, name: str):
        session_tag = uuid4().hex[:12]
        slug = re.sub(r"[^\w-]+", "-", name).strip("-")[:48] or "map"
        map_id = f"{slug}_{session_tag}"
        extrinsics_src = self.root / "application/config/extrinsics.yaml"
        self._prepare_mapping_common(
            mode="new",
            map_id=map_id,
            display_name=name,
            frame="map",
            extrinsics_src=extrinsics_src,
            source_map_dir=None,
        )
        self._set_phase("mapping", "正在建图（BTC + 2.5D 语义双地图）；等待 RGB-D/LiDAR/IMU 与实时预览…")

    def _start_continue_mapping(self, meta_path: Path):
        read_bundle(meta_path)
        source_dir = meta_path.parent.resolve()
        source_meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
        frame = source_meta.get("frame") or source_meta.get("frame_id") or "map"
        display_name = source_meta.get("display_name", source_dir.name)
        extrinsics_src = source_dir / source_meta.get("extrinsics", "localization/extrinsics.yaml")
        if not extrinsics_src.is_file():
            extrinsics_src = self.root / "application/config/extrinsics.yaml"
        self._prepare_mapping_common(
            mode="continue",
            map_id=source_dir.name,
            display_name=display_name,
            frame=frame,
            extrinsics_src=extrinsics_src,
            source_map_dir=source_dir,
        )
        self._set_phase("continue_waiting_lock", "二次建图已启动：等待 BTC 冷启动双锁定位（请移动 ≥ 2 m）…")

    def _atomic_commit_bundle(self, staging_dir: Path, target_map_id: str, mode: str) -> Path:
        maps_root = self.root / "maps"
        maps_root.mkdir(parents=True, exist_ok=True)
        registered = maps_root / target_map_id

        # Remove transient live preview artifacts before sealing the map bundle.
        for temp_name in ("live_preview.png", "live_preview.json"):
            try:
                (staging_dir / temp_name).unlink()
            except OSError:
                pass

        if mode == "new":
            if registered.exists():
                raise RuntimeError(f"新地图 ID {target_map_id} 已存在，未覆盖旧目录。")
            staging_dir.rename(registered)
            export_catalog(registered / "map_meta.yaml")
            return registered

        if mode == "continue":
            if not registered.is_dir():
                raise RuntimeError(f"原地图目录 {target_map_id} 不存在，无法执行原地升级。")
            swap_tmp = maps_root / f".prev_swap_{target_map_id}_{uuid4().hex[:8]}"
            registered.rename(swap_tmp)
            try:
                staging_dir.rename(registered)
            except Exception:
                # Roll back atomically if moving the upgraded staging dir fails.
                if not registered.exists() and swap_tmp.exists():
                    swap_tmp.rename(registered)
                raise
            # Strip any nested previous backup so backups never accumulate recursively,
            # then keep one clean rollback snapshot at maps/<map_id>/.prev_backup.
            nested_prev = swap_tmp / ".prev_backup"
            if nested_prev.exists():
                shutil.rmtree(nested_prev, ignore_errors=True)
            prev_backup = registered / ".prev_backup"
            if prev_backup.exists():
                shutil.rmtree(prev_backup, ignore_errors=True)
            swap_tmp.rename(prev_backup)
            export_catalog(registered / "map_meta.yaml")
            return registered

        raise ValueError(f"未知建图模式：{mode}")

    def _finish_mapping(self):
        process, log = self.children["btc_mapping"]
        self.bridge.finalize_mapping(self.closing, process, log.relative_to(self.root), timeout_s=FINALIZE_TIMEOUT_S)
        self._set_phase("finalizing", "GNC-LM 封版完成，正在关闭建图与语义进程…")
        self._stop("btc_mapping", require_clean=True)
        self._cleanup_segformer_socket()

        staging_dir = self.candidate
        meta_path = staging_dir / "map_meta.yaml"
        if not meta_path.is_file():
            raise RuntimeError(f"建图封版后未生成 map_meta.yaml，候选目录已保留：{staging_dir}")

        meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
        frame = meta.get("frame") or meta.get("frame_id") or "map"
        meta.setdefault("frame_id", frame)
        meta.setdefault("frame", frame)
        meta.setdefault("units", "m")
        if self.map_name:
            meta["display_name"] = self.map_name
        meta_path.write_text(yaml.safe_dump(meta, allow_unicode=True, sort_keys=False), encoding="utf-8")

        annotations_rel = meta.get("annotations", "annotations/annotations.yaml")
        annotations_path = staging_dir / annotations_rel
        if not annotations_path.is_file():
            annotations_path.parent.mkdir(parents=True, exist_ok=True)
            annotations_path.write_text(
                yaml.safe_dump({
                    "frame": frame, "units": "m",
                    "map_version": str(meta["map_version"]), "annotations": [],
                }, allow_unicode=True, sort_keys=False),
                encoding="utf-8",
            )

        # Validate complete v2 bundle BEFORE swapping into maps/.
        read_bundle(meta_path)
        final_map_to_odom = _valid_pose7(meta.get("final_map_to_odom"))

        self._set_phase("finalizing", "正在原子写入地图包并更新地点目录…")
        registered = self._atomic_commit_bundle(staging_dir, self.target_map_id, self.mapping_mode)

        self._set_phase("loading", "地图封版完成，正在无缝切入 Stage B 定位与统一导航栈…")
        self._load(registered / "map_meta.yaml", preserve_lio=True, initial_map_to_odom=final_map_to_odom)
