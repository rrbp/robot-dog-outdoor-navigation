"""Read the shared clock service; never start or stop clock helpers."""
import json
import time
from pathlib import Path

class ServiceClockSync:
    def __init__(self, cfg, folder, status_path="/run/dognav-time-sync/status.json"):
        self.cfg = cfg
        self.folder = folder
        self.status_path = Path(status_path)

    def _read(self):
        data = json.loads(self.status_path.read_text())
        age = (time.monotonic_ns() - data["host_mono_ns"]) / 1e9
        data["fresh"] = 0 <= age < 4
        return data

    def start(self):
        try:
            data = self._read()
        except (OSError, ValueError, KeyError) as error:
            raise RuntimeError(f"Clock service status unavailable: {self.status_path}: {error}") from error
        # Freshness remains diagnostic; recorded clock metadata is not an admission gate.
        self.offset = data["utc_tai_offset_seconds"]
        self.leaps = data["leaps"]
        (self.folder / "clock_service.json").write_text(json.dumps(dict(
            managed_by_system_service=True, status_path=str(self.status_path),
            initial_status=data), indent=2) + "\n")

    def phc_status(self):
        try:
            data = self._read()
            return dict(ready=bool(data["fresh"] and data["phc"]["ready"]),
                        offset_ns=data["phc"]["offset_ns"], phase=data["phase"],
                        lidar_state=data["lidar_state"])
        except (OSError, ValueError, KeyError) as error:
            return dict(ready=False, offset_ns=None, error=str(error))

    def healthy(self):
        try:
            data = self._read()
            return bool(data["fresh"] and data["ready"] and
                        data["helpers_healthy"] and data["phc"]["ready"])
        except (OSError, ValueError, KeyError):
            return False

    def stop(self):
        pass  # Shared service owns helpers and its continuous diagnostic logs.
