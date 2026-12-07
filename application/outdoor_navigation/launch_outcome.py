"""Native launch child outcomes, independent of measurement quality or log severity."""
import json
from pathlib import Path
import sys


def record_process_event(path, kind, event):
    record = dict(event=kind, pid=event.pid, name=event.process_name)
    if kind == "exit":
        record["returncode"] = event.returncode
    with Path(path).open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record) + "\n")


def require_clean_exit(path, supervisor_returncode):
    if supervisor_returncode != 0:
        raise RuntimeError(f"ROS launch exited with {supervisor_returncode}; candidate kept. See {path}")
    events = [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()]
    started = {event["pid"]: event["name"] for event in events if event["event"] == "start"}
    exited = {event["pid"]: event["returncode"] for event in events if event["event"] == "exit"}
    if not started or started.keys() != exited.keys():
        raise RuntimeError(f"Incomplete ROS child exit records; candidate kept. See {path}")
    failed = {started[pid]: code for pid, code in exited.items() if code != 0}
    if failed:
        raise RuntimeError(f"ROS nodes exited abnormally: {failed}; candidate kept. See {path}")
    return {started[pid]: code for pid, code in exited.items()}


if __name__ == "__main__":
    print(json.dumps(require_clean_exit(sys.argv[1], int(sys.argv[2]))))
