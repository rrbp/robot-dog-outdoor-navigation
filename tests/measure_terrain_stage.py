"""Measure an authorized offline stage and its own process tree, not the whole board."""
from pathlib import Path
import json
import subprocess
import sys
import time

output = Path(sys.argv[1])
command = sys.argv[2:]
output.mkdir(parents=True, exist_ok=True)
samples = []
started = time.time()
clock = time.perf_counter()
with (output / "stage.log").open("w") as log:
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    while process.poll() is None:
        rows = [line.split(None, 3) for line in subprocess.check_output(
            ["ps", "-e", "-o", "pid=,ppid=,rss=,comm="], text=True).splitlines()]
        descendants = {process.pid}
        previous = set()
        while previous != descendants:
            previous = descendants.copy()
            descendants.update(int(pid) for pid, ppid, rss, name in rows if int(ppid) in descendants)
        members = [[int(pid), int(rss), name] for pid, ppid, rss, name in rows if int(pid) in descendants]
        available = next(int(line.split()[1]) for line in Path("/proc/meminfo").read_text().splitlines()
                         if line.startswith("MemAvailable:"))
        samples.append({"elapsed_s": time.perf_counter() - clock, "tree_rss_kib": sum(row[1] for row in members),
                        "system_available_kib": available, "processes": members})
        time.sleep(1)
result = {"command": command, "started_unix_s": started, "wall_s": time.perf_counter() - clock,
          "exit_code": process.returncode, "sample_period_s": 1,
          "peak_tree_rss_kib": max(row["tree_rss_kib"] for row in samples),
          "rss_definition": "Sum of resident pages for this stage and descendants; shared pages may be counted more than once; GPU allocations not separately measured.",
          "samples": samples}
(output / "resources.json").write_text(json.dumps(result, indent=2))
print(json.dumps({key: value for key, value in result.items() if key != "samples"}, indent=2), flush=True)
sys.exit(process.returncode)
