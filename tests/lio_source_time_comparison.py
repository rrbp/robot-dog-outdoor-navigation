"""Compare the completed full LIO run with the saved decoder scan index."""
import csv
import json
from pathlib import Path

ROOT = Path("/home/zhaolab/outdoor_navigation")
SOURCE = ROOT / "tests/output/outdoor_walk01_full_v2/decoded/scans.csv"
OUTPUT = ROOT / "tests/output/lio_full192s_reliable"

scans = list(csv.DictReader(SOURCE.open()))
trajectory = list(csv.DictReader((OUTPUT / "trajectory.csv").open()))
matched = scans[-len(trajectory):]
delta = [int(scan["end_utc_ns"]) - int(row["utc_ns"]) for scan, row in zip(matched, trajectory)]
report = {
    "source_scan_count": len(scans),
    "output_count": len(trajectory),
    "initialization_scan_count": len(scans) - len(trajectory),
    "first_output_source_frame_index": int(matched[0]["frame_index"]),
    "last_output_source_frame_index": int(matched[-1]["frame_index"]),
    "source_end_minus_output_ns_min_max": [min(delta), max(delta)],
    "source_last_scan_end_utc_ns": int(scans[-1]["end_utc_ns"]),
    "last_output_utc_ns": int(trajectory[-1]["utc_ns"]),
    "interpretation": "One ordered output per retained source scan after initialization. Timestamp is the last retained point after range/stride filtering; it can precede the unfiltered scan end by microseconds.",
}
(OUTPUT / "source_time_comparison.json").write_text(json.dumps(report, indent=2) + "\n")
print(json.dumps(report, indent=2))
