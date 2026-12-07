"""Controlled ROS Info/clock guard test; never evidence of visual localization."""
from pathlib import Path
import json
import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import Info
from std_msgs.msg import String

from outdoor_navigation.localization_state import LocalizationState


def main():
    rclpy.init()
    state = LocalizationState()
    driver = Node("controlled_state_driver")
    mock = Node("rtabmap", namespace="rtabmap")
    mock.declare_parameter("RGBD/ProximityBySpace", "false")
    clock = driver.create_publisher(Clock, "/clock", 10)
    publisher = driver.create_publisher(Info, "/rtabmap/info", 10)
    phase, rows = ["startup"], []
    driver.create_subscription(String, "/localization/state",
                               lambda msg: rows.append({"phase": phase[0], **json.loads(msg.data)}), 100)
    executor = SingleThreadedExecutor()
    for node in [state, driver, mock]:
        executor.add_node(node)
    for _ in range(30):
        executor.spin_once(timeout_sec=0.02)
    for name, start, stop, loop_id, proximity_id, stamp_mode in [
            ("proximity_only", 1000, 1030, 0, 9, "current"),
            ("fresh_visual", 1030, 1060, 7, 0, "current"),
            ("stale_delivery", 1060, 1090, 7, 0, "old"),
            ("fresh_match", 1090, 1120, 7, 0, "current"),
            ("info_without_match", 1120, 1250, 0, 0, "current"),
            ("no_info_clock_advances", 1250, 1320, 0, 0, "none")]:
        phase[0] = name
        for tick in range(start, stop):
            now_ns = tick * 100_000_000
            clock.publish(Clock(clock=Time(nanoseconds=now_ns).to_msg()))
            for _ in range(4):
                executor.spin_once(timeout_sec=0.002)
            if stamp_mode != "none":
                message = Info(loop_closure_id=loop_id, proximity_detection_id=proximity_id)
                message.header.stamp = Time(nanoseconds=90_000_000_000 if stamp_mode == "old" else now_ns).to_msg()
                publisher.publish(message)
            for _ in range(5):
                executor.spin_once(timeout_sec=0.002)
            time.sleep(0.01)
    phases = {name: [row for row in rows if row["phase"] == name] for name in set(row["phase"] for row in rows)}
    result = {"kind": "controlled software-state test, not visual localization evidence", "rows": rows,
              "checks": {
                  "proximity_cannot_initialize": all(not row["visual_localization_accepted"] and not row["proximity_enabled"]
                                                     for row in phases["proximity_only"]),
                  "fresh_visual_tracking": phases["fresh_visual"][-1]["state"] == "TRACKING",
                  "accepted_visual_opens_proximity": mock.get_parameter("RGBD/ProximityBySpace").value == "true",
                  "stale_acquisition_does_not_refresh_match": phases["stale_delivery"][-1]["state"] == "ODOM_ONLY"
                      and phases["stale_delivery"][-1]["match_age_s"] > 10,
                  "info_without_match_becomes_odom_only": phases["info_without_match"][-1]["state"] == "ODOM_ONLY",
                  "no_info_with_clock_becomes_timeout": phases["no_info_clock_advances"][-1]["state"] == "OBSERVATION_TIMEOUT"}}
    output = Path(os.environ["STATE_RUN_OUTPUT"])
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({"kind": result["kind"], "checks": result["checks"]}, indent=2))
    executor.shutdown()
    for node in [state, driver, mock]:
        node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
