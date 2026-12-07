"""Read a field MCAP and the archived static costmap without ROS participants."""
from collections import Counter
from datetime import datetime
import json
from math import asin, atan2, degrees, hypot, pi
from pathlib import Path
import re
from zoneinfo import ZoneInfo

import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import label
from tf2_ros import Buffer
import yaml

SESSION = Path("runs/web_console/866b3f8cb5014656b6bf9fc9b1b84118")
BAG = SESSION / "field_cf45b7f699ed477ebf487ed8d8b1fb98/bag"
MAP = Path("maps/lite3_480s_stride4")
STATIC = Path("runs/stride4_arrivals/final_3_costmap.npz")
OUTPUT = Path("runs/stone_arrival/summary.json")
SHANGHAI = ZoneInfo("Asia/Shanghai")
FIRST_FAILURE = 1794388924.998149008
ABORT = 1794388938.340329413


def wall(seconds):
    return datetime.fromtimestamp(seconds, SHANGHAI).isoformat(timespec="milliseconds")


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def pose(t, p, theta, goal):
    return {
        "time": wall(t),
        "x": p.x, "y": p.y, "z": p.z, "yaw_rad": theta,
        "goal_xy_distance_m": hypot(p.x - goal["x"], p.y - goal["y"]),
        "abs_goal_yaw_difference_rad": abs((theta - goal["yaw"] + pi) % (2 * pi) - pi),
    }


def main():
    meta = yaml.safe_load((MAP / "map_meta.yaml").read_text())
    annotations = yaml.safe_load((MAP / meta["annotations"]).read_text())
    place = next(a for a in annotations["annotations"] if a["name"] == "中部石柱")
    goal = json.loads(STATIC.with_name("final_3.json").read_text())["request"]["goal"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
    selected = [
        "/navigate_to_pose/_action/status", "/navigate_to_pose/_action/feedback",
        "/collision_monitor_state", "/localization/status", "/plan_smoothed",
        "/nav_executive/events", "/agent/tool_trace", "/tf", "/dog/base_state",
        "/cmd_vel_nav", "/cmd_vel_smoothed", "/grid_nav/cmd_vel",
    ]
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    types = {topic: get_message(topics[topic]) for topic in selected}
    tf = Buffer(cache_time=Duration(seconds=600))
    feedback = []
    statuses = []
    collision = []
    events = []
    localization_terminal = Counter()
    plans = []
    last_plan_xy = []
    terminal_track = []
    traces = []
    anchor_terminal = []
    body_terminal = []
    cmd_terminal = {name: [] for name in ("/cmd_vel_nav", "/cmd_vel_smoothed", "/grid_nav/cmd_vel")}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, types[topic])
        t = stamp / 1e9
        if topic == "/tf":
            for trans in msg.transforms:
                if (trans.header.frame_id, trans.child_frame_id) in {("map", "odom"), ("odom", "base_link")}:
                    tf.set_transform(trans, "recorded")
                    if trans.child_frame_id == "odom" and FIRST_FAILURE - 5 <= t <= ABORT + 1:
                        pos = trans.transform.translation
                        source = trans.header.stamp.sec + trans.header.stamp.nanosec / 1e9
                        anchor_terminal.append((source, pos.x, pos.y, pos.z, yaw(trans.transform.rotation)))
        elif topic == "/navigate_to_pose/_action/feedback":
            f = msg.feedback
            p = f.current_pose.pose
            feedback.append({**pose(t, p.position, yaw(p.orientation), goal),
                             "frame": f.current_pose.header.frame_id,
                             "distance_remaining_m": f.distance_remaining,
                             "recoveries": f.number_of_recoveries})
            if FIRST_FAILURE - 20 <= t <= ABORT and len(feedback) % 10 == 0:
                terminal_track.append([p.position.x, p.position.y])
        elif topic == "/navigate_to_pose/_action/status":
            statuses.append({"time": wall(t), "goals": [
                {"goal_id": bytes(s.goal_info.goal_id.uuid).hex(), "status": s.status}
                for s in msg.status_list
            ]})
        elif topic == "/collision_monitor_state":
            collision.append({"time": wall(t), "action_type": msg.action_type, "polygon": msg.polygon_name})
        elif topic == "/localization/status" and FIRST_FAILURE - 5 <= t <= ABORT + 1:
            localization_terminal[msg.state] += 1
        elif topic == "/plan_smoothed" and msg.poses:
            last_plan_xy = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
            final_pose = msg.poses[-1].pose
            plans.append({**pose(t, final_pose.position, yaw(final_pose.orientation), goal), "poses": len(msg.poses)})
        elif topic == "/nav_executive/events":
            events.append({"time": wall(t), "type": msg.type, "source": msg.source,
                           "detail": json.loads(msg.detail_json)})
        elif topic == "/agent/tool_trace":
            trace = json.loads(msg.data)
            traces.append({"time": wall(t), "reply": trace["reply"],
                           "calls": trace["calls"], "event_context": trace.get("event_context")})
        elif topic == "/dog/base_state" and FIRST_FAILURE - 5 <= t <= ABORT + 1:
            body_terminal.append((t, msg.roll_deg, msg.pitch_deg, msg.in_control, msg.fault))
        elif topic in cmd_terminal and FIRST_FAILURE - 5 <= t <= ABORT + 1:
            tw = getattr(msg, "twist", msg)
            cmd_terminal[topic].append((t, hypot(tw.linear.x, tw.linear.y), abs(tw.angular.z)))

    planner_failures = []
    for line in (SESSION / "field.log").read_text().splitlines():
        match = re.search(r"\[(\d+\.\d+)\] \[planner_server\]: GridBased plugin failed to plan from \(([^,]+), ([^)]+)\) to", line)
        if match:
            t, x, y = map(float, match.groups())
            planner_failures.append({"time": wall(t), "x": x, "y": y,
                                     "distance_to_goal_m": hypot(x - goal["x"], y - goal["y"])})
    tf_samples = []
    for t in (FIRST_FAILURE, ABORT):
        trans = tf.lookup_transform("map", "base_link", Time(nanoseconds=round(t * 1e9))).transform
        sample = pose(t, trans.translation, yaw(trans.rotation), goal)
        q = trans.rotation
        sample["map_roll_deg"] = degrees(atan2(2 * (q.w * q.x + q.y * q.z),
                                                1 - 2 * (q.x**2 + q.y**2)))
        sample["map_pitch_deg"] = degrees(asin(2 * (q.w * q.y - q.z * q.x)))
        tf_samples.append(sample)
    anchor = np.unique(np.asarray(anchor_terminal), axis=0)
    anchor_deltas = np.diff(anchor, axis=0)
    body = np.asarray([sample[1:3] for sample in body_terminal])
    command_summaries = {}
    for topic, samples in cmd_terminal.items():
        command_summaries[topic] = [
            {"window": label, "count": len(window),
             "xy_speed_max_mps": max((sample[1] for sample in window), default=0),
             "abs_yaw_rate_max_radps": max((sample[2] for sample in window), default=0)}
            for label, lo, hi in [
                ("five_seconds_before_failure", FIRST_FAILURE - 5, FIRST_FAILURE),
                ("first_failure_to_replan", FIRST_FAILURE, 1794388929.107221659),
                ("replan_until_second_halt", 1794388929.107221659, 1794388930.178016211),
                ("second_halt_to_abort", 1794388930.178016211, ABORT),
            ]
            for window in [[sample for sample in samples if lo <= sample[0] < hi]]
        ]

    static = np.load(STATIC)
    costs = static["data"]
    metadata = json.loads(str(static["metadata_json"]))
    origin = metadata["origin"]["position"]
    resolution = metadata["resolution"]
    components, _ = label(costs < 253)
    static_samples = []
    for name, sample in [("goal", goal), ("first_failure", tf_samples[0]), ("abort", tf_samples[1])]:
        col = int(np.floor((sample["x"] - origin["x"]) / resolution))
        row = int(np.floor((sample["y"] - origin["y"]) / resolution))
        static_samples.append({"name": name, "col": col, "row": row, "cost": int(costs[row, col]),
                               "free_component": int(components[row, col])})

    summary = {
        "bag": str(BAG), "map_version": meta["map_version"], "goal": goal,
        "semantic_vertices": [v[:2] for v in place["vertices"]],
        "last_smoothed_path_xy": last_plan_xy, "terminal_feedback_xy": terminal_track,
        "feedback_count": len(feedback), "first_feedback": feedback[0],
        "closest_feedback_by_goal_xy": min(feedback, key=lambda f: f["goal_xy_distance_m"]),
        "last_feedback": feedback[-1],
        "action_status": statuses,
        "collision_monitor": collision,
        "planner_failures": planner_failures,
        "tf_samples": tf_samples,
        "terminal_localization_status_count": dict(localization_terminal),
        "terminal_map_odom": {
            "unique_samples": len(anchor),
            "max_adjacent_xy_m": float(np.hypot(anchor_deltas[:, 1], anchor_deltas[:, 2]).max()),
            "max_adjacent_abs_z_m": float(np.abs(anchor_deltas[:, 3]).max()),
            "max_adjacent_abs_yaw_rad": float(np.abs((anchor_deltas[:, 4] + pi) % (2 * pi) - pi).max()),
        },
        "terminal_base_state": {
            "samples": len(body),
            "roll_min_max_deg": [float(body[:, 0].min()), float(body[:, 0].max())],
            "pitch_min_max_deg": [float(body[:, 1].min()), float(body[:, 1].max())],
            "fault_counts": dict(Counter(sample[4] for sample in body_terminal)),
        },
        "terminal_velocity_commands": command_summaries,
        "terminal_smoothed_paths": plans[-4:],
        "executive_events": events,
        "tool_trace": traces,
        "static_costmap_source": str(STATIC),
        "static_samples": static_samples,
        "bag_topics": sorted(topics),
    }
    OUTPUT.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()

