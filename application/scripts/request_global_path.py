#!/usr/bin/env python3
"""Request a native static path from explicitly supplied map-frame endpoint poses."""
import json
import math
from pathlib import Path
import yaml

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict


ROOT = Path(__file__).parents[2]
REQUEST = ROOT / "runs/planning/request.json"
OUTPUT = ROOT / "runs/planning/path.json"
MAP_META = ROOT / "maps/lite3_480s_b/map_meta.yaml"


if __name__ == "__main__":
    request = json.loads(REQUEST.read_text(encoding="utf-8"))
    meta = yaml.safe_load(MAP_META.read_text(encoding="utf-8"))
    rclpy.init()
    node = Node("global_path_client")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    client.wait_for_server()
    goal = ComputePathToPose.Goal()
    goal.planner_id = "GridBased"
    goal.use_start = True
    # Both position and yaw come from the operator, never a name or polygon centroid.
    for name in ("start", "goal"):
        pose = PoseStamped()
        pose.header.frame_id = request["frame_id"]
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = float(request[name]["x"])
        pose.pose.position.y = float(request[name]["y"])
        pose.pose.orientation.z = math.sin(float(request[name]["yaw"]) / 2)
        pose.pose.orientation.w = math.cos(float(request[name]["yaw"]) / 2)
        setattr(goal, name, pose)
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    output = {"request": request, "map_version": meta["map_version"],
              "map_meta": str(MAP_META), "frame_id": meta["frame_id"], "planner_id": goal.planner_id,
              "use_start": True, "accepted": handle.accepted, "status": None,
              "error_code": None, "planning_time": None, "path": None}
    if handle.accepted:
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, future)
        wrapped = future.result()
        output.update(status=wrapped.status, error_code=wrapped.result.error_code,
                      planning_time=message_to_ordereddict(wrapped.result.planning_time),
                      path=message_to_ordereddict(wrapped.result.path))
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(OUTPUT)
    node.destroy_node()
    rclpy.shutdown()
