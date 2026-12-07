"""Repeat the stone-pillar requests against a localhost-only static planner."""
import json
from math import atan2, cos, hypot, sin
import os
from pathlib import Path
import signal
import subprocess

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient

OUT = Path("runs/stone_arrival")


def pose(node, values):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = values["x"]
    msg.pose.position.y = values["y"]
    theta = values.get("yaw", values.get("yaw_rad", 0.0))
    msg.pose.orientation.z = sin(theta / 2)
    msg.pose.orientation.w = cos(theta / 2)
    return msg


def main():
    assert os.environ["ROS_DOMAIN_ID"] == "94" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
    summary = json.loads((OUT / "summary.json").read_text())
    cases = [*summary["tf_samples"], *summary["planner_failures"]]
    rclpy.init()
    node = rclpy.create_node("stone_static_client")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    lifecycle = node.create_client(ManageLifecycleNodes, "/stone_static_lifecycle/manage_nodes")
    rows = []
    result = {"domain": 94, "localhost_only": True, "goal": summary["goal"], "cases": rows}
    with (OUT / "static_navfn.log").open("w") as log:
        proc = subprocess.Popen(
            ["ros2", "launch", "tests/stone_arrival/static.launch.py"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            assert client.wait_for_server(timeout_sec=20)
            for start in cases:
                req = ComputePathToPose.Goal()
                req.use_start = True
                req.planner_id = "GridBased"
                req.start = pose(node, start)
                req.goal = pose(node, summary["goal"])
                sent = client.send_goal_async(req)
                rclpy.spin_until_future_complete(node, sent, timeout_sec=10)
                handle = sent.result()
                assert handle.accepted
                future = handle.get_result_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=10)
                wrapped = future.result()
                path = wrapped.result.path.poses
                row = {"start": start, "status": wrapped.status,
                       "error_code": wrapped.result.error_code, "pose_count": len(path)}
                if path:
                    endpoint = path[-1].pose
                    row["end"] = [endpoint.position.x, endpoint.position.y,
                                  2 * atan2(endpoint.orientation.z, endpoint.orientation.w)]
                    points = [p.pose.position for p in path]
                    row["path_length_m"] = sum(hypot(b.x - a.x, b.y - a.y)
                                               for a, b in zip(points, points[1:]))
                rows.append(row)
        finally:
            try:
                if lifecycle.wait_for_service(timeout_sec=5):
                    shutdown = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
                    future = lifecycle.call_async(shutdown)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
                    result["lifecycle_shutdown"] = future.done() and future.result().success
            finally:
                proc.send_signal(signal.SIGINT)
                result["launch_exit"] = proc.wait(timeout=15)
                node.destroy_node()
                rclpy.shutdown()
                (OUT / "static_navfn.json").write_text(json.dumps(result, indent=2) + "\n")
    log = (OUT / "static_navfn.log").read_text()
    assert result["lifecycle_shutdown"] and result["launch_exit"] == 0
    assert log.count("process has finished cleanly") == 4
    assert len(rows) == 9 and all(row["status"] == 4 and row["error_code"] == 0 for row in rows)


if __name__ == "__main__":
    main()

