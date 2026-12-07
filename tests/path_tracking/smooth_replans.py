"""Replay field NavFn paths through both native smoothers on a synthetic free costmap."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import SmoothPath
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
import rosbag2_py
import yaml


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "runs/path_tracking/field_heading"
BAG = ROOT / ("runs/web_console/866b3f8cb5014656b6bf9fc9b1b84118/"
              "field_cf45b7f699ed477ebf487ed8d8b1fb98/bag")


def tangent_errors(path):
    errors = []
    for a, b in zip(path.poses, path.poses[1:]):
        dx = b.pose.position.x - a.pose.position.x
        dy = b.pose.position.y - a.pose.position.y
        if abs(dx) < 1e-4 and abs(dy) < 1e-4:
            continue
        yaw = 2. * math.atan2(a.pose.orientation.z, a.pose.orientation.w)
        errors.append(abs(math.degrees(math.remainder(math.atan2(dy, dx) - yaw, math.tau))))
    return errors


def result(future):
    deadline = time.monotonic() + 10
    while not future.done() and time.monotonic() < deadline:
        time.sleep(.01)
    assert future.done()
    return future.result()


def main():
    assert os.environ["ROS_DOMAIN_ID"] == "95"
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/plan", "/plan_smoothed"]))
    plans = []
    recorded_flipped = 0
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        path = deserialize_message(raw, RosPath)
        if topic == "/plan":
            plans.append(path)
        else:
            recorded_flipped += any(error > 90. for error in tangent_errors(path))

    rclpy.init()
    node = rclpy.create_node("field_path_replay")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid = node.create_publisher(Costmap, "/global_costmap/costmap_raw", qos)
    free = Costmap()
    free.header.frame_id = "map"
    free.metadata.resolution = .3
    free.metadata.size_x = free.metadata.size_y = 350
    free.metadata.origin.position.x, free.metadata.origin.position.y = -70., -55.
    free.metadata.origin.orientation.w = 1.
    free.data = bytes(350 * 350)
    node.create_timer(.2, lambda: grid.publish(free))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    config = OUT / "smoother_replay.yaml"
    config.write_text(yaml.safe_dump({"smoother_server": {"ros__parameters": {
        "smoother_plugins": ["reference", "field"],
        "reference": {"plugin": "nav2_smoother::SimpleSmoother"},
        "field": {"plugin": "outdoor_navigation::ForwardTangentSmoother"},
    }}}))
    with (OUT / "smoother_replay.log").open("w") as log:
        stack = subprocess.Popen(["/opt/ros/jazzy/lib/nav2_smoother/smoother_server",
                                  "--ros-args", "--params-file", str(config)],
                                 stdout=log, stderr=subprocess.STDOUT)
        try:
            lifecycle = node.create_client(ChangeState, "/smoother_server/change_state")
            assert lifecycle.wait_for_service(timeout_sec=10)
            for transition in (1, 3):
                request = ChangeState.Request()
                request.transition.id = transition
                assert result(lifecycle.call_async(request)).success
            client = ActionClient(node, SmoothPath, "/smooth_path")
            assert client.wait_for_server(timeout_sec=10)
            time.sleep(.5)
            report = {"recorded_smoothed_paths_with_flipped_yaw": recorded_flipped,
                      "raw_replans": len(plans), "replayed_reference_flipped": 0,
                      "replayed_field_max_tangent_error_deg": 0.}

            # Trailing repeated points retain the last tangent until the goal.
            repeated = RosPath(header=plans[0].header, poses=deepcopy(plans[0].poses[:2]))
            repeated.poses.append(deepcopy(repeated.poses[-1]))
            repeated.poses[-1].pose.orientation = plans[0].poses[-1].pose.orientation
            all_equal = deepcopy(repeated)
            all_equal.poses[0].pose.position = all_equal.poses[-1].pose.position
            single = RosPath(header=repeated.header, poses=[repeated.poses[-1]])
            for path in [*plans, repeated, all_equal, single]:
                outputs = []
                for smoother_id in ("reference", "field"):
                    goal = SmoothPath.Goal(path=path, smoother_id=smoother_id)
                    goal.max_smoothing_duration.sec = 2
                    handle = result(client.send_goal_async(goal))
                    assert handle.accepted
                    outcome = result(handle.get_result_async())
                    assert outcome.status == 4
                    outputs.append(outcome.result.path)
                reference, field = outputs
                assert field.poses[-1].pose.orientation == path.poses[-1].pose.orientation
                assert [p.pose.position for p in field.poses] == [p.pose.position for p in reference.poses]
                report["replayed_reference_flipped"] += any(x > 90. for x in tangent_errors(reference))
                report["replayed_field_max_tangent_error_deg"] = max(
                    report["replayed_field_max_tangent_error_deg"], max(tangent_errors(field), default=0.))
                if path is repeated:
                    assert field.poses[0].pose.orientation == field.poses[1].pose.orientation
                if path is all_equal:
                    assert all(p.pose.orientation == field.poses[-1].pose.orientation for p in field.poses)
            empty = SmoothPath.Goal(path=RosPath(header=single.header), smoother_id="field")
            empty.max_smoothing_duration.sec = 2
            handle = result(client.send_goal_async(empty))
            assert handle.accepted
            outcome = result(handle.get_result_async())
            assert outcome.status == 6
            report["edge_cases_passed"] = ["trailing_duplicate", "all_equal", "single_pose", "empty_rejected"]
            assert report["replayed_reference_flipped"] > 0
            assert report["replayed_field_max_tangent_error_deg"] < .001
            print(json.dumps(report, indent=2), flush=True)
            (OUT / "recorded_replans.json").write_text(json.dumps(report, indent=2))
        finally:
            stack.send_signal(signal.SIGINT)
            stack.wait(timeout=10)
            executor.shutdown()
            worker.join(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
