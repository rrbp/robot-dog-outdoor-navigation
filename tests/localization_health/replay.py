"""Exercise the real localization status and goal gate with recorded ROS outputs."""
from collections import Counter
from datetime import datetime
from hashlib import sha256
from inspect import getfile
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

# Apply before initializing rclpy. No live domain, interfaces, or robot-side nodes.
os.environ["ROS_DOMAIN_ID"] = "86"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ.pop("ROS_LOCALHOST_ONLY", None)
os.environ.pop("ROS_STATIC_PEERS", None)

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from dog_nav_interfaces.msg import BaseState, LocalizationStatus, NavEvent
from dog_nav_interfaces.srv import GetNavStatus, StartNavigation
from dog_nav_nodes.nav_executive import NavExecutive
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from outdoor_navigation.localization_health import LocalizationHealth
from outdoor_navigation.localization_state import LocalizationState
from rclpy.action import ActionServer, get_action_server_names_and_types_by_node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from rclpy.utilities import get_rmw_implementation_identifier
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import Info
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import rclpy
import yaml

from mcap_receive import select

ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "runs/outdoor_field/20261111_115442_132140"
OUTPUT = ROOT / "runs/localization_health_replay"
MAP_META = ROOT / "maps/lite3_480s_stride4/map_meta.yaml"
HEALTH_CONFIG = Path(get_package_share_directory("outdoor_navigation")) / "config/localization_health.yaml"
NS = 1_000_000_000
RATE = 12.0
TICK_NS = 50_000_000
TARGET = "曹东楼入口"
ACTION = "/localization_replay_sink/navigate_to_pose"
TOPICS = {
    "/lio/odom": Odometry,
    "/dog/base_state": BaseState,
    "/rtabmap/info": Info,
    "/rtabmap/localization_pose": PoseWithCovarianceStamped,
    "/tf": TFMessage,
    "/tf_static": TFMessage,
    "/map": OccupancyGrid,
}
EXECUTIVES = {
    "production": "/nav_executive",
    "localization_only": "/localization_only/nav_executive",
}
# Shanghai times on 2026-11-11. The latter executive bypasses only independent
# drive readiness, while the health evaluator always uses recorded base data.
PROBES = [
    ("pre_match", "12:02:41.500", "NO_MATCH", ("LOCALIZATION_NOT_OK", "LOCALIZATION_NOT_OK")),
    ("moving_no_match", "12:02:44.100", "OK", ("", "")),
    ("stationary_no_match", "12:03:05.500", "OK", ("BASE_NOT_READY", "")),
    ("early_drift", "12:03:12.500", "DEGRADED", ("LOCALIZATION_NOT_OK", "LOCALIZATION_NOT_OK")),
    ("late_drift", "12:03:24.500", "DEGRADED", ("LOCALIZATION_NOT_OK", "LOCALIZATION_NOT_OK")),
]


def shanghai_ns(clock):
    return round(datetime.fromisoformat(f"2026-11-11T{clock}+08:00").timestamp() * NS)


def wait_for(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= end:
            raise TimeoutError(f"Timeout after {timeout}s")
        time.sleep(0.002)


def start_probe(node, clients, report, name, stamp, expected, expected_reasons, goals):
    # Let the readers drain while simulated time remains at the probe timestamp.
    time.sleep(0.08)
    assert node.get_clock().now().nanoseconds == stamp
    sample = report["latest"]
    probe = {
        "name": name, "clock_ns": stamp, "expected_status": expected,
        "status": sample.get("status"), "status_stamp_ns": sample.get("status_stamp_ns"),
        "native_pose_count": sample["native_pose_count"],
        "native_info": sample.get("native_info"), "base": sample.get("base"),
        "health_diagnostic": sample.get("health_diagnostic"),
        "requests": {},
    }
    report["probes"].append(probe)
    for (label, (start, task_status)), reason in zip(clients.items(), expected_reasons):
        before = len(goals)
        request = start.call_async(StartNavigation.Request(place_id=TARGET))
        wait_for(request.done)
        response = request.result()
        probe["requests"][label] = {
            "accepted": response.accepted, "reason": response.reject_reason,
            "task_id": response.task_id, "sink_goals_added": len(goals) - before,
            "expected_reason": reason,
        }
        if response.accepted:
            query = task_status.call_async(GetNavStatus.Request(task_id=response.task_id))
            wait_for(query.done)
            reply = query.result()
            deadline = time.monotonic() + 5.0
            while reply.status.state != "SUCCEEDED" and time.monotonic() < deadline:
                time.sleep(0.01)
                query = task_status.call_async(GetNavStatus.Request(task_id=response.task_id))
                wait_for(query.done)
                reply = query.result()
            probe["requests"][label]["task_state"] = reply.status.state


def main():
    rows, counts = select(RUN / "bag", TOPICS)
    assert counts == {
        "/lio/odom": 5175, "/dog/base_state": 5536, "/rtabmap/info": 505,
        "/rtabmap/localization_pose": 14, "/tf": 16036, "/tf_static": 2, "/map": 1,
    }, counts
    OUTPUT.mkdir(parents=True, exist_ok=True)
    implementation = {}
    for component in (LocalizationHealth, LocalizationState, NavExecutive):
        path = Path(getfile(component)).resolve()
        implementation[component.__name__] = {
            "path": str(path), "sha256": sha256(path.read_bytes()).hexdigest(),
        }
    config = HEALTH_CONFIG.read_bytes()
    map_version = yaml.safe_load(MAP_META.read_text())["map_version"]
    expected_parameters = yaml.safe_load(config)["localization_state"]["ros__parameters"]
    report = {
        "map_version": map_version,
        "health_config": {"path": str(HEALTH_CONFIG), "sha256": sha256(config).hexdigest()},
        "implementation": implementation,
        "scope": "Recorded estimator-output replay using recorder receive times and original serialized messages",
        "input": str(RUN / "bag"), "map_meta": str(MAP_META),
        "rate": RATE, "domain": 86, "discovery_range": "LOCALHOST",
        "input_counts": counts, "status_transitions": [], "native_pose_rx_ns": [],
        "executive_events": [], "probes": [], "goals": [],
        "latest": {"native_pose_count": 0},
    }
    output = OUTPUT / "summary.json"
    args = [
        "--ros-args", "-p", "use_sim_time:=true",
        "-p", f"nav_executive:map_meta:={MAP_META}",
        "-p", "nav_executive:navigation_mode:=grid",
        "-r", f"navigate_to_pose:={ACTION}",
    ]
    rclpy.init(args=args + [
        "-p", "nav_executive:base_state_topic:=/dog/base_state",
        "-p", "localization_state:mode:=localization",
        "-p", "localization_state:navigation_outputs:=true",
        "-p", f"localization_state:map_version:={map_version}",
        "--params-file", str(HEALTH_CONFIG),
    ])
    observer = rclpy.create_node("localization_replay_observer")
    player = rclpy.create_node("recorded_output_player")
    sink = rclpy.create_node("localization_replay_sink")
    executor = MultiThreadedExecutor(num_threads=6)
    child = None
    spin = None
    action = None
    nodes = [observer, player, sink]
    try:
        report["rmw"] = get_rmw_implementation_identifier()
        wait_for(lambda: set(observer.get_node_names()) >= {node.get_name() for node in nodes})
        time.sleep(0.5)
        assert set(observer.get_node_names()) == {node.get_name() for node in nodes}, observer.get_node_names()
        assert observer.get_publishers_info_by_topic("/clock") == []
        state = LocalizationState()
        executive = NavExecutive()
        nodes.extend([state, executive])
        report["health_parameters"] = {
            name: state.get_parameter(name).value for name in expected_parameters
        }
        assert report["health_parameters"] == expected_parameters
        assert state.map_version == executive.pkg.map_version == map_version

        def succeed(handle):
            pose = handle.request.pose
            report["goals"].append({
                "stamp_ns": pose.header.stamp.sec * NS + pose.header.stamp.nanosec,
                "frame": pose.header.frame_id,
                "x": pose.pose.position.x, "y": pose.pose.position.y,
            })
            handle.succeed()
            return NavigateToPose.Result()

        action = ActionServer(sink, NavigateToPose, ACTION, succeed, callback_group=ReentrantCallbackGroup())
        clock = player.create_publisher(Clock, "/clock", 10)
        publishers = {
            topic: player.create_publisher(
                typ, topic,
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                if topic in {"/tf_static", "/map"} else 30,
            )
            for topic, typ in TOPICS.items()
        }
        received = Counter()

        def observe_input(topic, data):
            received[topic] += 1
            if topic == "/dog/base_state":
                msg = deserialize_message(data, BaseState)
                report["latest"]["base"] = {
                    "armed": msg.armed, "ready": msg.ready, "connected": msg.connected,
                    "vx": msg.vx, "vy": msg.vy,
                }
            elif topic == "/rtabmap/localization_pose":
                report["latest"]["native_pose_count"] += 1

        for topic, typ in TOPICS.items():
            observer.create_subscription(typ, topic, lambda data, t=topic: observe_input(t, data), 50, raw=True)

        def status(message):
            latest = report["latest"]
            stamp = message.stamp.sec * NS + message.stamp.nanosec
            if latest.get("status") != message.state:
                report["status_transitions"].append({
                    "clock_ns": observer.get_clock().now().nanoseconds,
                    "stamp_ns": stamp, "status": message.state,
                })
            latest["status"] = message.state
            latest["status_stamp_ns"] = stamp

        def diagnostic(message):
            data = json.loads(message.data)
            if data.get("event") == "native_info":
                report["latest"]["native_info"] = {
                    key: data.get(key) for key in (
                        "state", "source_stamp_ns", "native_match_accepted",
                        "accepted_loop_id", "proximity_detection_id", "navigation_state", "navigation_reason",
                    )
                }
            if data.get("event") in {"health", "localization_health", "navigation_health"}:
                report["latest"]["health_diagnostic"] = data

        observer.create_subscription(LocalizationStatus, "/localization/status", status, 30)
        observer.create_subscription(String, "/localization/state", diagnostic, 30)
        clients = {}
        for label, path in EXECUTIVES.items():
            observer.create_subscription(
                NavEvent, path + "/events",
                lambda m, origin=label: report["executive_events"].append({
                    "executive": origin, "stamp_ns": m.t.sec * NS + m.t.nanosec,
                    "type": m.type, "details": json.loads(m.detail_json),
                }), 30,
            )
            clients[label] = (
                observer.create_client(StartNavigation, path + "/start_navigation"),
                observer.create_client(GetNavStatus, path + "/get_nav_status"),
            )

        # NavExecutive's production constructor owns its node name. Use a separate
        # ROS process for the alternate namespace and its independent base setting.
        with (OUTPUT / "localization_only_executive.log").open("w") as child_log:
            child = subprocess.Popen([
                sys.executable, "-c", "from dog_nav_nodes.nav_executive import main; main()",
                *[arg.removeprefix("nav_executive:") for arg in args], "-r", "__ns:=/localization_only",
            ], stdout=child_log, stderr=subprocess.STDOUT)
        for node in nodes:
            executor.add_node(node)
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        assert all(client.wait_for_service(timeout_sec=10) for pair in clients.values() for client in pair)
        wait_for(lambda: clock.get_subscription_count() >= len(nodes) + 1)
        wait_for(lambda: all(pub.get_subscription_count() for pub in publishers.values()))

        def graph():
            names = sorted(observer.get_node_names_and_namespaces())
            action_nodes = [
                [name, namespace] for name, namespace in names
                if any(topic == ACTION for topic, _ in get_action_server_names_and_types_by_node(
                    observer, name, namespace))
            ]
            commands = {
                name: len(observer.get_publishers_info_by_topic(name))
                for name, _ in observer.get_topic_names_and_types() if "cmd_vel" in name
            }
            statuses = [p.node_name for p in observer.get_publishers_info_by_topic("/localization/status")]
            return {"nodes": names, "action_sink_nodes": action_nodes,
                    "cmd_vel_publishers": commands, "localization_status_publishers": statuses}

        report["graph_before"] = graph()
        expected_nodes = {(node.get_name(), node.get_namespace()) for node in nodes}
        expected_nodes.add(("nav_executive", "/localization_only"))
        assert set(map(tuple, report["graph_before"]["nodes"])) == expected_nodes
        assert report["graph_before"]["action_sink_nodes"] == [["localization_replay_sink", "/"]]
        assert not any(report["graph_before"]["cmd_vel_publishers"].values())
        assert not any("base_bridge" in name for name, _ in report["graph_before"]["nodes"])

        schedule = [(shanghai_ns(when), name, status, reasons) for name, when, status, reasons in PROBES]
        first = rows[0][0] - NS
        next_tick = first
        row = probe_index = 0
        previous = first
        wall_target = time.monotonic()
        while row < len(rows) or probe_index < len(schedule):
            next_message = rows[row][0] if row < len(rows) else sys.maxsize
            next_probe = schedule[probe_index][0] if probe_index < len(schedule) else sys.maxsize
            stamp = min(next_message, next_tick, next_probe)
            wall_target += (stamp - previous) / (NS * RATE)
            time.sleep(max(0.0, wall_target - time.monotonic()))
            sec, ns = divmod(stamp, NS)
            clock.publish(Clock(clock=Time(sec=sec, nanosec=ns)))
            if next_message == stamp:
                # Preserve recorder receive order and original serialized data.
                while row < len(rows) and rows[row][0] == stamp:
                    _, topic, data = rows[row]
                    publishers[topic].publish(data)
                    if topic == "/rtabmap/localization_pose":
                        report["native_pose_rx_ns"].append(stamp)
                    row += 1
            if next_tick == stamp:
                next_tick += TICK_NS
            if next_probe == stamp:
                _, name, status_name, reasons = schedule[probe_index]
                start_probe(observer, clients, report, name, stamp, status_name, reasons, report["goals"])
                wall_target = time.monotonic()
                probe_index += 1
            previous = stamp
        wait_for(lambda: received == counts)
        report["input_observed"] = received
        report["graph_after"] = graph()
        report["checks"] = {
            "all_selected_input_messages_received": received == counts,
            "input_status_not_replayed": report["graph_after"]["localization_status_publishers"]
            == ["localization_state"],
            "sole_action_sink": report["graph_after"]["action_sink_nodes"] == [["localization_replay_sink", "/"]],
            "no_command_publisher": not any(report["graph_after"]["cmd_vel_publishers"].values()),
            "no_bridge": not any("base_bridge" in name for name, _ in report["graph_after"]["nodes"]),
            "isolated_graph": set(map(tuple, report["graph_after"]["nodes"])) == expected_nodes,
            "state_at_all_probes": all(p["status"] == p["expected_status"] for p in report["probes"]),
            "no_match_observed_during_both_gaps": all(
                p["native_info"]["native_match_accepted"] is False
                for p in report["probes"] if p["name"] in {"moving_no_match", "stationary_no_match"}
            ),
            "no_ok_before_native_pose": all(
                event["clock_ns"] >= report["native_pose_rx_ns"][0]
                for event in report["status_transitions"] if event["status"] == "OK"
            ),
            "service_gate_and_sink_counts": all(
                item["reason"] == item["expected_reason"]
                and item["accepted"] == (item["expected_reason"] == "")
                and item["sink_goals_added"] == int(item["accepted"])
                and (not item["accepted"] or item["task_state"] == "SUCCEEDED")
                for p in report["probes"] for item in p["requests"].values()
            ),
        }
        assert all(report["checks"].values()), report["checks"]
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        executor.shutdown(timeout_sec=5)
        if spin:
            spin.join(timeout=5)
        if child:
            if child.poll() is None:
                child.send_signal(2)
            report["localization_only_exit_code"] = child.wait(timeout=10)
        if action:
            action.destroy()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()
        report["passed"] = (
            "error" not in report and bool(report.get("checks"))
            and all(report["checks"].values()) and report["localization_only_exit_code"] == 0
        )
        output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    assert report["passed"], report.get("localization_only_exit_code")


if __name__ == "__main__":
    main()




