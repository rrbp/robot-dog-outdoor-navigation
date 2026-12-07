"""Check native field MPPI high-speed cornering and obstacle stopping with synthetic body motion."""
from fcntl import flock, LOCK_EX, LOCK_NB
import json
import math
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
import threading
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from field_agent import FieldAgent
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import FollowPath, SmoothPath
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import Odometry, Path as RosPath
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster
import yaml

from outdoor_navigation.field_profile import write_field_profile


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "runs/high_speed_heading"
CANDIDATE_VX_STD = .30
assert os.environ["ROS_DOMAIN_ID"] == "90"
assert os.environ["ROS_LOCALHOST_ONLY"] == "1"


def await_result(future, timeout):
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        time.sleep(.04)
    if not future.done():
        raise TimeoutError("Nav2 service/action timeout")
    return future.result()


def point_distance(x, y, points):
    distances = []
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        fraction = min(1., max(0., ((x - ax)*dx + (y - ay)*dy)/(dx*dx + dy*dy)))
        distances.append(math.hypot(x - ax - dx*fraction, y - ay - dy*fraction))
    return min(distances)


def run_case(speed, obstacle, map_meta):
    case = OUT / f"vx_{speed:g}_{'obstacle' if obstacle else 'clear'}_vx_std_{CANDIDATE_VX_STD:g}"
    case.mkdir(exist_ok=True)
    launch_params, _, _ = write_field_profile(case)
    config = Path(launch_params["robot_params_file"])
    profile = yaml.safe_load(config.read_text())
    mppi = profile["controller_server"]["ros__parameters"]["FollowPath"]
    assert mppi["PathAlignCritic"] == {"offset_from_furthest": 5, "use_path_orientations": True}
    assert profile["smoother_server"]["ros__parameters"]["route_smoother"]["plugin"].endswith(
        "ForwardTangentSmoother")
    costmap = profile["local_costmap"]["local_costmap"]["ros__parameters"]
    assert costmap["width"] == costmap["height"] == 12
    vx_std = mppi["vx_std"]
    assert (mppi["vx_max"], mppi["vy_max"], mppi["wz_max"], vx_std) == (1., .5, .4, CANDIDATE_VX_STD)
    assert mppi["motion_model"] == "Omni"
    bringup = Path(get_package_share_directory("dog_nav_bringup"))
    defaults = yaml.safe_load((bringup / "config/nav2_params.yaml").read_text())
    native = defaults["controller_server"]["ros__parameters"]["FollowPath"]
    expected_critics = ["DynamicOmniConstraintCritic" if name == "ConstraintCritic" else name
                        for name in native["critics"]]
    assert mppi["critics"] == expected_critics
    assert mppi["DynamicOmniConstraintCritic"] == native["ConstraintCritic"]

    context = Context()
    context.init()
    node = rclpy.create_node("path_tracking_fixture", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    broadcaster = TransformBroadcaster(node)
    field_agent = FieldAgent(SimpleNamespace(node=node))
    field_agent.set_session("synthetic-high-speed-heading", "map")
    simulated_bridge_caps = []

    def set_simulated_bridge_cap(request, response):
        simulated_bridge_caps.extend(p.value.double_value for p in request.parameters if p.name == "max_vx")
        response.result.successful = True
        return response

    node.create_service(SetParametersAtomically, "/lite3_base_bridge/set_parameters_atomically",
                        set_simulated_bridge_cap)
    odom = node.create_publisher(Odometry, "/odom", 10)
    cloud = node.create_publisher(PointCloud2, "/navigation/obstacles", 10)
    position = [0., 0., 0.]
    velocity = [0., 0., 0.]
    samples = []
    obstacle_points = []
    transitions = []
    event = {}
    command_stages = {"controller": [], "smoother": [], "collision_monitor": []}
    last = time.monotonic()
    moving = False

    def command(msg, stage):
        values = [msg.linear.x, msg.linear.y, msg.angular.z]
        if stage == "collision_monitor":
            velocity[:] = values
        if moving:
            command_stages[stage].append([time.monotonic(), *position, *values])

    def update():
        nonlocal last
        now = time.monotonic()
        dt, last = min(now - last, .10), now
        if moving:
            vx, vy, wz = velocity
            yaw = position[2]
            position[0] += (vx*math.cos(yaw) - vy*math.sin(yaw))*dt
            position[1] += (vx*math.sin(yaw) + vy*math.cos(yaw))*dt
            position[2] += wz*dt
            samples.append([now, *position, *velocity])
        stamp = node.get_clock().now().to_msg()
        transform = TransformStamped(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
        transform.transform.translation.x, transform.transform.translation.y = position[:2]
        transform.transform.rotation.z = math.sin(position[2] / 2)
        transform.transform.rotation.w = math.cos(position[2] / 2)
        map_transform = TransformStamped(header=Header(stamp=stamp, frame_id="map"), child_frame_id="odom")
        map_transform.transform.rotation.w = 1.
        broadcaster.sendTransform([map_transform, transform])
        msg = Odometry(header=transform.header, child_frame_id=transform.child_frame_id)
        msg.pose.pose.position.x, msg.pose.pose.position.y = position[:2]
        msg.pose.pose.orientation = transform.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = velocity
        odom.publish(msg)

    def publish_cloud():
        if obstacle and moving and not event and position[0] > 7.0:
            x, y, yaw = position
            event.update(inserted=time.monotonic(), inserted_pose=position.copy(),
                         inserted_velocity=velocity.copy())
            for i in range(5):
                for j in range(5):
                    dx, dy = .55 + .012 * i, -.10 + .05 * j
                    obstacle_points.append((x + math.cos(yaw)*dx - math.sin(yaw)*dy,
                                            y + math.sin(yaw)*dx + math.cos(yaw)*dy, .35))
        if obstacle_points and event.get("stopped_at") and time.monotonic() - event["stopped_at"] > 2.0:
            obstacle_points.clear()
            event["removed_at"] = time.monotonic()
            # Represent the obstacle removal in the persistent marking layer too.
            clear_local.call_async(ClearEntireCostmap.Request())
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id="odom")
        cloud.publish(create_cloud_xyz32(header, obstacle_points))

    def collision_state(msg):
        if moving:
            transitions.append([time.monotonic(), msg.action_type, msg.polygon_name])
        if obstacle_points and msg.action_type == 1 and "stopped_at" not in event:
            event.update(stopped_at=time.monotonic(), stopped_pose=position.copy(),
                         stopping_polygon=msg.polygon_name)

    node.create_subscription(Twist, "/cmd_vel_nav", lambda msg: command(msg, "controller"), 10)
    node.create_subscription(Twist, "/cmd_vel_smoothed", lambda msg: command(msg, "smoother"), 10)
    node.create_subscription(Twist, "/grid_nav/cmd_vel", lambda msg: command(msg, "collision_monitor"), 10)
    node.create_subscription(CollisionMonitorState, "/collision_monitor_state", collision_state, 10)
    clear_local = node.create_client(ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap")
    node.create_timer(.025, update)
    node.create_timer(.05, publish_cloud)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    command_line = ["ros2", "launch", "dog_nav_bringup", "grid_nav.launch.py",
                    f"map_meta:={map_meta}", f"robot_params_file:={config}"]
    log = (case / "stack.log").open("w")
    process = subprocess.Popen(command_line, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    record = {"candidate_vx_m_s": speed, "obstacle": obstacle, "vx_std": vx_std,
              "startup_vx_m_s": mppi["vx_max"], "local_costmap_m": 12,
              "constraint_critic": "DynamicOmniConstraintCritic"}
    reference = []
    try:
        lifecycle = node.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        smoother = ActionClient(node, SmoothPath, "/smooth_path")
        controller = ActionClient(node, FollowPath, "/follow_path")
        assert lifecycle.wait_for_service(timeout_sec=40)
        assert smoother.wait_for_server(timeout_sec=30)
        assert controller.wait_for_server(timeout_sec=30)
        assert clear_local.wait_for_service(timeout_sec=10)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and "collision_monitor" not in [
                p.node_name for p in node.get_publishers_info_by_topic("/grid_nav/cmd_vel")]:
            time.sleep(.1)
        time.sleep(4)
        assert "lite3_base_bridge" not in node.get_node_names()
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and "controller_server" in field_agent.inactive:
            time.sleep(.1)
        assert "controller_server" not in field_agent.inactive
        if speed > 1.:
            field_agent._control_mode(String(data=json.dumps({
                "phase": "fast", "firmware": "2.0.158", "max_forward_m_s": speed,
            })))
            assert field_agent.set_speed(speed)["success"]
            assert simulated_bridge_caps == [speed]
        speed_reply = await_result(field_agent.speed_get.call_async(GetParameters.Request(
            names=["FollowPath.vx_max", "FollowPath.vy_max", "FollowPath.wz_max", "FollowPath.prune_distance",
                   "FollowPath.vx_std"])), 10)
        effective_vx, effective_vy, effective_wz, prune, effective_std = [
            p.double_value for p in speed_reply.values]
        assert (effective_vx, effective_vy, effective_wz, effective_std) == (speed, .5, .4, vx_std)
        assert math.isclose(prune, 2.8 * math.hypot(speed, .5))
        record["prune_distance_m"] = prune
        record["simulated_bridge_caps_m_s"] = simulated_bridge_caps

        # NavFn's observed spacing on the actual 0.30 m grid is 0.15 m.
        corner_x = 15.
        xy = [(i*.15, 0.) for i in range(101)] + [(corner_x, i*.15) for i in range(1, 49)]
        path = RosPath(header=Header(frame_id="map", stamp=node.get_clock().now().to_msg()))
        for x, y in xy:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.
            path.poses.append(pose)
        smoothing = SmoothPath.Goal(path=path, smoother_id="route_smoother")
        smoothing.max_smoothing_duration.sec = 2
        smooth_handle = await_result(smoother.send_goal_async(smoothing), 10)
        assert smooth_handle.accepted
        smoothed = await_result(smooth_handle.get_result_async(), 10)
        assert smoothed.status == 4, smoothed
        reference = [(p.pose.position.x, p.pose.position.y) for p in smoothed.result.path.poses]
        assert len(reference) == len(xy)
        oriented_poses = smoothed.result.path.poses
        assert oriented_poses[-1].pose.orientation == path.poses[-1].pose.orientation
        errors = []
        for index, (a, b) in enumerate(zip(reference, reference[1:])):
            if math.dist(a, b) < 1e-4:
                continue
            tangent = math.atan2(b[1] - a[1], b[0] - a[0])
            q = oriented_poses[index].pose.orientation
            yaw = 2. * math.atan2(q.z, q.w)
            errors.append(abs(math.degrees(math.remainder(tangent - yaw, math.tau))))
        record["max_smoother_tangent_error_deg"] = max(errors)
        record["raw_pose_count"] = len(xy)
        record["smoothed_pose_count"] = len(reference)
        record["smoothing_max_displacement_m"] = max(math.dist(a, b) for a, b in zip(xy, reference))
        assert [p.node_name for p in node.get_publishers_info_by_topic("/plan_smoothed")] == ["smoother_server"]
        goal = FollowPath.Goal(path=smoothed.result.path, controller_id="FollowPath",
                               goal_checker_id="general_goal_checker", progress_checker_id="progress_checker")
        handle = await_result(controller.send_goal_async(goal), 10)
        assert handle.accepted
        moving = True
        try:
            outcome = await_result(handle.get_result_async(), 65)
            record["status"] = outcome.status
            record["error"] = outcome.result.error_msg
            record["error_code"] = outcome.result.error_code
            if outcome.status == 4:
                arrived = time.monotonic()
                time.sleep(1.1)
                record["arrival_stop"] = {}
                for name, rows in command_stages.items():
                    recent = [row[4:] for row in rows if row[0] >= arrived + .25]
                    terminal = rows[-1][4:]
                    record["arrival_stop"][name] = {
                        "terminal_twist": terminal,
                        "hold_sample_count": len(recent),
                        "hold_max_abs_component": max(abs(component) for twist in [terminal, *recent]
                                                      for component in twist),
                    }
        except TimeoutError:
            await_result(handle.cancel_goal_async(), 10)
            record["status"] = "timeout"
        moving = False
        if samples:
            begin = samples[0][0]
            cruise = [s for s in samples if 3.0 < s[1] < 6.5]
            approach = [s for s in samples if 1.0 < corner_x - s[1] < 2.0 and s[2] < .4]
            corner = [s for s in samples if corner_x - 1 < s[1] and s[2] < 1.5]
            exit_leg = [s for s in samples if 1.5 < s[2] < 4.0]
            post_stop = [s for s in samples if event.get("stopped_at", math.inf) + .10 < s[0]
                         < event.get("removed_at", -math.inf)]
            resumed = [s for s in samples if s[0] > event.get("removed_at", math.inf) and s[4] > .1]
            record.update(
                elapsed_s=samples[-1][0] - begin, endpoint=position,
                cruise_vx_median_m_s=median(s[4] for s in cruise),
                cruise_vx_peak_m_s=max(s[4] for s in cruise),
                cruise_abs_vy_mean_m_s=sum(abs(s[5]) for s in cruise) / len(cruise),
                cruise_abs_yaw_median_deg=math.degrees(median(abs(s[3]) for s in cruise)),
                approach_abs_yaw_max_deg=math.degrees(max(abs(s[3]) for s in approach)),
                approach_vx_median_m_s=median(s[4] for s in approach),
                corner_xtrack_max_m=max(point_distance(s[1], s[2], reference) for s in corner),
                corner_overshoot_m=max(0., max(s[1] - corner_x for s in corner)),
                exit_yaw_error_median_deg=math.degrees(median(abs(s[3] - math.pi / 2) for s in exit_leg)),
                peak_vx_by_stage={name: max(row[4] for row in rows) for name, rows in command_stages.items()},
                peak_abs_vy=max(abs(s[5]) for s in samples),
                obstacle_event=event,
                collision_transitions=transitions,
            )
            if post_stop and resumed:
                zero = next(s for s in samples if event["inserted"] <= s[0] < event["removed_at"]
                            and s[4:] == [0., 0., 0.])
                record["insert_to_zero_command_s"] = zero[0] - event["inserted"]
                record["insert_to_zero_ideal_travel_m"] = math.dist(zero[1:3], event["inserted_pose"][:2])
                record["stopped_body_speed_peak_m_s"] = max(math.hypot(s[4], s[5]) for s in post_stop)
                record["post_clear_resume_s"] = resumed[0][0] - event["removed_at"]
                record["insert_to_stop_event_s"] = event["stopped_at"] - event["inserted"]
                record["insert_to_stop_travel_m"] = math.dist(event["stopped_pose"][:2], event["inserted_pose"][:2])
    except Exception as error:
        record["exception"] = repr(error)
    finally:
        moving = False
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        log.close()
        executor.shutdown()
        worker.join(timeout=5)
        node.destroy_node()
        context.shutdown()
        record["stack_exit"] = process.returncode
        (case / "trace.json").write_text(json.dumps({"samples":samples, "smoothed_path":reference,
                                                    "command_stages":command_stages}))
        (case / "result.json").write_text(json.dumps(record, indent=2))
    return record


def write_test_map(output):
    output.mkdir(parents=True, exist_ok=True)
    (output / "grid.pgm").write_bytes(b"P5\n100 100\n255\n" + bytes([254])*10000)
    (output / "grid.yaml").write_text(yaml.safe_dump(dict(
        image="grid.pgm", resolution=.3, origin=[-10.,-10.,0.], negate=0,
        occupied_thresh=.65, free_thresh=.25)))
    meta = output / "map_meta.yaml"
    meta.write_text(yaml.safe_dump(dict(frame="map", frame_id="map", nav_grid="grid.yaml")))
    return meta


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "domain90.lock").open("w") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        meta = write_test_map(OUT)
        results = []
        for speed, obstacle in [(1., False), (1.6, False), (1.6, True)]:
            result = run_case(speed, obstacle, meta)
            results.append(result)
            print(json.dumps(result, indent=2), flush=True)
        (OUT / "candidate.json").write_text(json.dumps(results, indent=2))
    ordinary, fast, blocked = results
    assert all(r.get("status") == 4 and r["stack_exit"] == 0 for r in results)
    assert fast["cruise_vx_median_m_s"] > 1.0
    for result in results:
        assert all(stage["hold_max_abs_component"] == 0. for stage in result["arrival_stop"].values())
    for clear in (ordinary, fast):
        assert clear["approach_abs_yaw_max_deg"] < 15.
        assert clear["corner_xtrack_max_m"] < .20
        assert clear["exit_yaw_error_median_deg"] < 10.
    assert blocked["obstacle_event"]["inserted_velocity"][0] > 1.0
    assert blocked["obstacle_event"]["stopping_polygon"] == "FrontStop"
    assert blocked["stopped_body_speed_peak_m_s"] == 0.
    assert blocked["insert_to_zero_command_s"] < .25
    assert blocked["post_clear_resume_s"] < 5.


if __name__ == "__main__":
    main()
