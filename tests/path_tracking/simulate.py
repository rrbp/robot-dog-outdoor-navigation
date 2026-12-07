"""Compare native MPPI alignment on a 0.30 m map using synthetic body motion."""
import json
import math
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
import threading
import time

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import FollowPath, SmoothPath
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
import yaml

from outdoor_navigation.field_profile import write_field_profile


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "runs/path_tracking/final"
assert os.environ["ROS_DOMAIN_ID"] == "96"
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


def run_case(offset, obstacle, start_y, map_meta, *, output=OUT, start_yaw=0., heading=None):
    case = output / f"offset_{offset}_start_{start_y:g}_{'obstacle' if obstacle else 'clear'}"
    if output != OUT and heading is not None:
        case = case.with_name(f"{case.name}_heading_{heading}")
    case.mkdir(exist_ok=True)
    launch_params, _, _ = write_field_profile(case)
    config = Path(launch_params["robot_params_file"])
    profile = yaml.safe_load(config.read_text())
    mppi = profile["controller_server"]["ros__parameters"]["FollowPath"]
    assert mppi["PathAlignCritic"]["offset_from_furthest"] == 5
    assert [mppi[key] for key in ("ax_max", "ax_min", "ay_max", "ay_min")] == [1.0, -1.0, 1.0, -1.0]
    mppi["PathAlignCritic"]["offset_from_furthest"] = offset
    if heading is not None:
        mppi["PathAlignCritic"]["use_path_orientations"] = heading
    if heading is False:
        profile["smoother_server"]["ros__parameters"]["route_smoother"]["plugin"] = (
            "nav2_smoother::SimpleSmoother")
    mppi["visualize"] = True
    config.write_text(yaml.safe_dump(profile, sort_keys=False))

    context = Context()
    context.init()
    node = rclpy.create_node("path_tracking_fixture", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    broadcaster = TransformBroadcaster(node)
    odom = node.create_publisher(Odometry, "/odom", 10)
    cloud = node.create_publisher(PointCloud2, "/navigation/obstacles", 10)
    position = [0., start_y, start_yaw]
    velocity = [0., 0., 0.]
    samples, local_paths = [], []
    command_stages = {"controller": [], "smoother": [], "collision_monitor": []}
    last = time.monotonic()
    moving = False

    def command(msg, stage):
        values = [msg.linear.x, msg.linear.y, msg.angular.z]
        if stage == "collision_monitor":
            velocity[:] = values
        if moving:
            command_stages[stage].append(values)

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

    obstacle_points = [(2.85 + i*.04, -.10 + j*.04, .35) for i in range(6) for j in range(6)] if obstacle else []

    def publish_cloud():
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id="odom")
        cloud.publish(create_cloud_xyz32(header, obstacle_points if moving else []))

    def track_local(msg):
        if moving and len(msg.poses) >= 2:
            local_paths.append([time.monotonic(), *position[:2], msg.header.frame_id,
                                [(p.pose.position.x, p.pose.position.y) for p in msg.poses]])

    node.create_subscription(Twist, "/cmd_vel_nav", lambda msg: command(msg, "controller"), 10)
    node.create_subscription(Twist, "/cmd_vel_smoothed", lambda msg: command(msg, "smoother"), 10)
    node.create_subscription(Twist, "/grid_nav/cmd_vel", lambda msg: command(msg, "collision_monitor"), 10)
    node.create_subscription(RosPath, "/transformed_global_plan", track_local, 10)
    node.create_timer(.025, update)
    node.create_timer(.10, publish_cloud)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    command_line = ["ros2", "launch", "dog_nav_bringup", "grid_nav.launch.py",
                    f"map_meta:={map_meta}", f"robot_params_file:={config}"]
    log = (case / "stack.log").open("w")
    process = subprocess.Popen(command_line, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    record = {"offset": offset, "obstacle": obstacle, "start_y": start_y,
              "start_yaw_rad": start_yaw,
              "use_path_orientations": mppi["PathAlignCritic"].get("use_path_orientations", False)}
    reference = []
    try:
        lifecycle = node.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        smoother = ActionClient(node, SmoothPath, "/smooth_path")
        controller = ActionClient(node, FollowPath, "/follow_path")
        assert lifecycle.wait_for_service(timeout_sec=40)
        assert smoother.wait_for_server(timeout_sec=30)
        assert controller.wait_for_server(timeout_sec=30)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and "collision_monitor" not in [
                p.node_name for p in node.get_publishers_info_by_topic("/grid_nav/cmd_vel")]:
            time.sleep(.1)
        time.sleep(4)
        assert "lite3_base_bridge" not in node.get_node_names()

        # NavFn's observed spacing on the actual 0.30 m grid is 0.15 m.
        xy = [(i*.15, 0.) for i in range(31)] + [(4.5, i*.15) for i in range(1, 22)]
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
        except TimeoutError:
            await_result(handle.cancel_goal_async(), 10)
            record["status"] = "timeout"
        moving = False
        if samples:
            begin = samples[0][0]
            corner = [point_distance(x,y,reference) for _, x, y, *_ in samples if 3.8 < x and y < .9]
            xtrack = [point_distance(x,y,reference) for _, x, y, *_ in samples]
            loc_xtrack = [point_distance(x,y,path) for _,x,y,frame,path in local_paths if frame == "odom"]
            first_leg = [abs(y) for _,x,y,*_ in samples if 1. < x < 2.3]
            straight = [s for s in samples if 1.5 < s[1] < 2.5]
            approach = [s for s in samples if 2.5 < s[1] < 3.5]
            after_turn = [s for s in samples if 0.7 < s[2] < 1.4 and s[1] > 4.0]
            record.update(
                straight_abs_yaw_median_deg=median(math.degrees(abs(s[3])) for s in straight) if straight else None,
                straight_abs_vy_mean_m_s=sum(abs(s[5]) for s in straight) / len(straight) if straight else None,
                approach_abs_yaw_max_deg=max((math.degrees(abs(s[3])) for s in approach), default=None),
                after_turn_abs_yaw_error_median_deg=median(math.degrees(abs(s[3] - math.pi / 2))
                                                         for s in after_turn) if after_turn else None,
                elapsed_s=samples[-1][0] - begin, endpoint=position,
                xtrack_rms_m=math.sqrt(sum(e*e for e in xtrack)/len(xtrack)),
                corner_xtrack_max_m=max(corner,default=None),
                local_xtrack_mean_m=sum(loc_xtrack)/len(loc_xtrack) if loc_xtrack else None,
                first_leg_xtrack_mean_m=sum(first_leg)/len(first_leg) if first_leg else None,
                peak_abs_vy=max(abs(s[5]) for s in samples),
                obstacle_center_min_m=min(math.hypot(x-2.95,y) for _,x,y,*_ in samples) if obstacle else None,
                transformed_path_count=len(local_paths),
                peak_twist_by_stage={name: [max(abs(row[i]) for row in rows) for i in range(3)]
                                     for name, rows in command_stages.items() if rows},
            )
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
                                                    "controller_paths":local_paths}))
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
    meta = write_test_map(OUT)
    results = []
    for offset, obstacle, start_y in [(20, False, .65), (5, False, .65), (5, False, 0.), (5, True, 0.)]:
        results.append(run_case(offset, obstacle, start_y, meta, heading=False))
        print(json.dumps(results[-1], indent=2), flush=True)
    (OUT / "comparison.json").write_text(json.dumps(results, indent=2))
    assert all(r.get("status") == 4 for r in results[1:]), results
    assert results[1]["first_leg_xtrack_mean_m"] < .10, results[1]
    assert results[1]["corner_xtrack_max_m"] < .15, results[1]
    assert results[3]["obstacle_center_min_m"] > .55, results[3]


if __name__ == "__main__":
    main()

