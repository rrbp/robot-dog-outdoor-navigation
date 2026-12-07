"""Record LIO message/TF evidence during an explicitly requested offline run."""
import csv
import json
import os
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_msgs.msg import TFMessage


def main():
    output = Path(os.environ["LIO_RUN_OUTPUT"])
    rclpy.init()
    node = rclpy.create_node("lio_replay_probe")
    odometry, transforms, clouds = [], [], {"body": [], "world": []}
    samples = {"body": {}, "world": {}}
    running = [True]
    signal.signal(signal.SIGUSR1, lambda *_: running.__setitem__(0, False))

    def odom_callback(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        odometry.append([msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                         p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z,
                         msg.header.frame_id, msg.child_frame_id,
                         list(msg.pose.covariance), list(msg.twist.covariance)])

    def cloud_callback(msg, name):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        clouds[name].append([stamp, msg.width * msg.height, msg.header.frame_id])
        # Identical point indices in body/world outputs test the actual rigid transform.
        samples[name][stamp] = read_points_numpy(msg, field_names=("x", "y", "z"))[::4096].copy()

    node.create_subscription(Odometry, "/lio/odom", odom_callback, 1000)
    node.create_subscription(PointCloud2, "/lio/cloud_deskewed", lambda msg: cloud_callback(msg, "body"), 100)
    node.create_subscription(PointCloud2, "/lio/cloud_registered", lambda msg: cloud_callback(msg, "world"), 100)
    node.create_subscription(TFMessage, "/tf", lambda msg: transforms.extend(msg.transforms), 1000)
    started = time.monotonic()
    while running[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = time.monotonic() - started
    node.destroy_node()
    rclpy.shutdown()

    with (output / "trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["utc_ns", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
                         "vx_body_m_s", "vy_body_m_s", "vz_body_m_s", "wx_body_rad_s", "wy_body_rad_s", "wz_body_rad_s"])
        writer.writerows(row[:14] for row in odometry)
    for name, rows in clouds.items():
        with (output / (name + "_clouds.csv")).open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["utc_ns", "points", "frame"])
            writer.writerows(rows)
    if not odometry:
        (output / "summary.json").write_text(json.dumps(dict(
            status="no_odometry", odom_count=0, wall_duration_s=elapsed,
            detail="Input/runtime failure; inspect lio.log and input_replay.log."), indent=2) + "\n")
        raise RuntimeError("LIO produced no odometry; raw probe files were saved")
    pose = np.array([row[:14] for row in odometry], dtype=np.float64)
    tf_rows = {(t.header.stamp.sec * 10**9 + t.header.stamp.nanosec): t for t in transforms}
    cloud_errors, tf_errors = [], []
    for row in odometry:
        stamp, position, quaternion = row[0], np.array(row[1:4]), np.array(row[4:8])
        # Callback delivery is independent; compare only messages received at the same stamp.
        if stamp in samples["body"] and stamp in samples["world"]:
            expected = Rotation.from_quat(quaternion).apply(samples["body"][stamp]) + position
            cloud_errors.extend(np.linalg.norm(expected - samples["world"][stamp], axis=1).tolist())
        if stamp in tf_rows:
            t = tf_rows[stamp].transform
            tf_errors.append(float(np.linalg.norm(position - [t.translation.x, t.translation.y, t.translation.z])))
    initial = pose[pose[:, 0] < odometry[0][0] + 2_000_000_000, 1:4]
    summary = {
        "wall_duration_s": elapsed,
        "odom_count": len(odometry),
        "odom_utc_range_s": (pose[[0, -1], 0] / 1e9).tolist(),
        "odom_frames": sorted(set((row[14], row[15]) for row in odometry)),
        "odom_numeric_finite": bool(np.isfinite(pose).all()),
        "odom_stamp_nonincreasing_count": int(np.sum(np.diff(pose[:, 0]) <= 0)),
        "odom_interval_s_min_median_max": [float(f(np.diff(pose[:, 0]) / 1e9)) for f in (np.min, np.median, np.max)],
        "position_xyz_min_m": pose[:, 1:4].min(axis=0).tolist(),
        "position_xyz_max_m": pose[:, 1:4].max(axis=0).tolist(),
        "final_position_m": pose[-1, 1:4].tolist(),
        "path_length_m": float(np.linalg.norm(np.diff(pose[:, 1:4], axis=0), axis=1).sum()),
        "max_position_step_m": float(np.linalg.norm(np.diff(pose[:, 1:4], axis=0), axis=1).max()),
        "first_2s_xyz_span_m": np.ptp(initial, axis=0).tolist(),
        "quaternion_norm_max_abs_error": float(np.abs(np.linalg.norm(pose[:, 4:8], axis=1) - 1).max()),
        "pose_covariance_diagonal_min": np.array([row[16] for row in odometry])[:, ::7].min(axis=0).tolist(),
        "pose_covariance_diagonal_max": np.array([row[16] for row in odometry])[:, ::7].max(axis=0).tolist(),
        "tf_count": len(transforms),
        "tf_edges": sorted(set((t.header.frame_id, t.child_frame_id) for t in transforms)),
        "tf_odom_position_max_error_m": max(tf_errors),
        "body_world_compared_points": len(cloud_errors),
        "body_world_transform_max_error_m": max(cloud_errors),
        "clouds": {name: {"count": len(rows), "utc_range_s": [rows[0][0] / 1e9, rows[-1][0] / 1e9],
                            "frames": sorted(set(row[2] for row in rows)),
                            "points_min_median_max": [float(f([row[1] for row in rows])) for f in (np.min, np.median, np.max)]}
                   for name, rows in clouds.items()},
        "interpretation": "Saved-data software evidence only; no ground truth, extrinsic accuracy or motion safety claim.",
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
