"""Relay native alignment, or own map→odom in the web localization session."""
import json

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def xyz(point):
    return [point.x, point.y, point.z]


def rotation(quaternion):
    return Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w])


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


class LocalizationState(Node):
    def __init__(self, **kwargs):
        super().__init__("localization_state", **kwargs)
        self.mode = self.declare_parameter("mode", "mapping").value
        self.map_version = self.declare_parameter("map_version", "").value
        self.navigation_outputs = self.declare_parameter("navigation_outputs", False).value
        self.own_map_tf = self.declare_parameter("own_map_tf", False).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.anchor_source = None
        self.anchor_stamp_ns = None
        self.priority = "rtab"
        self.manual_request_ns = None
        self.manual_alignment = self.native_alignment = None
        self.correction = self.last_odom = self.native_pending = self.manual_pending = None
        if self.mode == "localization":
            self.proximity_enable_requested = False
            self.parameter_client = self.create_client(SetParameters, "/rtabmap/rtabmap/set_parameters")
            self.update_parameters_client = self.create_client(Empty, "/rtabmap/rtabmap/update_parameters")
        self.publisher = self.create_publisher(String, "/localization/state", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Info, "/rtabmap/info", self.observation, 10)
        if self.navigation_outputs:
            from dog_nav_interfaces.msg import LocalizationStatus
            self.status_type = LocalizationStatus
            self.status_publisher = self.create_publisher(LocalizationStatus, "/localization/status", 10)
            self.pose_publisher = self.create_publisher(PoseWithCovarianceStamped, "/localization/pose", 10)
            self.odom_publisher = self.create_publisher(Odometry, "/odom", 10)
            self.create_subscription(Odometry, "/lio/odom", self.odometry, 10)
            self.create_subscription(PoseWithCovarianceStamped, "/rtabmap/localization_pose", self.localization_pose, 10)
            if self.own_map_tf:
                self.buffer = Buffer(node=self)
                self.listener = TransformListener(self.buffer, self)
                self.broadcaster = TransformBroadcaster(self)
                self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, "/rtabmap/initialpose", 5)
                self.create_subscription(PoseWithCovarianceStamped, "/localization/set_initial_pose", self.manual_pose, 5)
                self.create_subscription(String, "/localization/alignment_priority", self.set_priority, 5)
            self.create_timer(0.2, self.publish_health)

    def observation(self, message):
        # Only the first native visual match enables spatial matching.
        if self.mode == "localization" and message.loop_closure_id > 0 and not self.proximity_enable_requested:
            self.proximity_enable_requested = True
            request = SetParameters.Request(parameters=[
                Parameter("RGBD/ProximityBySpace", value="true").to_parameter_msg(),
            ])
            self.proximity_request = self.parameter_client.call_async(request)
            self.proximity_request.add_done_callback(self.apply_proximity_parameters)
        statistics = dict(zip(message.stats_keys, message.stats_values))
        landmark_id = int(statistics.get("Loop/Landmark_detected/", 0))
        accepted = message.loop_closure_id != 0 or message.proximity_detection_id != 0 or landmark_id != 0
        diagnostic = {
            "event": "native_info", "state": "OK" if accepted else "NO_MATCH",
            "mode": self.mode, "map_version": self.map_version,
            "source_stamp_ns": message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec,
            "native_match_accepted": accepted,
            "visual_localization_accepted": message.loop_closure_id != 0,
            "accepted_loop_id": message.loop_closure_id,
            "proximity_detection_id": message.proximity_detection_id,
            "landmark_id": landmark_id,
        }
        if self.navigation_outputs:
            self.publish_health(diagnostic)
        else:
            self.publisher.publish(String(data=json.dumps(diagnostic)))

    def apply_proximity_parameters(self, future):
        self.proximity_update_request = self.update_parameters_client.call_async(Empty.Request())

    def localization_pose(self, message):
        if self.own_map_tf:
            self.native_pending = message
            self.apply_native()
        else:
            self.accept_alignment(message, "native")

    def odometry(self, message):
        self.odom_publisher.publish(message)
        if not self.own_map_tf:
            return
        self.last_odom = message
        if self.manual_pending is not None:
            self.manual_pose(self.manual_pending)
        elif self.native_pending is not None:
            self.apply_native()
        if self.correction is not None:
            self.publish_correction(message.header.stamp)

    def apply_native(self):
        message = self.native_pending
        if self.manual_request_ns is not None and stamp_ns(message) <= self.manual_request_ns:
            # An earlier image can finish registration after the operator click.
            self.native_pending = None
            return
        try:
            # Match the RTAB pose to the LIO transform at the observation stamp,
            # not to the newer odometry available when registration finishes.
            odom = self.buffer.lookup_transform("odom", "base_link", Time.from_msg(message.header.stamp))
        except TransformException:
            return  # The independent TF callback may arrive after the pose.
        self.native_pending = None
        pose = message.pose.pose
        r = rotation(pose.orientation) * rotation(odom.transform.rotation).inv()
        correction = r, xyz(pose.position) - r.apply(xyz(odom.transform.translation))
        self.native_alignment = message, correction
        if self.priority == "rtab" or self.manual_alignment is None:
            self.correction = correction
            self.accept_alignment(message, "native")

    def manual_pose(self, message):
        self.native_pending = None
        if self.last_odom is None:
            self.manual_pending = message
            return
        self.manual_pending = None
        self.manual_request_ns = stamp_ns(message)
        self.native_alignment = None
        odom = self.last_odom.pose.pose
        pose = message.pose.pose
        odom_rotation = rotation(odom.orientation)
        current_rotation, current_position = odom_rotation, xyz(odom.position)
        if self.correction is not None:
            r, t = self.correction
            current_rotation, current_position = r * odom_rotation, r.apply(current_position) + t
        # The operator supplies XY and heading only; preserve height and tilt.
        delta_yaw = rotation(pose.orientation).as_euler("ZYX")[0] - current_rotation.as_euler("ZYX")[0]
        target_rotation = Rotation.from_euler("z", delta_yaw) * current_rotation
        pose.position.z = float(current_position[2])
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, target_rotation.as_quat())
        r = target_rotation * odom_rotation.inv()
        self.correction = r, xyz(pose.position) - r.apply(xyz(odom.position))
        message.header.stamp = self.last_odom.header.stamp
        self.manual_alignment = message, self.correction
        self.initial_pose.publish(message)  # Native RTAB search hint; not a match.
        self.accept_alignment(message, "manual")

    def set_priority(self, message):
        self.priority = message.data
        if self.manual_alignment and (self.priority == "manual" or not self.native_alignment):
            source, alignment = "manual", self.manual_alignment
        else:
            source, alignment = "native", self.native_alignment
        if alignment is not None and self.correction is not alignment[1]:
            pose, self.correction = alignment
            self.accept_alignment(pose, source, event="alignment_selected")
        else:
            self.publish_health()

    def publish_correction(self, stamp):
        # One authority in the workbench: RTAB wrapper TF is disabled there.
        r, t = self.correction
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, self.map_frame
        transform.child_frame_id = "odom"
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, t)
        transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = map(float, r.as_quat())
        self.broadcaster.sendTransform(transform)

    def accept_alignment(self, message, source, event=None):
        self.anchor_source = source
        self.anchor_stamp_ns = stamp_ns(message)
        self.pose_publisher.publish(message)
        self.publish_health({"event": event or f"{source}_pose", "state": "OK",
                             "source_stamp_ns": self.anchor_stamp_ns,
                             "native_pose_received": event is None and source == "native"})

    def publish_health(self, diagnostic=None):
        # A missed visual observation is not a reset. This heartbeat does
        # not re-date the anchor; only an actual new alignment replaces it.
        aligned = self.anchor_source is not None
        state = "OK" if aligned else "NO_MATCH"
        status = self.status_type()
        status.stamp = self.get_clock().now().to_msg()
        status.state, status.score = state, float(aligned)
        self.status_publisher.publish(status)
        report = dict(diagnostic or {"event": "navigation_health", "state": state})
        report.update(mode=self.mode, map_version=self.map_version,
                      navigation_state=state,
                      navigation_reason="tracking" if aligned else "waiting_map_alignment",
                      navigation_score=float(aligned),
                      anchor_source=self.anchor_source,
                      anchor_stamp_ns=self.anchor_stamp_ns,
                      alignment_priority=self.priority,
                      score_meaning="map alignment established, not pose accuracy or freshness")
        self.publisher.publish(String(data=json.dumps(report)))


def main():
    rclpy.init()
    node = LocalizationState()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
