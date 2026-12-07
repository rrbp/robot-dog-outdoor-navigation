"""Navigation usability of a native map fix propagated by LIO, in source time.

This monitors the estimate, not the motion controller. It never sends commands.
Body speed supplies an independent travel bound; disagreement does not identify
which estimator is wrong (for example, carrying the dog also violates the bound).
"""
from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation


DEFAULTS = {
    "native_max_age_s": 30.0,
    "native_max_distance_m": 10.0,
    "odom_timeout_s": 0.5,
    "info_timeout_s": 3.0,
    "base_timeout_s": 0.5,
    "motion_window_s": 2.0,
    "motion_excess_m": 0.5,
    "motion_scale": 1.5,
    "fault_confirm_s": 0.5,
    "max_lio_speed_mps": 2.0,
    "anchor_alignment_s": 0.15,
    "require_base_velocity": True,
    "require_map": True,
}


class LocalizationHealth:
    def __init__(self, **parameters):
        self.p = dict(DEFAULTS, **parameters)
        self.odom = deque()
        self.base = deque()
        self.info_stamp = None
        self.anchor = None
        self.map_bounds = None
        self.path = 0.0
        self.bad_since = None
        self.last_fault_stamp = -math.inf
        self.fault_reason = ""
        self.input_fault = ""

    def add_info(self, stamp):
        self.info_stamp = stamp

    def add_base(self, stamp, vx, vy, connected):
        speed = math.hypot(vx, vy)
        self.base.append((stamp, speed, connected and math.isfinite(speed)))
        while self.base and self.base[0][0] < stamp - 70.0:
            self.base.popleft()

    def add_odom(self, stamp, position, quaternion):
        if not all(math.isfinite(v) for v in (*position, *quaternion, stamp)) or sum(v*v for v in quaternion) < 1e-12:
            self.input_fault = "invalid_lio_pose"
            fault_stamp = stamp if math.isfinite(stamp) else (self.odom[-1][0] if self.odom else -math.inf)
            self.last_fault_stamp = max(self.last_fault_stamp, fault_stamp)
            self.fault_reason = self.input_fault
            return
        self.input_fault = ""
        speed = 0.0
        if self.odom:
            old = self.odom[-1]
            dt = stamp - old[0]
            if dt <= 0:
                self.input_fault = "lio_stamp_not_increasing"
                self.last_fault_stamp = max(self.last_fault_stamp, old[0])
                self.fault_reason = self.input_fault
                return
            distance = math.dist(position[:2], old[1][:2])
            self.path += distance
            speed = distance / dt
            if dt > self.p["odom_timeout_s"]:
                self.last_fault_stamp = stamp
                self.fault_reason = "lio_source_gap"
        self.odom.append((stamp, tuple(position), tuple(quaternion), self.path, speed))
        while self.odom and self.odom[0][0] < stamp - 70.0:
            self.odom.popleft()

    def add_anchor(self, stamp, position, quaternion):
        # Only RTAB's actual native pose establishes/re-establishes map alignment.
        # An Info match event or a repeatedly broadcast map->odom cannot do this.
        if not self.odom or not all(math.isfinite(v) for v in (stamp, *position, *quaternion)) or sum(v*v for v in quaternion) < 1e-12:
            return False
        if self.input_fault:
            return False
        if self.last_fault_stamp > -math.inf:
            reason, _ = self.motion_check()
            if reason or self.bad_since is not None:
                return False
        nearest = min(self.odom, key=lambda row: abs(row[0] - stamp))
        if abs(nearest[0] - stamp) > self.p["anchor_alignment_s"]:
            return False
        if self.anchor and stamp <= self.anchor[0]:
            return False
        correction = Rotation.from_quat(quaternion) * Rotation.from_quat(nearest[2]).inv()
        translation = np.asarray(position) - correction.apply(nearest[1])
        self.anchor = (stamp, correction, translation, nearest[3])
        return True

    def set_map(self, origin, quaternion, resolution, width, height):
        self.map_bounds = (np.asarray(origin), Rotation.from_quat(quaternion).inv(),
                           resolution * width, resolution * height)

    def motion_check(self):
        current = self.odom[-1]
        stamp = current[0]
        metrics = {"lio_speed_mps": current[4]}
        reason = ""
        if current[4] > self.p["max_lio_speed_mps"]:
            reason = "lio_speed_exceeds_limit"
        if self.p["require_base_velocity"]:
            if not self.base or not self.base[-1][2] or stamp - self.base[-1][0] > self.p["base_timeout_s"]:
                self.bad_since = None
                return "base_velocity_unavailable", metrics
            start = stamp - self.p["motion_window_s"]
            candidates = [row for row in self.odom if row[0] <= start]
            if not candidates:
                self.bad_since = None
                return "motion_window_warming", metrics
            old = candidates[-1]
            before = [row for row in self.base if row[0] <= old[0]]
            if not before:
                self.bad_since = None
                return "motion_window_warming", metrics
            last = before[-1]
            cursor = old[0]
            travel = 0.0
            for sample in [row for row in self.base if old[0] < row[0] <= stamp] + [(stamp, last[1], last[2])]:
                if not last[2] or sample[0] - last[0] > self.p["base_timeout_s"]:
                    self.bad_since = None
                    return "base_velocity_window_gap", metrics
                travel += last[1] * (sample[0] - cursor)
                cursor = sample[0]
                last = sample
            displacement = math.dist(current[1][:2], old[1][:2])
            limit = self.p["motion_excess_m"] + self.p["motion_scale"] * travel
            metrics.update(lio_window_displacement_m=displacement, base_window_travel_m=travel,
                           motion_limit_m=limit, motion_window_s=stamp-old[0])
            if displacement > limit:
                reason = "lio_base_motion_disagreement"
        if reason:
            if self.bad_since is None:
                self.bad_since = stamp
            if stamp - self.bad_since >= self.p["fault_confirm_s"]:
                self.last_fault_stamp = stamp
                self.fault_reason = reason
                return reason, metrics
        else:
            self.bad_since = None
        return "", metrics

    def evaluate(self, now):
        details = {"last_native_match_age_s": None if self.anchor is None else now-self.anchor[0]}
        reason = self.input_fault
        if self.odom:
            motion_reason, metrics = self.motion_check()
            details.update(metrics)
            reason = reason or motion_reason
            details["odom_age_s"] = now - self.odom[-1][0]
            if not -0.1 <= details["odom_age_s"] <= self.p["odom_timeout_s"]:
                reason = "lio_stale"
        else:
            reason = "waiting_lio"
        if self.anchor is None:
            return "NO_MATCH", "waiting_native_map_pose", details
        if self.info_stamp is None or not -0.1 <= now-self.info_stamp <= self.p["info_timeout_s"]:
            reason = reason or "rtab_info_stale"
        if self.p["require_base_velocity"] and (not self.base or not -0.1 <= now-self.base[-1][0] <= self.p["base_timeout_s"]):
            reason = reason or "base_velocity_stale"
        if self.last_fault_stamp >= self.anchor[0]:
            reason = reason or "awaiting_relocalization_after_" + self.fault_reason
        if not -0.1 <= details["last_native_match_age_s"] <= self.p["native_max_age_s"]:
            reason = reason or "native_match_expired"
        if self.odom:
            distance = self.odom[-1][3] - self.anchor[3]
            details["travel_since_native_match_m"] = distance
            if distance > self.p["native_max_distance_m"]:
                reason = reason or "native_match_travel_exceeded"
            position = self.anchor[1].apply(self.odom[-1][1]) + self.anchor[2]
            details["map_position"] = position.tolist()
            if self.map_bounds:
                origin, rotation, width, height = self.map_bounds
                point = rotation.apply(position-origin)
                if not (0 <= point[0] < width and 0 <= point[1] < height):
                    reason = reason or "outside_map_bounds"
            elif self.p["require_map"]:
                reason = reason or "waiting_map"
        return ("DEGRADED", reason, details) if reason else ("OK", "tracking", details)
