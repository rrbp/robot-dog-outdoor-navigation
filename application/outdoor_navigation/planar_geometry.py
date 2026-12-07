"""Gravity-plane navigation projection; all inputs retain their source stamps.

The fixed initial map/odom rotation defines a continuous horizontal odometry
plane. A planar map correction aligns its robot pose with the current full 3-D
map pose. Clouds are transformed in 3-D BEFORE dropping Z into this plane.
"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation


def yaw(rotation):
    axis = rotation.apply([1., 0., 0.])
    return float(np.arctan2(axis[1], axis[0]))


class PlanarProjection:
    def __init__(self, velocity_window=0.0):
        self.reference = None
        self.window = velocity_window
        self.samples = deque()

    def project(self, stamp, position, body_rotation, alignment_rotation, alignment_translation,
                body_velocity, body_angular):
        if self.reference is None:
            self.reference = alignment_rotation
        p = self.reference.apply(position)
        r = self.reference * body_rotation
        angle = yaw(r)
        full_map = alignment_rotation.apply(position) + alignment_translation
        map_angle = yaw(alignment_rotation * body_rotation)
        correction = Rotation.from_euler('z', map_angle - angle)
        offset = full_map[:2] - correction.apply([p[0], p[1], 0.])[:2]
        # ROS odometry twist is expressed in its child frame. Remove roll/pitch
        # before supplying planar body velocity to the controller.
        velocity = Rotation.from_euler('z', -angle).apply(r.apply(body_velocity))[:2]
        # Heading rate of the projected forward axis, not simply gyro Z on slopes.
        forward = r.apply([1., 0., 0.])
        derivative = r.apply(np.cross(body_angular, [1., 0., 0.]))
        rate = (forward[0]*derivative[1]-forward[1]*derivative[0]) / np.dot(forward[:2], forward[:2])
        sample = np.r_[velocity, rate]
        if self.samples and stamp <= self.samples[-1][0]:
            self.samples.clear()
        self.samples.append((stamp, sample))
        while len(self.samples) > 1 and self.samples[1][0] <= stamp-self.window:
            self.samples.popleft()
        # Time-weighted causal mean, independent of uneven LIO publishing cadence.
        if len(self.samples) == 1:
            filtered = sample
        else:
            times = np.array([s[0] for s in self.samples])
            weights = np.diff(np.maximum(times, stamp-self.window))
            filtered = np.average(np.array([s[1] for s in list(self.samples)[:-1]]), axis=0, weights=weights)
        return dict(position=p[:2], yaw=angle, correction_yaw=map_angle-angle,
                    correction_xy=offset, map_position=full_map, twist=filtered)


def project_cloud(points, map_rotation, map_translation, planar_rotation, planar_translation):
    mapped = map_rotation.apply(points) + map_translation
    mapped[:, 2] = 0.
    return planar_rotation.inv().apply(mapped-planar_translation)
