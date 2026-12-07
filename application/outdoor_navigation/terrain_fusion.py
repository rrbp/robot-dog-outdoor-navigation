"""Depth decoding and source-owned terrain memory in gravity-aligned odometry."""
import numpy as np
from scipy.spatial import cKDTree
from outdoor_navigation.terrain_detection import step_cells


def validate_depth(message, camera_info, stride=2):
    """Validate the image contract before waiting for a possibly invalid frame's TF."""
    if not isinstance(stride, (int, np.integer)) or stride < 1:
        raise ValueError('Depth sampling stride must be a positive integer')
    if message.encoding == '32FC1':
        dtype, scale = np.dtype('f4'), 1.
    elif message.encoding == '16UC1':
        dtype, scale = np.dtype('u2'), .001
    else:
        raise ValueError(f'Unsupported aligned depth encoding: {message.encoding}')
    dtype = dtype.newbyteorder('>' if message.is_bigendian else '<')
    if message.width <= 0 or message.height <= 0:
        raise ValueError('Aligned depth image dimensions must be positive')
    if (camera_info.width, camera_info.height) != (message.width, message.height):
        raise ValueError('Aligned depth and color CameraInfo dimensions differ')
    if message.header.frame_id != camera_info.header.frame_id:
        raise ValueError('Aligned depth and color CameraInfo optical frames differ')
    if not message.header.frame_id:
        raise ValueError('Aligned depth optical frame is empty')
    minimum_row = message.width * dtype.itemsize
    minimum_size = (message.height-1) * message.step + minimum_row
    if message.step < minimum_row or len(message.data) < minimum_size:
        raise ValueError('Aligned depth image step or data length is too small')
    intrinsics = [camera_info.k[i] for i in (0, 4, 2, 5)]
    if not np.isfinite(intrinsics).all() or min(intrinsics[:2]) <= 0:
        raise ValueError('Aligned depth camera focal lengths must be positive and intrinsics finite')
    return dtype, scale


def depth_points(message, camera_info, stride=2):
    """Return optical-frame XYZ; ROS 32FC1 is metres and 16UC1 is millimetres.

    Image.step includes row padding. Zero, negative and nonfinite depth means
    unobserved, so those pixels provide neither an obstacle nor clearing evidence.
    """
    return project_depth(depth_metres(message, camera_info, stride), camera_info, stride)


def depth_metres(message, camera_info, stride=2):
    dtype, scale = validate_depth(message, camera_info, stride)
    image = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.step, dtype.itemsize))
    return image.astype(np.float32, copy=False) * scale if scale != 1. else image


def project_depth(image, camera_info, stride):
    z = image[::stride, ::stride]
    v, u = np.mgrid[0:image.shape[0]:stride, 0:image.shape[1]:stride]
    valid = np.isfinite(z) & (z > 0)
    z, u, v = z[valid], u[valid], v[valid]
    fx, fy, cx, cy = (camera_info.k[i] for i in (0, 4, 2, 5))
    return np.column_stack(((u-cx)*z/fx, (v-cy)*z/fy, z))


class TerrainMemory:
    """Keep each source's observations independent, then merge confirmed steps.

    No observations leave remembered steps intact. A supported lower surface can
    clear the same source's old step; it cannot erase another sensor's evidence.
    Cached points retain their full odometry Z; only classification uses height
    relative to the simultaneous LiDAR origin, for both camera and laser input.
    """
    def __init__(self, resolution=.05, step_height=.06, upper_height=.30,
                 range_min=.4, range_max=8., retention_range=15.,
                 cell_ttl_s=8.0, near_body_ttl_s=2.5, near_body_radius=.70):
        self.resolution, self.threshold, self.upper = resolution, step_height, upper_height
        self.range_min, self.range_max, self.retention_range = range_min, range_max, retention_range
        self.cell_ttl_ns = int(cell_ttl_s * 1_000_000_000)
        self.near_body_ttl_ns = int(near_body_ttl_s * 1_000_000_000)
        self.near_body_radius = near_body_radius
        self.sources = {'lidar': {}, 'rgbd': {}}
        self._last_hit = {'lidar': {}, 'rgbd': {}}

        self._previous_clear = {}
        self._last_depth_ns = None
        self._previous_laser_clear = {}
        self._last_laser_ns = None
        self._last_rgbd_hit = {}

    def clear_rgbd_free_space(self, depth, intrinsics, camera_rotation, camera_origin, stamp_ns):
        """Remove a camera step only when two distinct frames see beyond its whole cell.

        Project a box around the cached surface. All pixels enclosing that box
        must be in view, valid, and farther than the back of the box. A nearer
        or missing return anywhere preserves it, including partially blind curbs.
        """
        if self._last_depth_ns is not None and stamp_ns <= self._last_depth_ns:
            self._previous_clear.clear()
            return 0
        self._last_depth_ns = stamp_ns
        cache = self.sources['rgbd']
        if not cache:
            self._previous_clear.clear()
            return 0
        keys = list(cache)
        centers = np.column_stack(((np.asarray(keys) + .5) * self.resolution,
                                   list(cache.values())))
        # Supported surfaces in step_cells span at most 4 cm between quantiles.
        half = self.resolution / 2
        corners = np.array([(x, y, z) for x in (-half, half)
                            for y in (-half, half) for z in (-.02, .02)])
        camera = (centers[:, None] + corners - camera_origin) @ camera_rotation
        z = camera[:, :, 2]
        in_front = np.flatnonzero((z.min(axis=1) > 0) & (z.max(axis=1) <= self.range_max))
        fx, fy, cx, cy = (intrinsics[i] for i in (0, 4, 2, 5))
        pixels = camera[in_front, :, :2] / z[in_front, :, None]
        pixels = pixels * (fx, fy) + (cx, cy)
        lo = np.floor(pixels.min(axis=1)).astype(int)
        hi = np.ceil(pixels.max(axis=1)).astype(int)
        height, width = depth.shape
        inside = np.flatnonzero((lo >= 0).all(axis=1) & (hi < (width, height)).all(axis=1))
        observed_free = {}
        removed = 0
        for j in inside:
            i = in_front[j]
            u0, v0 = lo[j]
            u1, v1 = hi[j]
            patch = depth[v0:v1+1, u0:u1+1]
            if not np.isfinite(patch).all() or patch.min() <= z[i].max() + self.resolution:
                continue
            key = keys[i]
            if self._previous_clear.get(key) == cache[key]:
                del cache[key]
                removed += 1
            else:
                observed_free[key] = cache[key]
        self._previous_clear = observed_free
        return removed

    def clear_lidar_free_space(self, world_points, origin, stamp_ns):
        """Use measured laser rays across the old RGBD surface, including below its top."""
        cache = self.sources['rgbd']
        if not cache:
            self._previous_laser_clear.clear()
            return 0
        if self._last_laser_ns is not None and stamp_ns <= self._last_laser_ns:
            self._previous_laser_clear.clear()
            return 0
        # Rate-limit only free-space checks to one per 300 ms.
        if self._last_laser_ns is not None and stamp_ns - self._last_laser_ns < 300_000_000:
            return 0
        self._last_laser_ns = stamp_ns
        points = np.asarray(world_points)
        offsets = points - origin
        ranges = np.sqrt(np.einsum('ij,ij->i', offsets, offsets))
        valid = np.isfinite(ranges) & (ranges > .02)
        if np.count_nonzero(valid) < 3:
            self._previous_laser_clear.clear()
            return 0
        ranges = ranges[valid]
        directions = offsets[valid] / ranges[:, None]
        tree = cKDTree(directions, compact_nodes=False, balanced_tree=False, leafsize=64)
        keys = list(cache)
        centers = np.column_stack(((np.asarray(keys) + .5) * self.resolution,
                                   list(cache.values()))) - origin
        distance = np.linalg.norm(centers, axis=1)
        eligible = np.flatnonzero((distance >= .15) & (distance <= self.range_max))
        # Require three neighboring returns beyond each quadrant at both heights.
        q = self.resolution / 4
        tests = np.array([(x, y, z) for x in (-q, q) for y in (-q, q)
                          for z in (-self.threshold / 2, 0.)])
        probes = centers[eligible, None, :] + tests
        expected = np.linalg.norm(probes, axis=2)
        separation, index = tree.query(probes / expected[:, :, None], k=3)
        crossed = ((separation * expected[:, :, None] < self.resolution / 4) &
                   (ranges[index] > expected[:, :, None] + self.threshold)).all(axis=(1, 2))
        positive = {}
        removed = 0
        for i in eligible[crossed]:
            # Veto clearance if any return ends near the remembered material.
            radius = self.resolution + self.threshold
            around = tree.query_ball_point(centers[i] / distance[i],
                                           min(2., 2 * radius / distance[i]))
            if np.any(np.abs(ranges[around]-distance[i]) <= radius):
                continue
            # A return closer on a ray intersecting the old cell occludes it.
            # Sparse valid returns elsewhere in the cell cannot clear that shadow.
            rays = directions[around]
            inv = 1. / np.where(np.abs(rays) < 1e-12, 1e-12, rays)
            half_box = np.array([self.resolution/2, self.resolution/2, self.threshold/2])
            a = (centers[i] - half_box) * inv
            b = (centers[i] + half_box) * inv
            entry = np.minimum(a, b).max(axis=1)
            exit_distance = np.maximum(a, b).min(axis=1)
            if np.any((entry <= exit_distance) & (ranges[around] <= exit_distance + self.resolution)):
                continue
            key = keys[i]
            if self._last_rgbd_hit.get(key, -1) >= stamp_ns:
                continue
            if self._previous_laser_clear.get(key) == cache[key]:
                del cache[key]
                removed += 1
            else:
                positive[key] = cache[key]
        self._previous_laser_clear = positive
        return removed

    def observe(self, source, points_odom, lidar_origin, stamp_ns=None):
        p = np.asarray(points_odom, dtype=float).reshape(-1, 3)
        offsets = p - lidar_origin
        distance = np.sqrt(np.einsum('ij,ij->i', offsets, offsets))
        p = p[np.isfinite(p).all(axis=1) & (distance >= self.range_min) & (distance <= self.range_max)]
        level = p.copy()
        level[:, 2] -= lidar_origin[2]
        steps, observed = step_cells(level, self.resolution, self.threshold, self.upper)
        cache = self.sources[source]
        for key, z in observed.items():
            previous = cache.get(key)
            if previous is not None and previous-(z+lidar_origin[2]) >= self.threshold-1e-9:
                del cache[key]
                self._last_hit[source].pop(key, None)
        cache.update({key: z+lidar_origin[2] for key, z in steps.items()})
        now_ns = stamp_ns if stamp_ns is not None else (
            self._last_depth_ns if source == 'rgbd' else self._last_laser_ns)
        if now_ns is not None:
            for key in steps:
                self._last_hit[source][key] = now_ns
        if source == 'rgbd' and self._last_depth_ns is not None:
            for key in steps:
                self._last_rgbd_hit[key] = self._last_depth_ns
                self._previous_laser_clear.pop(key, None)
                self._previous_clear.pop(key, None)
        for name, values in self.sources.items():
            kept = {}
            hits = self._last_hit[name]
            for key, z in values.items():
                dist = np.linalg.norm((np.array(key)+.5)*self.resolution - lidar_origin[:2])
                if dist >= self.retention_range:
                    continue
                if now_ns is not None and key in hits:
                    ttl = self.near_body_ttl_ns if dist < self.near_body_radius else self.cell_ttl_ns
                    if now_ns - hits[key] > ttl:
                        continue
                kept[key] = z
            self.sources[name] = kept
            self._last_hit[name] = {k: t for k, t in hits.items() if k in kept}
        self._last_rgbd_hit = {k: t for k,t in self._last_rgbd_hit.items() if k in self.sources['rgbd']}
        return {'range_points': len(p), 'detected_cells': len(steps), 'observed_cells': len(observed),
                'cached_cells': {name: len(values) for name, values in self.sources.items()}}

    def cells(self):
        merged = {}
        for values in self.sources.values():
            for key, z in values.items():
                merged[key] = max(merged.get(key, -np.inf), z)
        return merged

    def points(self, source=None):
        values = self.cells() if source is None else self.sources[source]
        # Match CollisionMonitor's min_points representation: nine points/cell.
        if not values:
            return np.empty((0, 3), dtype=np.float32)
        keys = np.asarray(list(values), dtype=float)
        offsets = np.asarray([(dx, dy) for dx in (.2, .5, .8) for dy in (.2, .5, .8)])
        points = np.empty((len(keys), 9, 3), dtype=float)
        points[:, :, :2] = (keys[:, None, :]+offsets) * self.resolution
        points[:, :, 2] = np.asarray(list(values.values()))[:, None]
        return points.reshape(-1, 3).astype(np.float32)
