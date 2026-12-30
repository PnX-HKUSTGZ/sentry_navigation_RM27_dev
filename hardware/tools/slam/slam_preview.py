"""Bounded, live display of a manual survey with live graph correction.

The previews use only accepted keyframes. The 2-D layer is for checking coverage,
not for navigation. The full-resolution map is built separately by slam_export.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


PITCH = 0.10
SIDE = 1000
CLOUD_LIMIT = 65536


def header(t):
    sec, ns = divmod(round(float(t) * 1e9), 1_000_000_000)
    return Header(frame_id="map", stamp=Time(sec=sec, nanosec=ns))


def pointcloud(points, h):
    points = np.ascontiguousarray(points, dtype="<f4")
    fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate("xyz")
    ]
    msg = PointCloud2(
        header=h,
        height=1,
        width=len(points),
        fields=fields,
        point_step=12,
        row_step=12 * len(points),
        is_dense=True,
        is_bigendian=False,
    )
    msg.data.frombytes(points.tobytes())
    return msg


class Layers:
    """A complete preview generation. Safe to build in a worker without DDS."""

    def __init__(self, axle=0.081, limit=CLOUD_LIMIT):
        self.axle = axle
        self.path = Path()
        self.xyz = np.full((limit, 3), np.nan, dtype="<f4")
        self.low = np.full((SIDE, SIDE), np.inf, dtype=np.float32)
        self.high = -self.low
        self.votes = np.zeros((SIDE, SIDE), dtype=np.uint16)
        self.lo = np.array([SIDE, SIDE])
        self.hi = np.zeros(2, dtype=int)
        self.path_min = np.full(2, np.inf)
        self.path_max = -self.path_min

    def _accumulate(self, t, pose, cloud):
        p = PoseStamped(header=header(t))
        p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, pose[:3, 3])
        q = p.pose.orientation
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose[:3, :3]).as_quat())
        self.path.poses.append(p)
        self.path_min = np.minimum(self.path_min, pose[:2, 3])
        self.path_max = np.maximum(self.path_max, pose[:2, 3])
        # Keep the sensor blind annulus, including possible chassis echoes,
        # out of the display, as in the final fusion.
        valid = cloud[:, 0] ** 2 + cloud[:, 1] ** 2 > 0.415**2
        if not valid.all():
            cloud = cloud[valid]
        if not len(cloud):
            return
        world = cloud @ pose[:3, :3].T + pose[:3, 3]
        # One direct-mapped cache entry per hashed 8 cm voxel. Collisions
        # replace display points only. The full input clouds stay untouched.
        x, y, z = np.floor(world / 0.08).astype(np.int64).T
        slots = (x * 73856093 ^ y * 19349663 ^ z * 83492791) % len(self.xyz)
        self.xyz[slots] = world

        x = np.floor(world[:, 0] / PITCH).astype(np.int32) + SIDE // 2
        y = np.floor(world[:, 1] / PITCH).astype(np.int32) + SIDE // 2
        z = world[:, 2]
        inside = (x >= 0) & (y >= 0) & (x < SIDE) & (y < SIDE)
        if not inside.all():
            x, y, z = x[inside], y[inside], z[inside]
            if not len(x):
                return
        self.lo = np.minimum(self.lo, [x.min(), y.min()])
        self.hi = np.maximum(self.hi, [x.max() + 1, y.max() + 1])
        cells = y * SIDE + x
        np.minimum.at(self.low.ravel(), cells, z)
        np.maximum.at(self.high.ravel(), cells, z)
        # Repeated cell indices get identical values from this gather.
        # Scatter once per scan, without sorting thousands of duplicate hits.
        ground = cells[abs(z - (pose[2, 3] - self.axle)) <= 0.04]
        votes = self.votes.ravel()
        votes[ground] = votes[ground] + 1

    def support(self):
        # RViz renders only confirmed cells at their measured height. Do not
        # turn the 2-D unknown background into an opaque plane across ramps.
        x, y = self.lo
        xx, yy = self.hi
        window = np.s_[y:yy, x:xx]
        low, high = self.low[window], self.high[window]
        j, i = np.nonzero((self.votes[window] >= 2) & (high - low <= 0.055))
        return np.column_stack(
            (
                (x + i + 0.5 - SIDE // 2) * PITCH,
                (y + j + 0.5 - SIDE // 2) * PITCH,
                (low[j, i] + high[j, i]) * 0.5 - 0.018,
            )
        )

    def _grid(self, h):
        start = np.maximum(self.lo - 4, 0)
        x, y = start
        xx, yy = np.minimum(self.hi + 4, SIDE)
        low = self.low[y:yy, x:xx]
        high = self.high[y:yy, x:xx]
        cells = np.full(low.shape, -1, np.int8)
        cells[self.votes[y:yy, x:xx] >= 2] = 0
        cells[(high - low) > 0.055] = 100
        msg = OccupancyGrid(header=h)
        msg.info.resolution = PITCH
        msg.info.height, msg.info.width = cells.shape
        msg.info.origin.position.x, msg.info.origin.position.y = map(float, (start - SIDE // 2) * PITCH)
        msg.info.origin.orientation.w = 1.0
        msg.data.frombytes(cells.tobytes())
        return msg


class Preview:
    def __init__(self, node, axle=0.081, lite=False):
        qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
        )
        self.grid_pub = node.create_publisher(OccupancyGrid, "/map", qos)
        self.cloud_pub = node.create_publisher(PointCloud2, "/cloud_registered", qos)
        self.path_pub = node.create_publisher(Path, "/manual_slam/path", qos)
        self.floor_pub = node.create_publisher(PointCloud2, "/manual_slam/floor", qos)
        self.area = 0.0
        self.last = -np.inf
        self.axle = axle
        self.limit = 24000 if lite else CLOUD_LIMIT
        self.period = 1.0 if lite else 0.5
        self.data = Layers(axle, self.limit)

    def rebuild(self, times, poses, clouds):
        data = Layers(self.axle, self.limit)
        for t, pose, cloud in zip(times, poses, clouds):
            data._accumulate(t, pose, cloud)
        return data

    def update(self, times, poses, clouds, replacement=None, force=False):
        if not len(times):
            return
        if replacement is not None:
            self.data = replacement
            force = True
        data = self.data
        if not force and len(times) <= len(data.path.poses):
            return
        for i in range(len(data.path.poses), len(times)):
            pose = poses(i) if callable(poses) else poses[i]
            data._accumulate(times[i], pose, clouds[i])
        if not force and times[-1] - self.last < self.period:
            return
        self.last = float(times[-1])
        h = header(self.last)
        if (data.hi > data.lo).all():
            self.grid_pub.publish(data._grid(h))
            floor = data.support()
            self.area = len(floor) * PITCH**2
            self.floor_pub.publish(pointcloud(floor, h))
        xyz = data.xyz[np.isfinite(data.xyz[:, 0])]
        self.cloud_pub.publish(pointcloud(xyz, h))
        data.path.header = h
        self.path_pub.publish(data.path)
