"""ROS fixtures for offline-only CI. No controller/driver or production topic."""

import array
from bench_clock import sensor

from sensor_msgs.msg import PointField
from rm27_localization_interfaces.msg import FrontendFrame


def stamp(where, t):
    ns = round(t * 1e9)
    where.sec, where.nanosec = divmod(ns, 10**9)


def message(f, wall=None):
    m = FrontendFrame()
    m.instance_id, m.epoch = f.identity
    m.sequence = f.seq
    m.lidar_updates, m.effective_points = 12, 300
    cloud = m.cloud
    cloud.header.frame_id = "camera_init"
    stamp(cloud.header.stamp, sensor.time() - 0.02 if wall is None else wall)
    od = m.odometry
    od.header.frame_id = "camera_init"
    od.header.stamp = cloud.header.stamp
    od.child_frame_id = "body"
    p, q = od.pose.pose.position, od.pose.pose.orientation
    p.x, p.y, p.z = f.p.tolist()
    q.x, q.y, q.z, q.w = f.quat.tolist()
    cloud.height, cloud.width = 1, len(f.points)
    cloud.point_step = 12
    cloud.row_step = cloud.width * 12
    cloud.fields = [
        PointField(name=name, offset=4 * i, datatype=7, count=1) for i, name in enumerate("xyz")
    ]
    cloud.data = array.array("B", f.points.astype("<f4").tobytes())
    return m
