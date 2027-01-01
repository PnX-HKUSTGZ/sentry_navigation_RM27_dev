"""Bounded, subscriber-aware RViz2 output."""

import array
from pathlib import Path
import time
import numpy as np
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from .protocol import ROOT


def xyz(points, limit, stamp):
    stride = max(1, (len(points) + limit - 1) // limit)
    data = np.ascontiguousarray(points[::stride, :3], dtype="<f4")
    m = PointCloud2(
        height=1,
        width=len(data),
        point_step=12,
        row_step=data.nbytes,
        is_dense=True,
        fields=[
            PointField(name=name, offset=4 * i, datatype=7, count=1) for i, name in enumerate("xyz")
        ],
    )
    m.header.frame_id = "map"
    m.header.stamp = stamp
    m.data = array.array("B", data.tobytes())
    return m


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def marker(kind, num, color):
    m = Marker(type=kind, id=num, ns="sentry")
    m.header.frame_id = "map"
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.lifetime.nanosec = 520000000
    return m


class Display:
    def __init__(self, node):
        self.node = node
        lite = node.declare_parameter("lite", False).value
        self.cloud_limit = 24000 if lite else 65000
        self.scan_limit = 1600 if lite else 3000
        self.scan_period = 0.29 if lite else 0.18
        self.map_period = 1.5 if lite else 1.0
        self.marker_period = 0.22 if lite else 0.15
        self.rates = {}
        self.init = ""
        self.last_scan = self.last_markers = self.last_trace = -1.0
        self.trace = None
        self.last_route = None
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan = node.create_publisher(PointCloud2, ROOT + "/scan", 1)
        self.cloud = node.create_publisher(PointCloud2, ROOT + "/cloud", durable)
        self.marks = node.create_publisher(MarkerArray, ROOT + "/markers", 1)
        self.path = node.create_publisher(RosPath, ROOT + "/path", durable)
        self.robot = node.create_publisher(String, "/robot_description", durable)
        desc = Path(get_package_share_directory("sentry_real_rviz")) / "rviz/visual.urdf"
        self.robot.publish(String(data=desc.read_text()))
        node.create_subscription(DiagnosticArray, "/point_lio/input_diagnostics", self.diagnostic, best)
        node.create_subscription(DiagnosticArray, "/point_lio/diagnostics", self.diagnostic, best)
        if not node.mapping:
            src = node.target / "map.pcd"
            with src.open("rb") as f:
                for _ in range(15):
                    if f.readline().strip() == b"DATA binary":
                        break
                else:
                    raise ValueError("invalid saved map.pcd")
                data = np.memmap(src, mode="r", dtype="<f4", offset=f.tell()).reshape(-1, 3)
                self.cloud.publish(xyz(data, self.cloud_limit, node.get_clock().now().to_msg()))

    def diagnostic(self, d):
        for item in d.status:
            name = item.name.split("/")[-1]
            if name in ("imu_input", "lidar_input"):
                values = {k.key: k.value for k in item.values}
                self.rates[name] = (time.monotonic(), float(values.get("receive_hz", "0")))
            if name == "initialization":
                self.init = item.message

    def sensors(self):
        def rate(k):
            t, hz = self.rates.get(k, (-1.0, 0.0))
            return f"{hz:.0f}" if time.monotonic() - t < 2.2 else "—"

        return f'雷达 {rate("lidar_input")} Hz    IMU {rate("imu_input")} Hz'

    def survey(self, points):
        if self.cloud.get_subscription_count():
            self.cloud.publish(xyz(points, self.cloud_limit, self.node.get_clock().now().to_msg()))

    def update_scan(self, points, stamp):
        t = time.monotonic()
        if t - self.last_scan > self.scan_period and self.scan.get_subscription_count():
            self.last_scan = t
            self.scan.publish(xyz(points, self.scan_limit, stamp))

    def route(self, path):
        if self.last_route is path:
            return
        self.last_route = path
        msg = RosPath()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        g = self.node.grid
        for x, y in path[:: max(1, len(path) // 750)]:
            ps = PoseStamped()
            ps.header = msg.header
            ix, iy = g.index([x, y])
            ps.pose.position = point(x, y, g.floor[iy, ix] + 0.06)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path.publish(msg)

    def draw(self, now, goal):
        n = self.node
        if not self.marks.get_subscription_count() or now - self.last_markers < self.marker_period:
            return
        self.last_markers = now
        m = []
        if n.path:
            if self.trace is None or now - self.last_trace > 0.72:
                self.last_trace = now
                self.trace = marker(Marker.LINE_STRIP, 1, (0.05, 0.62, 0.91, 0.9))
                self.trace.scale.x = 0.038
                if n.mapping:
                    self.trace.points = [
                        point(x, y, z + 0.024) for x, y, z in n.path[:: max(1, len(n.path) // 350)]
                    ]
                else:
                    self.trace.points = [
                        point(x, y, 0.07) for x, y in n.path[:: max(1, len(n.path) // 350)]
                    ]
            if len(self.trace.points) > 1:
                m.append(self.trace)
        if n.mapping and len(n.missing):
            marks = marker(Marker.SPHERE_LIST, 6, (1.0, 0.56, 0.04, 0.94))
            marks.scale.x = marks.scale.y = 0.16
            marks.scale.z = 0.07
            marks.points = [point(x, y, z + 0.44) for x, y, z in n.missing]
            m.append(marks)
        if n.pose:
            a = n.pose.heading
            x, y, z = n.pose.center
            direction = np.array([np.cos(a), np.sin(a)])
            arrow = marker(Marker.ARROW, 2, (0.1, 0.53, 0.98, 1.0))
            arrow.points = [point(x, y, z + 0.37), point(*(n.pose.xy + 0.82 * direction), z + 0.37)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.052, 0.15, 0.18
            m.append(arrow)
            if not n.mapping:
                view = n.ctrl.view
                masked = np.flatnonzero(~view.clear)
                if len(masked):
                    # Broken red arc marks directions vetoed by live low rays.
                    arc = marker(Marker.LINE_LIST, 7, (0.98, 0.16, 0.06, 0.92))
                    arc.scale.x = 0.048
                    angles = (masked[:, None] + [-0.44, 0.44]).ravel() * view.step
                    xy = n.pose.xy + view.radius * np.c_[np.cos(angles), np.sin(angles)]
                    arc.points = [point(*pos, z + 0.11) for pos in xy]
                    m.append(arc)
                if n.ctrl.reference is None:
                    guide = marker(Marker.LINE_LIST, 3, (0.02, 0.49, 0.97, 0.8))
                    guide.scale.x = 0.022
                    guide.points = [
                        point(*(n.pose.xy + r * direction), z + 0.085)
                        for a in np.arange(0.45, 3.1, 0.27)
                        for r in (a, a + 0.15)
                    ]
                    m.append(guide)
                for i, o in enumerate(n.ctrl.watch.tracks):
                    obstacle = marker(Marker.CYLINDER, 10 + i, (1.0, 0.09, 0.04, 0.58))
                    obstacle.pose.position = point(*o.xy, z + 0.1)
                    obstacle.scale.x = obstacle.scale.y = 2 * float(o.envelope(n.pose.stamp))
                    obstacle.scale.z = 0.36
                    m.append(obstacle)
        if goal is not None:
            dest = marker(Marker.CYLINDER, 4, (1.0, 0.61, 0.02, 0.92))
            x, y = n.grid.index(goal)
            dest.pose.position = point(*goal, n.grid.floor[y, x] + 0.16)
            dest.scale.x = dest.scale.y = 0.22
            dest.scale.z = 0.32
            m.append(dest)
        self.marks.publish(MarkerArray(markers=m))
