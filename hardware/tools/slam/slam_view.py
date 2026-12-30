"""Shared ROS outputs for manual SLAM. This module never publishes motion."""

import json
import math
import time

import numpy as np
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from slam_live import LiveLoops, Solution
from slam_preview import PITCH, SIDE, Preview, header, pointcloud


def message(data):
    return String(data=json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))


def point(p, dz=0.0):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2] + dz))


def marks(h, loop, pose, old_count, recheck=()):
    """Station numbers are stable. Use only ASCII in Ogre's built-in font."""
    items = []
    cyan = (0.16, 0.83, 0.94)
    green = (0.21, 0.98, 0.53)
    gold = (1.0, 0.70, 0.16)
    red = (1.0, 0.30, 0.24)
    white = (0.94, 0.98, 1.0)

    def add(kind, color, width):
        m = Marker(header=h, ns="survey", id=len(items), type=kind)
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        m.scale.x = m.scale.y = m.scale.z = width
        items.append(m)
        return m

    def ring(p, color, r):
        m = add(Marker.LINE_STRIP, color, 0.034)
        m.points = [
            point(p + [r * math.cos(t), r * math.sin(t), 0.045])
            for t in np.linspace(0.0, 2.0 * math.pi, 33)
        ]

    origin = loop.corrected(0)[:3, 3]
    ring(origin, white, 0.34)
    positions = {}
    for i, s in enumerate(loop.groups.stations(), 1):
        positions[i] = loop.corrected(s["anchor"])[:3, 3]
    edges = loop.solution.report["loops"] if loop.solution else []
    closed = set()
    for edge in edges:
        i, j = edge["source"], edge["revisit"]
        if i not in positions or j not in positions:
            continue
        closed.update((i, j))
        a, b = positions[i], positions[j]
        m = add(Marker.LINE_STRIP, green, 0.045)
        m.points = [
            point((1.0 - t) * a + t * b, 0.10 + 1.5 * t * (1.0 - t)) for t in np.linspace(0.0, 1.0, 18)
        ]
    clustered = []
    for i, p in positions.items():
        for center, ids in clustered:
            if np.linalg.norm(center - p) < 0.38:
                ids.append(i)
                break
        else:
            clustered.append((p, [i]))
    for p, ids in clustered:
        color = green if closed.intersection(ids) else cyan
        if loop.target in ids and loop.phase in ("nearby", "checking", "rejected"):
            color = red if loop.phase == "rejected" else gold
        ring(p, color, 0.23)
        text = add(Marker.TEXT_VIEW_FACING, color, 0.27)
        text.pose.position = point(p + [0.0, 0.42, 0.32])
        text.text = "/".join(map(str, ids[-3:]))
    current = pose[:3, 3]
    if loop.phase in ("nearby", "checking", "rejected") and loop.target in positions:
        m = add(Marker.LINE_STRIP, red if loop.phase == "rejected" else gold, 0.035)
        m.points = [point(current, 0.2), point(positions[loop.target], 0.2)]
    arrow = add(Marker.ARROW, gold, 0.07)
    arrow.scale.y, arrow.scale.z = 0.17, 0.20
    arrow.points = [point(current, 0.23), point(current + 0.63 * pose[:3, 0], 0.23)]
    if len(recheck):
        # Crosses indicate previous pivot locations requiring a second look.
        # They are not waypoints or recommended positions to drive to.
        m = add(Marker.LINE_LIST, (1.0, 0.36, 0.77), 0.048)
        for center in np.asarray(recheck):
            for delta in ([0.10, 0.10, 0.0], [0.10, -0.10, 0.0]):
                m.points.extend([point(center - delta, 0.32), point(center + delta, 0.32)])
    count = len(items)
    for i in range(count, old_count):
        items.append(Marker(header=h, ns="survey", id=i, action=Marker.DELETE))
    return MarkerArray(markers=items), count


class SurveyView:
    """Update at sensor cadence, publish at bounded display cadence."""

    def __init__(
        self, node, name, mode, axle=0.081, lite=False, session="", can_save=True, fresh_for=0.5
    ):
        self.name, self.mode, self.session = name, mode, session
        self.can_save = can_save
        self.fresh_for = fresh_for
        self.preview = Preview(node, axle, lite)
        self.live = LiveLoops(self.preview.rebuild, self.event)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ui = node.create_publisher(String, "/manual_slam/ui", qos)
        self.events = node.create_publisher(String, "/manual_slam/loop", qos)
        self.markers = node.create_publisher(MarkerArray, "/manual_slam/markers", qos)
        self.scan = node.create_publisher(PointCloud2, "/manual_slam/scan", 1)
        self.limit = 1400 if lite else 3200
        self.period = 0.29 if lite else 0.16
        self.last_pub = self.last_scan = self.last_frame = -math.inf
        self.count = self.skipped = self.old_markers = 0
        self.t = self.pose = None
        self.phase = "waiting"
        self.note = ""
        self.final_report = None
        self.coverage = None
        self.recheck = ()
        self.metrics = {}
        self.still_since = None
        self._rest_pose = None

    def event(self, data):
        self.events.publish(message(dict(session=self.session, **data)))
        if self.mode != "field":
            print("LOOP", json.dumps(data, ensure_ascii=False), flush=True)
            return
        phase = data["phase"]
        if phase == "confirmed":
            edge = data["edge"]
            print(
                f"回环已确认  #{edge['source']} ↔ #{edge['revisit']}  "
                f"重叠 {edge['overlap']:.0%}  点面残差 {edge['plane_rmse_m']*1000:.1f} mm",
                flush=True,
            )
        elif phase == "nearby":
            print(f"接近旧测站 #{data['target']}，请停稳后慢转。", flush=True)
        elif phase == "checking":
            print(f"正在核验测站 #{data['target']}，请继续慢转。", flush=True)
        elif phase == "rejected":
            print("本次回环未通过。请从其他角度补扫墙角和固定结构。", flush=True)
        elif phase == "error":
            print("实时核验失败", data["reason"], flush=True)

    def update(self, t, pose, scan, key, skipped=0, gravity=()):
        """pose is the tracked pivot. Both scan and key are pivot-local."""
        t = float(t)
        now = time.monotonic()
        # A slow creep can pass a per-frame speed check for a long time.
        # Require a full stationary window relative to one common anchor.
        rest = self._rest_pose
        if (
            rest is None
            or now - self.last_frame > 0.5
            or t - self.t > 0.3
            or np.linalg.norm(pose[:3, 3] - rest[:3, 3]) > 0.012
            or np.linalg.norm(pose[:3, :3] - rest[:3, :3]) > 0.034
        ):
            self.still_since = t
            self._rest_pose = pose.copy()
        self.t, self.pose, self.last_frame = t, pose, now
        self.count += 1
        self.skipped = skipped
        self.phase = "mapping"
        self.note = ""
        if key is not None:
            self.live.append(t, pose, key, gravity)
        self.poll()
        if (
            scan is not None
            and t - self.last_scan >= self.period
            and self.scan.get_subscription_count()
        ):
            self.last_scan = t
            p = scan[:: max(1, math.ceil(len(scan) / self.limit))]
            corrected = self.live.transform @ pose
            self.scan.publish(pointcloud(p @ corrected[:3, :3].T + corrected[:3, 3], header(t)))

    def poll(self):
        cache = self.live.poll()
        if cache is not None:
            # An older clearance pass is in a different pose graph.
            self.coverage, self.recheck = None, ()
        live = self.live
        self.preview.update(live.times, live.corrected, live.clouds, cache)
        if self.preview.last != self.metrics.get("stamp"):
            self._metrics()

    def _metrics(self):
        d = self.preview.data
        if not (d.hi > d.lo).all():
            return
        center = ((d.hi + d.lo) / 2 - SIDE // 2) * PITCH
        size = (d.hi - d.lo) * PITCH
        self.metrics = dict(
            stamp=self.preview.last,
            area=round(self.preview.area, 1),
            bounds=[*center.tolist(), *size.tolist()],
            route=[
                *((d.path_min + d.path_max) / 2).tolist(),
                *(d.path_max - d.path_min + 3.3).tolist(),
            ],
        )

    @property
    def still(self):
        return self.still_since is not None and self.t - self.still_since >= 0.4

    def status(self):
        age = time.monotonic() - self.last_frame
        fresh = (age < self.fresh_for or self.mode in ("replay", "fixture")) and self.phase == "mapping"
        data = dict(
            name=self.name,
            mode=self.mode,
            session=self.session,
            phase=self.phase,
            note=self.note,
            scans=self.count,
            skipped=self.skipped,
            keys=len(self.live.times),
            fresh=fresh,
            can_save=self.can_save,
            **self.metrics,
        )
        if self.coverage is not None:
            data["coverage"] = self.coverage
        if self.pose is not None and self.live.times:
            p = self.live.transform @ self.pose
            data.update(self.live.status(self.pose))
            data["phase"] = self.phase if not fresh else data["phase"]
            if not fresh:
                data.update(confirmed_home=False, checking=False)
            data["pose"] = [*p[:3, 3].tolist(), math.atan2(p[1, 0], p[0, 0])]
            data["still"] = self.still
            data["duration"] = round(self.t - self.live.times[0], 1)
            if self.final_report:
                data["accepted"] = self.final_report["accepted"]
                data["stations"] = len(self.final_report["stations"])
                data["match"] = max(self.final_report["loops"], key=lambda e: e["j"], default=None)
            if self.phase == "mapping" and not fresh:
                data.update(phase="stale", confirmed_home=False)
        return data

    def tick(self, force=False):
        if self.phase == "mapping":
            self.poll()
        now = time.monotonic()
        if not force and now - self.last_pub < self.period:
            return
        self.last_pub = now
        data = self.status()
        self.ui.publish(message(data))
        if self.live.times and self.pose is not None and self.markers.get_subscription_count():
            m, self.old_markers = marks(
                header(self.t),
                self.live,
                self.live.transform @ self.pose,
                self.old_markers,
                self.recheck,
            )
            self.markers.publish(m)

    def complete(self, report, poses, data=None):
        """Render the full-record solution after the native loader has accepted it."""
        live = self.live
        tail = poses[-1] @ np.linalg.inv(live.poses[-1])
        last = max(report["loops"], key=lambda e: e["j"], default=None)
        live.solution = Solution(
            live.groups.start, live.times[-1], len(poses), report, poses, tail, last, None, 0.0
        )
        live.transform = tail
        live.phase = "saved"
        self.final_report = report
        self.coverage = report.get("coverage")
        self.recheck = report.get("recheck_xyz", ())
        if data is None:
            data = self.preview.rebuild(live.times, poses, live.clouds)
        self.preview.update(live.times, poses, live.clouds, replacement=data)
        self._metrics()
        self.phase = "saved"
        self.note = (
            "地图已通过实车读图校验。可关闭窗口。"
            if report["accepted"]
            else "地图可读取。本次没有验证通过的回环，建议重新扫测起点。"
        )
        self.tick(force=True)

    def close(self):
        self.live.close()
