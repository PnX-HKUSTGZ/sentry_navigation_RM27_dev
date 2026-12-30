"""No pose seed. Maintain one map <- camera_init transform from real scans."""

from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .model import Pose, rz, wrap, yaw


def offset(match, frame):
    # Point-LIO already estimates attitude from gravity. Map yaw is the
    # remaining free rotation. Do not rotate gravity to fit a noisy wall.
    r = Rotation.from_quat(match["q"]).as_matrix()
    delta = r @ frame.r.T
    if delta[2, 2] < math.cos(math.radians(4.0)):
        return None
    a = yaw(delta)
    return a, match["p"] - rz(a) @ frame.p


def pose_from(transform, frame, vehicle):
    a, t = transform
    r = rz(a)
    center = r @ frame.center(vehicle) + t
    laser = r @ (frame.p + frame.r @ vehicle.calibration["lidar_to_imu_T"]) + t
    turret = wrap(a + yaw(frame.r))
    return Pose(center, wrap(turret - frame.joint), turret, frame.stamp, laser)


class Registration:
    """A static scan and a hand-spun sweep use the same search and quality gates."""

    def __init__(self, vehicle, engine, grid, pool=None):
        self.pool = pool
        self.pending = None
        self.v, self.engine, self.grid = vehicle, engine, grid
        self.backend = ""
        self.fallback = ""
        self.reset()

    def reset(self):
        if self.pending is not None:
            self.pending[0].cancel()
            self.pending = None
        self.transform = None
        self.proposal = None
        self.last_search = -math.inf
        self.history = deque(maxlen=48)
        self.heading = None
        self.turn = 0.0
        self.quality = self.inliers = self.alternative = 0.0
        self.note = "保持静止，正在采集初始扫描"
        self.failure_count = 0
        self.reason = ""
        self.search_ms = 0.0

    def _gather(self, frame):
        a = yaw(frame.r)
        if self.heading is not None:
            self.turn += wrap(a - self.heading)
        self.heading = a
        # Each cloud is already deskewed in a common camera_init frame. Keep
        # distinct bearings when the operator spins slowly, with a bounded tail.
        while self.history and (
            frame.stamp - self.history[0][0] > 35
            or np.linalg.norm(self.history[0][2] - frame.center(self.v)) > 0.50
        ):
            self.history.popleft()
        if (
            len(self.history) < 4
            or abs(wrap(a - self.history[-1][1])) > 0.10
            or frame.stamp - self.history[-1][0] > 0.65
        ):
            stride = max(1, math.ceil(len(frame.points) / 2600))
            self.history.append((frame.stamp, a, frame.center(self.v), frame.points[::stride].copy()))

    def _search(self, frame):
        self._gather(frame)
        if self.pending is not None:
            task, ref = self.pending
            if not task.done():
                return
            self.pending = None
            m = task.result()
            if (
                ref.identity != frame.identity
                or frame.stamp - ref.stamp > 3.0
                or np.linalg.norm(frame.center(self.v) - ref.center(self.v)) > 0.45
            ):
                self.proposal = None
                return
        else:
            if len(self.history) < 4 or frame.stamp - self.last_search < 0.39:
                return
            self.last_search = frame.stamp
            data = np.concatenate([h[-1] for h in self.history] + [frame.points[:60000]])
            scan = frame.scan(data)
            if self.pool is not None:
                self.pending = (self.pool.submit(self.engine.acquire, scan, frame.quat), frame)
                return
            ref = frame
            m = self.engine.acquire(scan, frame.quat)
        self.quality, self.inliers, self.alternative = m["quality"], m["inliers"], m["alternative"]
        self.backend, self.fallback, self.search_ms = m["backend"], m["fallback"], m["ms"]
        self.reason = m["reason"]
        proposed = offset(m, ref) if m["confident"] else None
        if proposed is None:
            self.proposal = None
            self.note = "位置仍有歧义，请手控原地慢转，观察不同方向"
            return
        now = pose_from(proposed, frame, self.v)
        if not self.grid.valid(now.xy):
            self.note = "候选位置不在可通行地面，请换位复核"
            self.proposal = None
            return
        if self.proposal is not None:
            last = pose_from(self.proposal, frame, self.v)
            if (
                np.linalg.norm(now.center - last.center) < 0.085
                and abs(wrap(now.heading - last.heading)) < 0.028
            ):
                self.transform = proposed
                self.history.clear()
                self.proposal = None
                return
        self.proposal = proposed
        self.note = "已找到候选位置，正在复核"

    def observe(self, frame):
        if self.transform is None:
            self._search(frame)
            if self.transform is None:
                return None
        a, t = self.transform
        r = rz(a)
        predicted = r @ frame.p + t
        q = Rotation.from_matrix(r @ frame.r).as_quat()
        m = self.engine.refine(frame.scan(), predicted, q)
        self.quality, self.inliers = m["quality"], m["inliers"]
        measured = offset(m, frame)
        # The current scan must independently support the accumulated
        # hypothesis before the panel is allowed to offer a heading lock.
        if (
            measured is None
            or not m["valid"]
            or not m["visible"]
            or m["weak"] < 0.002
            or np.linalg.norm(m["p"] - predicted) > 0.10
            or abs(wrap(measured[0] - a)) > 0.055
        ):
            return self.reject("当前扫描匹配不足，已暂停")
        # Apply a small gravity-preserving correction about the live IMU,
        # not the origin of a long odometry trajectory.
        a = wrap(a + 0.28 * wrap(measured[0] - a))
        t = predicted + 0.38 * (m["p"] - predicted) - rz(a) @ frame.p
        pose = pose_from((a, t), frame, self.v)
        ij = self.grid.index(pose.xy)
        if (
            not self.grid.valid(pose.xy)
            or abs(self.grid.floor[ij[1], ij[0]] + self.v.base_height - pose.center[2]) > 0.095
        ):
            return self.reject("当前位置与地图支撑面不一致")
        self.transform = (a, t)
        self.note = "定位成功，请手动对齐过洞朝向，停稳后锁定"
        self.failure_count = 0
        return pose

    def reject(self, note):
        self.failure_count += 1
        self.note = note
        if self.failure_count >= 3:
            self.reset()
            self.note = "跟踪中断，已重新启动全场定位"
        return None

    def in_map(self, points):
        a, t = self.transform
        return points @ rz(a).T + t
