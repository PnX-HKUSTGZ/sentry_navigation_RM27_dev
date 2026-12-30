"""Moving Livox/IMU bench. Launches only the sensor frontend in a local test domain."""

import argparse
import json
import math
from pathlib import Path
from bench_clock import sensor

import numpy as np
from _real_core import Engine
from real_nav.inputs import Frames
from real_nav.localization import Registration
from real_nav.maps import Survey, load
from real_nav.model import wrap
from real_nav.motion import Controller
from room import V, BOXES
from raw_frontend import exercise
from livox_ros_driver2.msg import CustomMsg, CustomPoint


def step(t, duration, start, distance, derivative):
    t = np.asarray(t) - start
    w = np.pi / duration
    if derivative == 0:
        return distance * 0.5 * (1 - np.cos(w * np.clip(t, 0, duration)))
    s = np.sin(w * t) if derivative == 1 else w * np.cos(w * t)
    return np.where((0 < t) & (t < duration), 0.5 * w * distance * s, 0.0)


def state(t, k, nav=False):
    if nav:
        x = np.zeros_like(t) + (0.7 if not k else 0.0)
        y = np.zeros_like(t) + (-0.5 if not k else 0.0)
        a = step(t, 6.0, 6.0, math.tau, k) + (1.83 if not k else 0.0)
    else:
        x = step(t, 5.0, 4.0, 1.45, k) - step(t, 6.0, 16.0, 2.7, k)
        y = step(t, 4.0, 11.0, -1.15, k)
        a = step(t, 7.0, 8.0, math.tau, k)
    return x, y, a


def inertial(t, nav):
    a = float(state(t, 0, nav)[2])
    w = float(state(t, 1, nav)[2])
    dx, dy, b = map(float, state(t, 2, nav))
    c, s = math.cos(a), math.sin(a)
    x, y, _ = V.imu_xyz
    return w, (dx * c + dy * s - w * w * x - b * y) / 9.81, (dy * c - dx * s + b * x - w * w * y) / 9.81


class Lidar:
    def __init__(self, nav, pose=state, moving=None):
        self.nav = nav
        self.pose = pose
        self.moving = moving
        self.last_hits = 0
        self.scan = CustomMsg()
        self.scan.header.frame_id = "left_mid360"
        n = 23000
        self.pts = [CustomPoint(tag=16, line=i % 4, reflectivity=78) for i in range(n)]
        self.offset = np.arange(n) / n / 10.0

    def __call__(self, t):
        rng = np.random.default_rng(round(t * 10) + (700 if self.nav else 0))
        n = len(self.offset)
        # Every ray uses its own acquisition time and the rotating IMU lever arm.
        bx, by, a = self.pose(t - 0.1 + self.offset, 0, self.nav)
        c, s = np.cos(a), np.sin(a)
        tx, ty, tz = np.array(V.imu_xyz) + [-0.011, -0.04223, 0.02656]
        x, y, z = bx + tx * c - ty * s, by + tx * s + ty * c, V.base_height + tz
        az = rng.uniform(-np.pi, np.pi, n)
        el = rng.uniform(-0.125, 0.9, n)
        rx, ry, dz = np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)
        # Apply the old driver R_x(+30 deg) in the logical IMU frame.
        ry, dz = 0.8660254 * ry - 0.5 * dz, 0.8660254 * dz + 0.5 * ry
        dx, dy = c * rx - s * ry, s * rx + c * ry
        d = np.where(dz < 0.0, -z / dz, 100.0)
        boxes = BOXES
        if self.moving and t >= 13.8:
            boxes = BOXES + [self.moving(t - 0.1 + self.offset)]
        for low, left, high, right, h in boxes:
            x1, x2 = (low - x) / dx, (high - x) / dx
            y1, y2 = (left - y) / dy, (right - y) / dy
            near = np.maximum(np.minimum(x1, x2), np.minimum(y1, y2))
            far = np.minimum(np.maximum(x1, x2), np.maximum(y1, y2))
            dist = np.where(near > 0, near, far)
            before = d
            d = np.where((far >= near) & (dist > 0) & (z + dist * dz < h), np.minimum(dist, d), d)
        visible = d < before if boxes is not BOXES else None
        d += rng.normal(0, 0.006, n)
        mask = (d > 0.60) & (d < 14)
        if visible is not None:
            self.last_hits = int(np.sum(visible & mask))
        ids = np.where(mask)[0]
        points = np.stack((rx[ids], ry[ids], dz[ids]), axis=1) * d[ids, None]
        offsets = (self.offset[ids] * 1e9).astype(int)
        for p, xyz, o in zip(self.pts, points.tolist(), offsets.tolist()):
            p.x, p.y, p.z = xyz
            p.offset_time = o
        self.scan.point_num = len(ids)
        self.scan.points = self.pts[: len(ids)]
        return self.scan


def bench(out, nav=False, seconds=None, cuda=False, stride=8):
    survey = Survey(V)
    registration = None
    if nav:
        grid = load(out, V)
        engine = Engine(str(out), V.imu_xyz, cuda)
        registration = Registration(V, engine, grid)
        ctrl = Controller(V, engine, grid)
    q = Frames(V)
    poses = []
    rejects = []

    def collect(m, t):
        try:
            f = q.decode(m, sensor.time())
        except ValueError as exc:
            rejects.append(str(exc))
            return
        if nav:
            p = registration.observe(f)
            if not p:
                return
            ctrl.update(p, registration.in_map(f.points))
            center = p.center
            a = p.heading
        else:
            center = survey.add(f)
            a = np.arctan2(f.r[1, 0], f.r[0, 0])
        x, y, h = state(t, 0, nav)
        # The initial IMU is at (0, -0.126) in the fixture.
        poses.append([t, center[0] - x, center[1] - (y + 0.126), center[2] - 0.08, wrap(a - h)])

    received, bad = exercise(
        seconds or (14 if nav else 24), collect, Lidar(nav), lambda t: inertial(t, nav), stride=stride
    )
    if not nav:
        survey.save(out)
    if not poses:
        raise RuntimeError((rejects[:2], registration and registration.reason))
    poses = np.array(poses)
    e = np.linalg.norm(poses[:, 1:3], axis=1)
    result = dict(
        stage="localization" if nav else "mapping",
        accepted=len(poses),
        time_range=poses[[0, -1], 0].tolist(),
        input_rejected=len(rejects),
        received=len(received),
        frames_without_pose=len(received) - len(poses),
        horizontal_rmse=float(np.sqrt(np.mean(e * e))),
        max_xy=float(e.max()),
        max_yaw_deg=float(np.degrees(abs(poses[:, -1])).max()),
        last_error=poses[-1, 1:].tolist(),
    )
    if nav:
        ctrl.lock()
        ok = ctrl.accept([-0.65, -0.75], "fixture-only")
        result.update(
            backend=registration.backend,
            search_ms=registration.search_ms,
            route_ready=ok,
            plan_note=ctrl.note,
            route_points=len(ctrl.path),
            obstacles=len(ctrl.watch.tracks),
        )
    if received:
        age = 1000 * np.array(received)[:, 0]
        result.update(age_p50_ms=float(np.median(age)), age_p95_ms=float(np.percentile(age, 95)))
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("map", type=Path)
    a.add_argument("--nav", action="store_true")
    a.add_argument("--cuda", action="store_true")
    a.add_argument("--stride", type=int, choices=[1, 2, 3, 4, 8], default=8)
    args = a.parse_args()
    bench(args.map, args.nav, cuda=args.cuda, stride=args.stride)
