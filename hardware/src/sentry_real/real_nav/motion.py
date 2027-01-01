"""Translation-only navigation and opt-in four-post trials. All internal decisions are map-frame."""

import math
from dataclasses import dataclass
from collections import deque

import cv2
import numpy as np
from _real_core import FaceMotion

from .model import wrap, rz
from . import slalom, formation, brake
from .settings import brake_test_limit


class NearView:
    """Screen directions with no low rays in current registered scans.

    This is a veto for unobserved travel, never a free-space certificate.
    The tilted MID360 can see high walls but miss an entire robot below them.
    """

    radius = 0.90
    bins = 72
    step = math.tau / bins

    def __init__(self, grid, v):
        self.grid = grid
        self.v = v
        self.recent = deque(maxlen=3)
        self.clear = np.zeros(self.bins, bool)
        self.shoulder_bins = 4

    def update(self, points, pose):
        # Intersect each measured ray with a vertical cylinder around the yaw
        # pivot. The phase center is offset and cannot be replaced by the pivot.
        source = pose.laser
        if source is None:
            offset = np.asarray(self.v.imu_xyz) + self.v.calibration["lidar_to_imu_T"]
            source = pose.center + rz(pose.turret) @ offset
        offset = source[:2] - pose.xy
        margin = self.radius**2 - offset @ offset
        if margin <= 0:
            raise ValueError("雷达安装位置超出近场检查范围")
        rays = points - source
        radial = np.maximum(np.sum(rays[:, :2] ** 2, axis=1), 1e-10)
        b = rays[:, :2] @ offset
        ratio = (np.sqrt(b * b + radial * margin) - b) / radial
        # A nearer return on the side of a real wall or moving object still
        # establishes coverage. Never extend a short ray through an obstacle.
        sample = source + np.minimum(1.0, ratio)[:, None] * rays
        index = self.grid.index(sample[:, :2])
        ok = self.grid.inside(index)
        x, y = index[ok].T
        xy = sample[ok, :2] - pose.xy
        height = sample[ok, 2] - self.grid.floor[y, x]
        low = (height > 0.04) & (height < 0.36) & (np.sum(xy**2, axis=1) > 0.42**2)
        direction = np.arctan2(xy[low, 1], xy[low, 0])
        cells = np.rint(direction / self.step).astype(int) % self.bins
        counts = np.bincount(cells, minlength=self.bins)
        if self.recent:
            t, a, _ = self.recent[-1]
            if not 0 < pose.stamp - t < self.v.frame_timeout or abs(wrap(a - pose.turret)) > 0.07:
                self.recent.clear()
        self.recent.append((pose.stamp, pose.turret, counts))
        recent = sum(c for t, _, c in self.recent if pose.stamp - t <= 0.22)
        low_rays = recent + np.roll(recent, 1) + np.roll(recent, -1)
        seen = low_rays >= 4
        # The two shoulders of the vehicle must also have low rays. Include
        # every 5 degree cell in the +/-20 degree band centered on the motion.
        self.clear = np.logical_and.reduce(
            [np.roll(seen, k) for k in range(-self.shoulder_bins, self.shoulder_bins + 1)]
        )

    def covers(self, delta):
        i = round(math.atan2(delta[1], delta[0]) / self.step) % self.bins
        return bool(self.clear[i])


@dataclass
class Obstacle:
    xy: np.ndarray
    velocity: np.ndarray
    radius: float
    seen: float
    hits: int = 1
    face: FaceMotion | None = None
    advance: float = 0.0
    reserve_until: float = -1.0

    def observe_face(self, xy, ego, previous):
        # Keep the last braking reserve across a brief loss or split. Only
        # consecutive, unsplit, dense returns can create a new one.
        if previous is not None and self.seen <= previous.reserve_until:
            self.advance, self.reserve_until = previous.advance, previous.reserve_until
        if xy is None:
            return
        self.face = previous.face if previous and previous.face is not None else FaceMotion()
        shift = self.face.observe(xy, ego, self.seen)
        if shift > 0 and previous is not None:
            horizon = 0.62
            self.advance = max(self.advance, shift * horizon / (self.seen - previous.seen))
            self.reserve_until = self.seen + horizon

    def envelope(self, stamp):
        return self.radius + (self.advance if stamp <= self.reserve_until else 0.0)

    def at(self, stamp):
        return self.xy + self.velocity * np.clip(stamp - self.seen, 0.0, 0.65)


class Watch:
    handoff = 0.8

    def __init__(self, grid, vehicle):
        self.grid, self.v = grid, vehicle
        self.tracks = []

    def clusters(self, points, center):
        return [(p, r) for p, r, _ in self.components(points, center)]

    def components(self, points, center):
        """Extract live intrusions relative to local ground, including new static objects."""
        g = self.grid
        near = points[np.sum((points[:, :2] - center) ** 2, axis=1) < 4.5**2]
        indices = g.index(near[:, :2])
        ok = g.inside(indices)
        x, y = indices[ok].T
        height = near[ok, 2] - g.floor[y, x]
        obj = (g.cells[y, x] == 0) & (
            ((height > 0.043) & (height < self.v.required_headroom)) | (height < -0.085)
        )
        if not np.any(obj):
            return []
        # Connected components only need this scan's bounding box. One pixel
        # of padding gives identical dilation at the crop and full-map borders.
        x, y = x[obj], y[obj]
        ox, oy = max(0, x.min() - 1), max(0, y.min() - 1)
        width = min(g.cells.shape[1], x.max() + 2) - ox
        height = min(g.cells.shape[0], y.max() + 2) - oy
        hits = np.zeros((height, width), np.uint8)
        hits[y - oy, x - ox] = 1
        regions = cv2.dilate(hits, np.ones((3, 3), np.uint8))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(regions, connectivity=8)
        membership = labels[y - oy, x - ox]
        count = np.bincount(membership, minlength=n)
        raw = near[ok, :2][obj] if count.max() >= 240 else None
        result = []
        for idx in np.nonzero(count >= 3)[0]:
            left, bottom, w, h, _ = stats[idx]
            # Split a large cluster so a long obstacle doesn't become a
            # single room-sized disk. Preserve the returns at its edges.
            if max(w, h) * g.res > 0.86:
                jj, ii = np.where((labels == idx) & (hits == 1))
                k = max(1, int(0.23 / g.res))
                # Quantization only partitions returns. A bin center would
                # hide real motion until the obstacle crossed the next edge.
                cells = np.stack((ii + ox, jj + oy), axis=1)
                _, group = np.unique(cells // k, axis=0, return_inverse=True)
                group = group.ravel()
                weight = np.bincount(group)
                centers = np.stack(
                    [np.bincount(group, weights=col) / weight for col in cells.T], axis=1
                )
                radius = np.zeros(len(weight))
                np.maximum.at(radius, group, np.linalg.norm(cells - centers[group], axis=1))
                for c, r in zip(centers, radius):
                    result.append(
                        (g.origin + (c + 0.5) * g.res, max(0.10, (r + 0.708) * g.res + 0.06), None)
                    )
            else:
                c = g.origin + g.res * np.array([left + ox + w / 2, bottom + oy + h / 2])
                xy = raw[membership == idx] if 240 <= count[idx] <= 24000 else None
                result.append((c, max(0.10, 0.5 * math.hypot(w, h) * g.res), xy))
        return result

    def update(self, points, pose):
        t = pose.stamp
        remaining = list(self.tracks)
        now = []
        clusters = self.components(points, pose.xy)
        if len(clusters) > 96:
            raise ValueError("近场异常点过密，请检查传感器或地图")
        predicted = np.array([o.at(t) for o in remaining]).reshape(-1, 2)
        matched = np.zeros(len(remaining), bool)
        for p, r, xy in clusters:
            if remaining:
                distances = np.sum((predicted - p) ** 2, axis=1)
                distances[matched] = np.inf
                i = int(np.argmin(distances))
                last = remaining[i]
                dt = t - last.seen
                if 0.0 < dt < 0.48 and distances[i] < (0.15 + 2.0 * dt) ** 2:
                    matched[i] = True
                    vel = (p - last.xy) / dt
                    v = 0.5 * last.velocity + 0.5 * vel
                    v *= min(1.0, 2.5 / max(1.0e-5, np.linalg.norm(v)))
                    now.append(Obstacle(p, v, max(r, last.radius * 0.9), t, last.hits + 1))
                    now[-1].observe_face(xy, pose.xy, last)
                    continue
            now.append(Obstacle(p, np.zeros(2), r, t))
            now[-1].observe_face(xy, pose.xy, None)
        for i, o in enumerate(remaining):
            if matched[i]:
                continue
            # Don't let an observed obstacle vanish solely by entering the blind zone.
            blind = np.linalg.norm(pose.xy - o.xy) < 0.77 + o.radius
            if blind or t - o.seen < (0.9 if o.hits >= 2 else 0.35):
                now.append(o)
        if len(now) > 180:
            raise ValueError("近场跟踪数量超过限制")
        self.tracks = now

    def obstacles(self, stamp):
        return np.array(
            [(*o.at(stamp), *o.velocity, o.envelope(stamp)) for o in self.tracks], dtype=float
        ).reshape(-1, 5)

    def blocked(self, start, end, t, horizon=0.75):
        for o in self.tracks:
            # A lost track inside the scanner's blind ring has no fresh bearing.
            # Its last return cannot authorize a reverse or sideways escape.
            if t - o.seen > 0.08 and np.linalg.norm(start - o.xy) < 0.67 + o.radius:
                return True
            # Closest distance between the planned swept segment and the
            # obstacle's predicted motion, also guarding its last observation.
            for origin, shift in ((o.xy, np.zeros(2)), (o.at(t), o.velocity * horizon)):
                delta = start - origin
                step = end - start - shift
                f = np.clip(-delta @ step / max(1e-8, step @ step), 0.0, 1.0)
                if np.linalg.norm(delta + f * step) < 0.38 + o.envelope(t) + 0.09:
                    return True
        return False

    def stop_conflict(self, position, stamp, before_stop=0.0):
        # A sweep ending at zero speed still needs a clear stopping place.
        return self.blocked(position, position, stamp, before_stop + self.handoff)


class Controller:
    def __init__(self, v, engine, grid, trial_speed=0.0, trial_braking=0.0, brake_speed=0.0):
        self.brake_speed = brake_test_limit(brake_speed, trial_speed)
        self.brake_result = None
        self.trial_speed = formation.limit(trial_speed)
        self.braking = (
            formation.brake_limit(self.trial_speed, trial_braking, v.braking)
            if self.trial_speed
            else v.braking
        )
        self.v, self.engine, self.grid = v, engine, grid
        self.watch = Watch(grid, v)
        self.view = NearView(grid, v)
        # Trial mode uses a near band and a second full-width band.
        self.far_view = None
        if self.trial_speed or self.brake_speed:
            # The mounted MID360 has a blind side. Require the centre
            # band nearby and the full vehicle width at the braking horizon.
            if self.trial_speed:
                self.view.shoulder_bins = 2
            radius = 3.0
            self.far_view = NearView(grid, v)
            self.far_view.radius = radius
            self.far_view.bins = 144
            self.far_view.clear = np.zeros(144, bool)
            self.far_view.step = math.tau / self.far_view.bins
            self.far_view.shoulder_bins = math.ceil(math.asin(0.38 / radius) / self.far_view.step)
        self.history = deque(maxlen=10)
        self.reference = None
        self.pose = None
        self.stop("等待定位")

    def stop(self, note, unlock=True):
        self.note = note
        self.run = self.course = self.profile = None
        self.goal = None
        self.path = np.empty((0, 2))
        self.command = np.zeros(2)
        self.token = ""
        self.wait_since = None
        self.arrived = None
        if unlock:
            self.reference = None
            self.history.clear()

    def still(self):
        if len(self.history) < 5 or self.history[-1].stamp - self.history[0].stamp < 0.48:
            return False
        return all(
            np.linalg.norm(p.xy - self.pose.xy) < 0.023
            and abs(wrap(p.heading - self.pose.heading)) < 0.008
            and abs(wrap(p.turret - self.pose.turret)) < 0.008
            for p in self.history
        )

    def lock(self):
        if self.reference is not None or self.pose is None or not self.still():
            raise ValueError("请手动对齐，停稳约一秒后再锁定")
        self.reference = (self.pose.heading, self.pose.turret)
        self.note = "朝向已锁定，请在地图点选目标"

    def route(self):
        result = self.engine.route(
            self.pose.xy, self.goal, self.reference[0], self.watch.obstacles(self.pose.stamp)
        )
        self.last_plan = self.pose.stamp
        self.path = result["path"]
        self.level = result["level"]
        self.index = 0
        self.command[:] = 0.0
        if not len(self.path):
            return result["error"] or "NO_CONNECTION"
        return ""

    def course_warning(self, course):
        """Compare every route tangent against observed sectors, in map coordinates."""
        axis = math.atan2(*course.outside[0][::-1])
        delta = math.remainder(self.reference[0] - axis, math.pi / 2)
        if abs(delta) > math.radians(self.v.yaw_limit_deg):
            return "车身须与场地横线平行或垂直，手动调正后重新锁向"
        dx, dy = np.diff(course.path, axis=0).T
        required = np.unique(
            np.rint(np.arctan2(dy, dx) / self.view.step).astype(int) % self.view.bins
        )
        mask = self.view.clear
        if mask[required].all():
            return ""
        for n in (self.view.bins // 4, self.view.bins // 2):
            for k in (n, -n):
                if mask[(required - k) % self.view.bins].all():
                    turn = "逆时针" if k > 0 else "顺时针"
                    return f"必经方向有盲区。发车前手动{turn}调整约 {5*n}° 后重新锁向复核"
        return "必经方向有盲区，请检查低处回波和遮挡，向下倾斜侧朝终点排"

    def accept(self, goal, token, *, marks=None, radius=None):
        if self.reference is None or not self.still() or self.goal is not None:
            raise ValueError("请先停车并锁定朝向，或取消当前任务")
        goal = np.array(goal, dtype=float)
        if (
            goal.shape != (2,)
            or not np.isfinite(goal).all()
            or (np.abs(goal) > 60).any()
            or not self.grid.valid(goal)
        ):
            raise ValueError("目标不在已确认的可通行区域")
        if token and self.watch.stop_conflict(self.pose.xy, self.pose.stamp):
            self.note = "交接停车位受阻，请确认周围安全后重新选点"
            return False
        if self.brake_speed:
            if marks is not None:
                raise ValueError("标定仅允许单点直线")
            self.run = brake.Run(self, goal)
            self.path = self.run.path
            self.goal = self.path[-1].copy()
            self.index = 0
            self.token = token
            self.note = "已检查直线，车将提前刹停"
            return True
        if self.trial_speed and marks is None:
            raise ValueError("完整形态测评仅允许六点绕行")
        if marks is not None:
            profile = None
            if self.trial_speed:

                def clear(a, b):
                    return (
                        self.grid.valid(b)
                        and self.grid.slope[tuple(self.grid.index(b)[::-1])] <= 0.05
                        and self.engine.clear(a, b, self.reference[0])
                    )

                profile = formation.plan(
                    marks,
                    radius,
                    self.pose.xy,
                    self.v.static_margin,
                    self.trial_speed,
                    self.braking,
                    clear,
                )
                course = profile.course
                warning = self.course_warning(course)
                if token and warning:
                    raise ValueError(warning)
            else:
                course = slalom.build(marks, radius, self.pose.xy, self.v.static_margin)
            if np.linalg.norm(course.path[-1] - goal) > 0.001:
                raise ValueError("终点不一致，请重选")
            if not profile:
                for i, (a, b) in enumerate(zip(course.path, course.path[1:])):
                    if not self.grid.valid(b) or not self.engine.clear(a, b, self.reference[0]):
                        raise ValueError(
                            f"绕行路线受阻，检查第 {1+sum(i >= j for j in course.apex)} 段的地图净空"
                        )
            self.profile = profile
            self.goal = goal
            self.course = course
            self.path = course.path
            self.index = self.passed = 0
            self.started = self.last_plan = self.pose.stamp
            self.level = True
            err = ""
        else:
            self.goal = goal
            err = self.route()
        if err:
            self.stop("没有找到整车可通过的路线 · " + err, False)
            return False
        self.best_remaining = math.inf
        self.progress_at = self.pose.stamp
        self.token = token
        self.note = "路径已生成"
        return True

    def update(self, pose, points, age=0.0):
        self.age = age
        self.pose = pose
        prev = self.history[-1] if self.history else None
        dt = pose.stamp - prev.stamp if prev else 0.0
        if prev and not 0.025 <= dt < self.v.frame_timeout:
            self.stop("定位帧不连续，已解锁")
        self.history.append(pose)
        self.view.update(points, pose)
        if self.far_view:
            self.far_view.update(points, pose)
            self.view.clear &= self.far_view.clear[::2]
        self.watch.update(points, pose)
        if self.reference is None:
            return
        limit = math.radians(self.v.yaw_limit_deg)
        if (
            abs(wrap(pose.heading - self.reference[0])) > limit
            or abs(wrap(pose.turret - self.reference[1])) > limit
        ):
            self.stop("底盘或云台偏航超限，需手动重新对齐")
            return
        if self.goal is None:
            return
        if (
            not prev
            or np.linalg.norm(pose.xy - prev.xy)
            > (self.brake_speed or self.trial_speed or self.v.max_speed) * dt * 1.75 + 0.025
        ):
            self.stop("实测位移异常，任务已取消")
            return
        if self.run:
            return self.run.step(self, dt)
        self.follow(dt)

    @property
    def parked_trial(self):
        return self.profile is not None and self.arrived is not None

    def wait(self, reason):
        if self.profile:
            self.stop("测评中止 · " + reason)
            return
        self.command[:] = 0.0
        self.arrived = None
        self.note = reason
        t = self.pose.stamp
        if self.wait_since is None:
            self.wait_since = t
        if t - self.wait_since > 7.0:
            self.stop("持续受阻，已取消目标", False)
        elif self.course is None and t - self.last_plan > 0.55:
            self.route()

    def lookahead(self):
        p = self.pose.xy
        look = self.index
        while look + 1 < len(self.path) and np.linalg.norm(self.path[look] - p) < 0.24:
            look += 1
        while look > self.index and not self.engine.clear(p, self.path[look], self.reference[0]):
            look -= 1
        return look

    def follow(self, dt):
        p, t = self.pose.xy, self.pose.stamp
        distance = np.linalg.norm(p - self.goal)
        v = self.v
        lag = v.frame_timeout + 0.08
        top = self.trial_speed or v.max_speed
        braking = self.braking
        stopping_time = lag + top / braking
        stopping_distance = top * (lag + 0.5 * top / braking)
        if self.course and not self.course.clear(p, p):
            self.stop("标志物余量不足，已停止")
            return
        inside = distance < v.goal_tolerance and (not self.course or self.passed == 4)
        if distance <= stopping_distance + v.goal_tolerance + top * dt:
            # Re-evaluate both the requested and the measured stopping place
            # throughout the dwell. A wait must restart the dwell from zero.
            if self.watch.stop_conflict(self.goal, t, 0.0 if inside else stopping_time) or (
                inside and self.watch.stop_conflict(p, t)
            ):
                self.wait("停车位有冲突，等待旁车离开")
                return
        if self.parked_trial and not inside:
            self.stop("停稳前滑出终点范围，测评中止")
            return
        if inside and (
            not self.profile
            or (self.profile.epoch is not None and t - self.profile.epoch >= self.profile.duration)
        ):
            self.command[:] = 0.0
            if self.arrived is None:
                self.arrived = t
            self.note = "已进入目标范围，正在确认停稳"
            if t - self.arrived > 0.45 and self.still():
                note = (
                    f"绕行完成 4/4 · 用时 {t-self.started:.2f} s（含停稳）"
                    if self.course
                    else "已到达，可继续选点"
                )
                self.stop(note, False)
            elif t - self.arrived > 3.0:
                self.stop("停车未确认，请检查底盘")
            return
        self.arrived = None
        if self.wait_since is not None and self.watch.stop_conflict(p, t):
            self.wait("重新起步前等待交叉车流通过")
            return
        if not len(self.path):
            self.wait("路线被占用，停车等待重新规划")
            return
        # Do not match a later leg when the serpentine folds back on itself.
        end = self.index + 16 if self.course else len(self.path)
        distances = np.linalg.norm(self.path[self.index : end] - p, axis=1)
        nearest = int(np.argmin(distances))
        if distances[nearest] > 0.17:
            self.stop("偏离规划路径，已取消目标")
            return
        self.index += nearest
        if self.course and self.passed < 4:
            k = self.passed
            i = self.course.apex[k]
            if (
                abs(self.index - i) <= 3
                and np.linalg.norm(p - self.path[i]) < 0.15
                and (p - self.course.posts[k]) @ self.course.outside[k] >= self.course.keepout
            ):
                self.passed += 1
            elif self.index > i + 3:
                self.stop(f"未确认从标志物 {k+1} 外侧绕过，已停止")
                return
        look = self.lookahead()
        target = self.path[look]
        delta = target - p
        length = np.linalg.norm(delta)
        if (length < 0.007 and not self.profile) or not self.engine.clear(
            p, target, self.reference[0]
        ):
            self.wait("前方不可通行，停车重新规划")
            return
        if self.course and not self.course.clear(p, target):
            self.stop("前视路径过近，已停止")
            return
        if self.watch.blocked(p, target, t):
            self.wait("近场有障碍，停车等待或绕行")
            return
        # Time-trial feed-forward need not point to the nearest lookahead.
        # Check its actual velocity below, not a chord the car never follows.
        if not self.profile and length > 0.001 and not self.view.covers(delta):
            self.stop("行进方向低处视野不足，已解锁。请手动换向")
            return
        remaining = length + np.linalg.norm(np.diff(self.path[look:], axis=0), axis=1).sum()
        if self.wait_since is not None or remaining < self.best_remaining - 0.025:
            self.best_remaining = remaining
            self.progress_at = t
        if t - self.progress_at > 3.0:
            self.stop("未检测到有效行驶进展，已解除控制")
            return
        self.wait_since = None
        if self.profile:
            # A turn command can precede the actual chassis response. Check
            # the current velocity separately from the next requested vector.
            measured = (p - self.history[-2].xy) / dt
            actual = np.linalg.norm(measured)
            coast = p + measured * (lag + 0.5 * actual / braking)
            if actual > 0.50 and not self.view.covers(measured):
                self.stop(
                    f"实测平移方向 {math.degrees(math.atan2(measured[1],measured[0])):.1f}° 低处视野不足"
                )
                return
            if actual > 0.08 and (
                not self.course.clear(p, coast)
                or not self.engine.clear(p, coast, self.reference[0])
                or self.watch.blocked(p, coast, t, lag + actual / braking)
                or self.watch.stop_conflict(coast, t, lag + actual / braking)
            ):
                self.stop("实测运动方向制动净空不足，已停车")
                return
            request = self.profile.command(self.pose, dt, self.age)
            self.command = self.profile.visible_velocity(request, self.view)
            if self.command is None:
                self.stop("测评轨迹进入低处盲区，停车解锁")
                return
        else:
            top = v.max_speed
            ij = self.grid.index(p)
            if self.grid.slope[ij[1], ij[0]] > 0.05:
                top *= 0.58
            # Reserve latency and braking distance even when the next frame is lost.
            vmax = math.sqrt((v.braking * lag) ** 2 + 2 * v.braking * length) - v.braking * lag
            desired = delta * (min(top, 1.35 * distance, vmax) / length)
            change = desired - self.command
            self.command += change * min(
                1.0, v.acceleration * dt / max(1e-8, np.linalg.norm(change))
            )
        speed = np.linalg.norm(self.command)
        if speed > 0.001 and not self.view.covers(self.command):
            self.stop("平移方向低处视野不足，已解锁。请手动换向")
            return
        drift = self.command * (lag + 0.5 * speed / braking)
        brake_time = lag + speed / braking
        if (
            (self.course is not None and not self.course.clear(p, p + drift))
            or not self.engine.clear(p, p + drift, self.reference[0])
            or self.watch.blocked(p, p + drift, t, brake_time)
            or self.watch.stop_conflict(p + drift, t, brake_time)
        ):
            self.wait("制动距离不足，已停车")
            return
        self.note = "固定朝向行驶中" if self.level else "跨高度路线行驶中"
        if self.course:
            self.note = f"已绕过 {self.passed}/4 · {t-self.started:.1f} s"

    def output(self):
        # Same convention as the real fake_vel_transform. Zero rotational DOFs.
        return rz(-self.pose.turret)[:2, :2] @ self.command
