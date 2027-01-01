"""Single authorized straight run. Distances come from raw Point-LIO chassis poses."""

import math
import numpy as np
from scipy.optimize import least_squares
from .model import rz

AXES = ("X+", "Y+", "X-", "Y-")


def measure(samples, zero, speed):
    """Fit a constant-speed approach, then optional coast and constant deceleration."""
    t, x, y = np.asarray(samples, dtype=float).T
    t = t - zero
    if (
        not np.isfinite([t, x, y]).all()
        or len(t) < 12
        or np.min(np.diff(t)) < 0.04
        or np.max(np.diff(t)) > 0.155
        or t[-1] < 0.65
        or t[0] > -0.65
    ):
        raise ValueError("采样中断或记录不完整")
    if np.max(abs(y)) > 0.06 or np.min(np.diff(x)) < -0.012:
        raise ValueError("侧滑或反向移动")
    pre = (t >= -0.62) & (t < -0.005)
    if pre.sum() < 5 or t[pre][-1] < -0.13:
        raise ValueError("缺少匀速段")
    v, x0 = np.polyfit(t[pre], x[pre], 1)
    if abs(v - speed) > 0.10 * speed or np.max(abs(x[pre] - x0 - v * t[pre])) > 0.009:
        raise ValueError("未达到稳定实测速度")
    rest = t >= t[-1] - 0.5
    if np.ptp(x[rest]) > 0.008 or np.ptp(y[rest]) > 0.008:
        raise ValueError("未停稳")
    end = np.mean(x[rest])
    distance = end - x0
    if distance < -0.003 or np.max(x) > end + 0.01:
        raise ValueError("停车位置异常")
    after = t >= 0

    def residual(params):
        delay, duration = params
        u = np.clip(t[after] - delay, 0, duration)
        return x0 + v * (np.minimum(t[after], delay) + u - 0.5 * u * u / duration) - x[after]

    fit = least_squares(residual, [0.03, 0.3], bounds=([0, 0.001], [1.0, 5.0]))
    delay, duration = fit.x
    if np.max(abs(fit.fun)) > 0.018 or delay + duration > t[-1] - 0.4:
        raise ValueError("制动曲线异常，无法可靠拟合")
    resolved = duration >= 0.20 and np.sum((t > delay) & (t < delay + duration)) >= 2
    # Never subtract a guessed delay from stopping distance to rate the car.
    # Include 1 cm and half a scan of uncertainty, plus a 20% derating.
    d = max(0.0, distance)
    bound = 0.8 * (0.95 * v) ** 2 / (2 * (d + 0.01 + 0.05 * v))
    vel = np.diff(x) / np.diff(t)
    mid = (t[1:] + t[:-1]) / 2
    ramp = (vel > 0.1 * v) & (vel < 0.9 * v) & (mid < -0.6)
    accel = np.polyfit(mid[ramp], vel[ramp], 1)[0] if ramp.sum() >= 3 else None
    outside = np.flatnonzero(after & (abs(x - end) > 0.005))
    if len(outside) and outside[-1] >= len(t) - 1:
        raise ValueError("停车仍有漂移")
    settled = outside[-1] + 1 if len(outside) else np.flatnonzero(after)[0]
    return dict(
        speed_mps=float(v),
        distance_m=float(d),
        accel_mps2=accel,
        delay_s=float(delay) if resolved and delay >= 0.1 else None,
        brake_s=float(duration) if resolved else None,
        decel_mps2=float(v / duration) if resolved else None,
        effective_mps2=float(v * v / (2 * d)) if d >= 0.01 else None,
        conservative_mps2=float(bound),
        stop_s=float(t[settled]),
    )


def summary(rows):
    counts = {a: sum(row["axis"] == a for row in rows) for a in AXES}
    ratings = {}
    if len({r["target_mps"] for r in rows}) == 1:
        for axis in AXES:
            group = [r for r in rows if r["axis"] == axis]
            if len(group) < 3 or any(r["distance_m"] < 0.01 for r in group):
                continue
            low = min(r["conservative_mps2"] for r in group)
            if low >= 0.05:
                ratings[axis] = math.floor(min(low, 4.0) * 100) / 100
    return dict(
        counts=counts,
        directional_mps2=ratings,
        recommended_mps2=min(ratings.values()) if len(ratings) == 4 else None,
    )


class Run:
    def __init__(self, c, goal):
        if c.v.yaw_mount != "locked":
            raise ValueError("标定要求大 Yaw 固定在底盘零位")
        self.top = c.brake_speed
        self.start = c.pose.xy.copy()
        self.begin = c.pose.stamp
        delta = goal - self.start
        length = np.linalg.norm(delta)
        angle = math.atan2(delta[1], delta[0]) - c.reference[1]
        k = round(angle / (math.pi / 2))
        if abs(angle - k * math.pi / 2) > math.radians(5):
            raise ValueError("请沿车身 X 或 Y 轴选直线，偏差不超过 5°")
        self.axis = AXES[k % 4]
        self.unit = rz(c.reference[1] + k * math.pi / 2)[:2, 0]
        self.side = np.array([-self.unit[1], self.unit[0]])
        self.acc = min(0.32, c.v.acceleration)
        self.reserve = 0.35 + 0.45 * self.top + self.top**2 / (2 * min(0.4, c.v.braking))
        minimum = self.reserve + self.top**2 / (2 * self.acc) + 1.3 * self.top
        if not minimum <= length <= 12:
            raise ValueError(f"沿车轴选择 {math.ceil(minimum*10)/10:.1f} 至 12 m 的空旷直线")
        if self.reserve > 3:
            raise ValueError("标定制动余量超过远处视野，请降速")
        self.path = self.start + np.arange(0, length, 0.05)[:, None] * self.unit
        self.path = np.vstack([self.path, self.start + length * self.unit])
        for p in self.path:
            if not c.grid.valid(p) or c.grid.slope[tuple(c.grid.index(p)[::-1])] > 0.05:
                raise ValueError("标定直线必须全程为已确认平地")
        if not c.engine.clear(self.start, self.path[-1], c.reference[0]):
            raise ValueError("标定直线净空不足")
        self.samples = []
        self.first = None
        self.cruise = None
        self.request = None
        self.zero = None

    def sample(self, f, v):
        p = f.center(v)[:2]
        if self.first is None:
            self.first = p
            self.basis = f.r[:2, :2] @ rz(AXES.index(self.axis) * math.pi / 2)[:2, :2]
        self.samples.append([f.stamp, *((p - self.first) @ self.basis)])

    def step(self, c, dt):
        t, p = c.pose.stamp, c.pose.xy
        if dt > 0.155 or t - self.begin > 12 or abs((p - self.start) @ self.side) > 0.06:
            return c.stop("标定中止，扫描间断、偏离直线或超时")
        if self.request is not None:
            c.command[:] = 0
            c.note = "已请求零速，等待车身停稳"
            if self.zero is None:
                if t - self.request > 0.6:
                    c.stop("未收到独立速度出口的零速时间")
            elif t - self.zero > 4.5:
                return c.stop("标定无效，零速后未能确认停稳")
            elif t - self.zero > 0.75 and c.still():
                # The general lock tolerance is looser than metrology needs.
                recent = np.array([s[1:] for s in self.samples if t - s[0] <= 0.5])
                if np.max(np.ptp(recent, axis=0)) > 0.008:
                    return
                try:
                    row = measure(self.samples, self.zero, self.top)
                except ValueError as exc:
                    return c.stop("标定无效 · " + str(exc))
                row.update(
                    axis=self.axis, target_mps=self.top, zero_stamp=self.zero, samples=self.samples
                )
                c.brake_result = row
                c.stop(
                    f"{self.axis} 实速 {row['speed_mps']:.2f} m/s · 停距 {row['distance_m']*100:.1f} cm"
                )
            return
        measured = (p - c.history[-2].xy) / dt
        speed = np.linalg.norm(measured)
        if speed > self.top * 1.2 + 0.04 or measured @ self.unit < -0.05:
            return c.stop("标定中止，实速异常")
        if (self.path[-1] - p) @ self.unit < self.reserve or not c.view.covers(self.unit):
            return c.stop("标定中止，剩余距离或低处视野不足")
        checks = [(p + self.unit * self.reserve, self.top)]
        if speed > 0.08:
            if not c.view.covers(measured):
                return c.stop("实测速向低处视野不足")
            checks.append((p + measured * (0.45 + 0.5 * speed / min(c.v.braking, 0.4)), speed))
        for q, velocity in checks:
            horizon = 0.45 + velocity / min(c.v.braking, 0.4)
            if (
                not c.engine.clear(p, q, c.reference[0])
                or c.watch.blocked(p, q, t, horizon)
                or c.watch.stop_conflict(q, t, horizon)
            ):
                return c.stop("标定中止，停车净空受阻")
        target = min(self.top, np.linalg.norm(c.command) + self.acc * dt)
        if target >= self.top - 1e-6:
            if self.cruise is None:
                self.cruise = t
            if t - self.cruise >= 0.9:
                self.request = t
                c.command[:] = 0
                c.note = "标定制动中"
                return
        # Bound the lateral trim to five degrees. Never steer after zero.
        offset = (p - self.start) @ self.side
        trim = np.clip(-1.5 * offset, -0.087 * target, 0.087 * target)
        request = self.unit * math.sqrt(target**2 - trim**2) + self.side * trim
        drift = p + request * (0.45 + 0.5 * target / min(0.4, c.v.braking))
        if (
            not c.view.covers(request)
            or not c.engine.clear(p, drift, c.reference[0])
            or c.watch.blocked(p, drift, t, 0.45 + target / min(c.v.braking, 0.4))
            or c.watch.stop_conflict(drift, t, 0.45 + target / min(c.v.braking, 0.4))
        ):
            return c.stop("标定中止，指令方向净空或视野不足")
        c.command = request
        c.note = f"标定 {self.axis} · 指令 {target:.2f} m/s"
