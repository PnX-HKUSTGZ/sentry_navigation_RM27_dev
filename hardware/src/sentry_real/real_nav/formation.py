"""Opt-in fixed-heading four-post time trial. No ROS or actuation interfaces."""

import numpy as np
from . import slalom
from .settings import trial_limit as limit


def brake_limit(speed, measured, default):
    """Only accept explicit braking data above the commissioning envelope."""
    if type(measured) not in (float, int) or not 0 <= measured <= 4:
        raise ValueError("请指定经实测的制动减速度，上限 4 m/s²")
    b = measured or default
    if speed and (speed * 0.38 + speed**2 / (2 * b) > 2.4 or b < 0.05):
        raise ValueError("测评制动距离过长，请降低限速或核对实测制动参数")
    return b


class Profile:
    """Arc length speed planning with lateral and longitudinal acceleration limits."""

    def __init__(self, course, top, braking, clear):
        self.course = course
        self.top = top
        self.path = course.path
        segments = np.diff(self.path, axis=0)
        ds = np.linalg.norm(segments, axis=1)
        angle = np.unwrap(np.arctan2(segments[:, 1], segments[:, 0]))
        k = np.abs(np.diff(angle)) / ((ds[1:] + ds[:-1]) * 0.5)
        curvature = np.maximum(np.r_[0, k, 0], 1e-6)
        # Constrain the whole turn, including transitions at arc tangencies.
        curvature = np.maximum.reduce([np.roll(curvature, i) for i in range(-2, 3)])
        speed = np.minimum(top, np.sqrt(min(2.35, braking) / curvature))
        # Pre-brake before a wall even when the planned line curves away.
        # Check the tangent every ~12 cm, adding latency and tracking reserve.
        for i in range(0, len(ds), 3):
            cap = speed[i]
            direction = segments[i] / ds[i]
            while cap > 0.25:
                runout = cap * (0.55 + 0.5 * cap / braking) + 0.10
                if clear(self.path[i], self.path[i] + direction * runout):
                    break
                cap -= 0.15
            speed[i] = cap
        speed[0] = speed[-1] = 0.0
        for i, d in enumerate(ds):
            speed[i + 1] = min(speed[i + 1], np.sqrt(speed[i] ** 2 + 2 * min(3.8, braking) * d))
        for i in reversed(range(len(ds))):
            speed[i] = min(speed[i], np.sqrt(speed[i + 1] ** 2 + 2 * 0.83 * braking * ds[i]))
        self.ts = np.r_[0.0, np.cumsum(2 * ds / (speed[1:] + speed[:-1]))]
        self.duration = float(self.ts[-1])
        self.epoch = None
        self.last_error = None

    def visible_velocity(self, request, view):
        # A small lateral correction at a tangency must never drive into
        # the unobserved half-plane. Project onto a measured neighbouring ray.
        if np.linalg.norm(request) < 1e-5:
            return np.zeros(2)
        if view.covers(request):
            return request
        a = np.arctan2(request[1], request[0])
        angles = np.flatnonzero(view.clear) * view.step
        if not len(angles):
            return None
        i = np.argmax(np.cos(angles - a))
        if np.cos(angles[i] - a) < np.cos(np.deg2rad(15)):
            return None
        unit = np.array([np.cos(angles[i]), np.sin(angles[i])])
        return unit * (unit @ request)

    def ref(self, t):
        return np.array([np.interp(t, self.ts, p) for p in self.path.T])

    def command(self, pose, dt, age):
        if self.epoch is None:
            self.epoch = pose.stamp
        t = pose.stamp - self.epoch
        error = self.ref(t) - pose.xy
        de = (error - self.last_error) / dt if self.last_error is not None else np.zeros(2)
        self.last_error = error
        lead = 0.16 + max(age, 0.0)
        velocity = (
            (self.ref(t + lead + 0.05) - self.ref(t + lead - 0.05)) / 0.10 + 3.0 * error + 0.32 * de
        )
        return velocity * min(1.0, self.top / max(1e-8, np.linalg.norm(velocity)))


def plan(marks, radius, start, margin, top, braking, clear):
    candidates = []
    for extra in (0.192, 0.215, 0.245):
        course = slalom.build(marks, radius, start, margin, extra=extra, trial=True)
        candidates.append(Profile(course, top, braking, clear))
    for profile in sorted(candidates, key=lambda p: p.duration):
        if all(clear(a, b) for a, b in zip(profile.path, profile.path[1:])):
            return profile
    raise ValueError("四标测评弯道或直线净空不足，检查地图和标志物位置")
