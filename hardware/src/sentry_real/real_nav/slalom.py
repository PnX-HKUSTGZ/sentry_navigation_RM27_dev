"""Four outside turns in the map frame. No ROS or motor interfaces."""

from dataclasses import dataclass

import numpy as np


@dataclass
class Course:
    path: np.ndarray
    posts: np.ndarray
    outside: np.ndarray
    apex: list
    keepout: float
    length: float

    def clear(self, a, b):
        d = b - a
        u = np.clip((self.posts - a) @ d / max(d @ d, 1e-12), 0.0, 1.0)
        return bool(np.all(np.linalg.norm(self.posts - a - u[:, None] * d, axis=1) >= self.keepout))


def build(points, radius, start, margin, *, extra=0.12, trial=False):
    """Fit local axes to two columns. Click order sets handedness even on a rotated map."""
    xy = np.asarray(points, dtype=float)
    if xy.shape != (6, 2) or not np.isfinite(xy).all() or np.abs(xy).max() > 60:
        raise ValueError("依次点起点、四个标志物中心、终点")
    if type(radius) not in (float, int) or not 0.01 <= radius <= 0.40:
        raise ValueError("请设置标志物外接半径 1–40 cm")
    if np.linalg.norm(start - xy[0]) > 0.15:
        raise ValueError("请停车在起点中心 15 cm 内再预览")
    posts = xy[1:5]
    up = (posts[2:] - posts[:2]).mean(axis=0)
    if np.linalg.norm(up) < 0.5:
        raise ValueError("无法确定纵向，请检查选点顺序")
    up /= np.linalg.norm(up)
    right = np.array([up[1], -up[0]])
    if right @ (posts[0] - xy[0]) < 0:
        right *= -1
    spans = np.diff(xy, axis=0) @ right * np.array([1, -1, 1, -1, 1])
    steps = np.diff(xy, axis=0) @ up
    # Tolerances validate clicks, they are not official scoring tolerances.
    if np.any(abs(spans - 6) > 0.55) or np.any(abs(steps[1:-1] - 1) > 0.30) or min(steps) <= 0:
        raise ValueError("检查六点顺序和比例，横向约 6 m，相邻标志物纵向约 1 m")
    outside = np.array([right, -right, right, -right])
    keepout = 0.38 + radius + margin
    turn = keepout + extra
    path = [np.asarray(start, dtype=float)]
    apex = []

    def join(end):
        delta = end - path[-1]
        s = np.linspace(0.0, 1.0, int(np.ceil(np.linalg.norm(delta) / 0.04)) + 1)[1:, None]
        # Endpoint tangents parallel the horizontal legs of the course.
        w = s * s * (3 - 2 * s)
        if trial:
            # Short ramps at both ends, constant shallow transverse slope in between.
            a = 0.12
            w = np.where(
                s < a,
                s * s / (2 * a),
                np.where(s > 1 - a, 1 - a - (1 - s) ** 2 / (2 * a), s - a / 2),
            ) / (1 - a)
        path.extend(path[-1] + (s * (delta @ right)) * right + (w * (delta @ up)) * up)

    n = int(np.ceil(np.pi * turn / 0.08))
    angle = np.linspace(0.0, np.pi, 2 * n + 1)[1:, None]
    for post, side in zip(posts, outside):
        join(post - turn * up)
        apex.append(len(path) - 1 + n)
        path.extend(post + turn * (np.sin(angle) * side - np.cos(angle) * up))
    join(xy[-1])
    path = np.asarray(path)
    length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
    course = Course(path, posts, outside, apex, keepout, float(length))
    if np.min(np.linalg.norm(path[:, None] - posts, axis=2)) < keepout + 0.06:
        raise ValueError("标志物间距不足，请核对位置和半径")
    return course
