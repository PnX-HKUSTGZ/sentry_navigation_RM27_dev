"""Deterministic sensor fixtures. Truth exists only here and in assertions."""

from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from real_nav.settings import Vehicle
from real_nav.model import Frame, rz
from real_nav.maps import Survey

ROOT = Path(__file__).resolve().parents[1]
V = Vehicle.load(ROOT / "src/sentry_real/config/vehicle.yaml")
DRIVER_R = Rotation.from_euler(
    "xyz", [V.calibration["driver_mount"][k] for k in ("roll", "pitch", "yaw")], degrees=True
).as_matrix()
BOXES = [
    (-4.75, -3.55, 4.51, 3.31, 2.20),
    (-2.85, 1.4, -1.93, 3.31, 1.3),
    (1.55, -3.55, 2.8, -2.36, 1.03),
    (0.8, 0.9, 1.3, 1.15, 1.56),
    (3.8, 1.35, 4.51, 2.3, 0.73),
    (-3.75, -1.6, -3.25, -0.4, 1.55),
]


def returns(center, seed, n=12000, boxes=BOXES, fov=None):
    rng = np.random.default_rng(seed)
    az = rng.uniform(-np.pi, np.pi, n) if fov is None else rng.uniform(*fov, n)
    el = rng.uniform(-0.63, 0.46, n)
    dx, dy, dz = np.cos(az), np.sin(az), np.tan(el)
    x, y, z = center
    t = np.where(dz < 0, -z / dz, 100.0)
    for a, b, c, d, h in boxes:
        tx0, tx1 = (a - x) / dx, (c - x) / dx
        ty0, ty1 = (b - y) / dy, (d - y) / dy
        near = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
        far = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
        dist = np.where(near > 0, near, far)
        valid = (far >= near) & (dist > 0) & (z + dist * dz < h)
        t = np.where(valid, np.minimum(dist, t), t)
    p = np.column_stack([dx, dy, dz]) * (t + rng.normal(0, 0.004, n))[:, None]
    norm = np.linalg.norm(p, axis=1)
    return (center + p[(norm > 0.6) & (norm < 11)]).astype(np.float32)


def frame(i, x=0.0, y=0.0, a=0.0, origin=(0, 0, 0), stamp=None, joint=0.0, extra=None, **kwargs):
    r = rz(a + joint)
    p = np.array([x, y, V.base_height]) + r @ V.imu_xyz
    lens = p + r @ V.calibration["lidar_to_imu_T"]
    pts = returns(lens, i, **kwargs)
    if extra is not None:
        pts = np.vstack([pts, extra])
    t = [origin[0], origin[1], 0.21]
    q = rz(-origin[2])
    return Frame(
        1000 + i * 0.1 if stamp is None else stamp,
        ("fixture", 1),
        i,
        q @ (p - t),
        q @ r,
        ((pts - t) @ q.T).astype(np.float32),
        joint,
    )


def make_map(path):
    survey = Survey(V)
    route = [(0, 0), (-2.3, 0), (-2.3, -2.0), (0, -2.0), (3.15, -1.0), (2.5, 2.0), (-1.0, 2.0), (0, 0)]
    i = 0
    for a, b in zip(route, route[1:]):
        for x, y in np.linspace(a, b, 10, endpoint=False):
            i += 1
            survey.add(frame(i, x, y, i * 0.23))
    return survey.save(path)


SLALOM = np.array([[-3., -2.], [3., -1.5], [-3., -.5], [3., .5], [-3., 1.5], [3., 2.]])
SLALOM_BOXES = [
    (-5.1, -3.6, 5.4, 3.8, 2.2),
    (-5.1, -1.8, -4.58, -.2, 1.6),
    (1., 3.1, 2., 3.8, 1.5),
    (4.6, -3.6, 5.4, -2.75, 1.3),
] + [(x-.065, y-.065, x+.065, y+.065, .46) for x,y in SLALOM[1:5]]


def slalom_map(path):
    survey = Survey(V)
    i = 0
    for j, y in enumerate(np.linspace(-2.55, 2.55, 6)):
        for x in np.linspace(-4., 4., 18)[::(-1)**j]:
            i += 1
            survey.add(frame(i, x, y, i*.19, boxes=SLALOM_BOXES))
    return survey.save(path)
