"""Bounded sensor-only survey file. All poses are navigation estimates in map."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def observations(path):
    """Yield (header, raw XYZ at the scan timestamp), without loading a bag."""
    with Path(path).open("rb") as f:
        if f.read(8) != b"RM27SV01":
            raise ValueError("Unexpected survey format")
        last = -1.0
        for _ in range(1350):
            header = f.read(12 * 8)
            if not header:
                return
            if len(header) != 12 * 8:
                raise ValueError("Truncated survey header")
            a = np.frombuffer(header, "<f8")
            if (
                len(a) != 12
                or not np.isfinite(a).all()
                or a[0] <= last
                or not 1 <= a[1] <= 5200
                or (int(a[1]) != a[1] or abs(np.linalg.norm(a[5:9]) - 1.0) > 0.001)
            ):
                raise ValueError("Invalid or unsorted survey frame")
            last = a[0]
            xyz = np.fromfile(f, "<f4", count=int(a[1]) * 3).reshape(-1, 3)
            if len(xyz) != int(a[1]) or not np.isfinite(xyz).all():
                raise ValueError("Truncated or invalid survey points")
            yield a, xyz
        if f.read(1):
            raise ValueError("Too many survey frames")


def extrinsics(headers):
    """Use measured joint yaw, never the controller target, to move the scanner."""
    base = Rotation.from_quat(headers[:, 5:9])
    turret = base * Rotation.from_euler("z", headers[:, 9])
    positions = headers[:, 2:5] + turret.apply([0.0, 0.126, 0.130])
    rotations = turret * Rotation.from_euler("x", -np.pi / 6)
    return positions, rotations.as_matrix()
