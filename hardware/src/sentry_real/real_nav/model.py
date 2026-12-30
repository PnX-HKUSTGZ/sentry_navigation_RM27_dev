"""Shared frame convention. Point-LIO reports camera_init <- IMU at scan time."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(rot):
    return math.atan2(rot[1, 0], rot[0, 0])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Frame:
    stamp: float
    identity: tuple
    seq: int
    p: np.ndarray
    r: np.ndarray
    points: np.ndarray
    joint: float = 0.0

    def center(self, v):
        return self.p - self.r @ v.imu_xyz

    @property
    def quat(self):
        return Rotation.from_matrix(self.r).as_quat()

    def scan(self, world_points=None):
        p = self.points if world_points is None else world_points
        return ((p - self.p) @ self.r).astype(np.float32)


@dataclass
class Pose:
    center: np.ndarray
    heading: float
    turret: float
    stamp: float
    laser: np.ndarray = None

    @property
    def xy(self):
        return self.center[:2]
