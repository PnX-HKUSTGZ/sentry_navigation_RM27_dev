"""CPU scan-to-submap odometry for the frozen v2 instantaneous MID360 scans.

Track the yaw pivot at axle height. Gravity defines up. The initial heading
of the head defines +x.
No field dimensions, nominal map, commanded velocity or odometry are inputs.
"""
from collections import deque
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

AXLE = .081
MOUNT = Rotation.from_euler("x", -math.pi/6).as_matrix()
LEVER = np.array([0., .126, .130])


def voxel_ids(points, pitch):
    # Pack three signed metric voxel indices. Avoid collisions between axes.
    a = np.floor(points/pitch).astype(np.int64) + 2**20
    if a.min() < 0 or a.max() >= 2**21:
        raise ValueError("voxel coordinates out of bounds")
    return (a[:, 0] << 42) | (a[:, 1] << 21) | a[:, 2]


def sample(points, pitch, limit):
    indices = np.unique(voxel_ids(points, pitch), return_index=True)[1]
    if len(indices) > limit:
        indices = indices[np.linspace(0, len(indices)-1, limit, dtype=int)]
    return points[indices]


def planes(points):
    # Estimate a tangent plane only on coherent patches, not across depth jumps.
    p = sample(points, .067, 4200)
    dist, idx = cKDTree(p).query(p, k=9)
    delta = p[idx]
    delta -= delta.mean(axis=1, keepdims=True)
    eig, vectors = np.linalg.eigh(delta.transpose(0, 2, 1) @ delta)
    mask = (eig[:, 1] > .001) & (eig[:, 0] < .06*eig[:, 1]) & (dist[:, -1] < .55)
    return p[mask], vectors[mask, :, 0]


class TrackingError(RuntimeError):
    pass


class Mapper:
    def __init__(self):
        self.times, self.poses, self.clouds = [], [], []
        self.track = []
        self.gravity = []
        self.patches = deque(maxlen=18)
        self.velocity = np.zeros(3)
        self.last = None
        self.imu = deque(maxlen=700)
        self.pose = np.eye(4)
        self.pose[2, 3] = AXLE
        self.skipped = 0
        self.inliers = 0
        self.residual = 0.

    def push_imu(self, t, data):
        samples = self.imu
        if not np.isfinite(t) or not all(map(math.isfinite, data)):
            return
        if samples and t < samples[-1][0]-.5:
            raise TrackingError("sensor time reset, start a fresh map")
        if not samples or t > samples[-1][0]:
            samples.append((t, *data))

    def inertial(self, t):
        start = t-.36 if self.last is None else self.last
        # The old field mapper has no measured yaw encoder. Both sensors
        # rotate together. Estimate the pivot, never an unobservable chassis yaw.
        r, lever = MOUNT, LEVER
        imu = np.array([s for s in self.imu if start-.04 <= s[0] <= t+.04])
        if len(imu) < 3 or imu[0, 0] > start or imu[-1, 0] < t or np.diff(imu[:, 0]).max() > .032:
            return None
        if self.last is None:
            a = imu[:, 4:].mean(axis=0)
            if (np.linalg.norm(imu[:, 1:4], axis=1).max() > .12 or
                    abs(np.linalg.norm(a)-9.81) > .3 or np.linalg.norm(imu[:, 4:].std(axis=0)) > .65):
                return None
            up = r @ a / np.linalg.norm(a)
            if up[2] < .8:
                return None
            rot = Rotation.from_quat([up[1], -up[0], 0., 1+up[2]]).as_matrix()
        else:
            ticks = np.r_[start, imu[(imu[:, 0] > start) & (imu[:, 0] < t), 0], t]
            omega = np.stack([np.interp(ticks, imu[:, 0], col) for col in imu[:, 1:4].T], axis=1)
            increments = .5*(omega[:-1]+omega[1:]) * np.diff(ticks)[:, None]
            rot = self.pose[:3, :3] @ r
            for mat in Rotation.from_rotvec(increments).as_matrix():
                rot = rot @ mat
            rot = rot @ r.T
        return rot, r, lever

    def observe_gravity(self, t, mount_rotation):
        # A stationary accelerometer measures world up. Compare it to the
        # tracked orientation, including on sloping ground; do not assume
        # that the chassis is level. Avoid braking and centripetal acceleration.
        if np.linalg.norm(self.velocity) > .025:
            return
        samples = np.array([s for s in self.imu if t-.36 <= s[0] <= t])
        if (len(samples) < 50 or samples[0, 0] > t-.34 or
                np.linalg.norm(samples[:, 1:4], axis=1).max() > .06):
            return
        accel = samples[:, 4:]
        up = self.pose[:3, :3] @ mount_rotation @ accel.mean(axis=0)
        if abs(np.linalg.norm(up)-9.81) > .12 or np.linalg.norm(accel.std(axis=0)) > .38:
            return
        up /= np.linalg.norm(up)
        if up[2] >= .996:
            self.gravity.append((t, up[1], -up[0]))

    def register(self, cloud, pose):
        p = sample(cloud, .087, 2400)
        predicted = pose.copy()
        for iteration in range(7):
            d = p @ pose[:3, :3].T
            x = d + pose[:3, 3]
            dist, idx = self.tree.query(x, distance_upper_bound=.26 if iteration < 2 else .15)
            k = np.flatnonzero(np.isfinite(dist))
            if len(k) < 100:
                return False
            normals = self.normals[idx[k]]
            residual = np.einsum('ij,ij->i', normals, x[k]-self.tree.data[idx[k]])
            weight = 1/(1+(residual/(.07 if iteration < 2 else .025))**2 + (dist[k]/.11)**2)
            j = np.column_stack((normals, np.cross(d[k], normals)))
            h = (j.T*weight) @ j
            # Regularize poorly observed axes about the IMU/velocity prediction.
            prior = np.array([1., 1., 1., 65., 65., 35.])
            correction = np.r_[predicted[:3, 3]-pose[:3, 3],
                               Rotation.from_matrix(predicted[:3, :3] @ pose[:3, :3].T).as_rotvec()]
            step = np.linalg.solve(h+np.diag(prior), prior*correction - j.T @ (weight*residual))
            pose[:3, 3] += step[:3]
            pose[:3, :3] = Rotation.from_rotvec(step[3:]).as_matrix() @ pose[:3, :3]
            if iteration >= 2 and np.linalg.norm(step) < .00012:
                break
        good = abs(residual) < .055
        self.inliers = int(good.sum())
        self.residual = float(np.sqrt(np.mean(residual[good]**2))) if self.inliers else 1.
        return (self.inliers >= max(110, .18*len(p)) and self.residual < .030 and
                np.linalg.eigvalsh(h[:3, :3])[0] > 1. and
                np.linalg.norm(pose[:3, 3]-predicted[:3, 3]) < .25 and
                np.linalg.norm(pose[:3, :3]-predicted[:3, :3]) < .14)

    def scan(self, t, raw):
        if self.last is not None:
            if t <= self.last:
                return False
            if t-self.last > .52:
                raise TrackingError(f"lost track at {t:.2f}, last valid scan {self.last:.2f}")
        initial = self.inertial(t)
        if initial is None or len(raw) < 400:
            self.skipped += 1
            return False
        rot, r, lever = initial
        # Keep the blind region around the chassis out of the surface map.
        cloud = raw @ r.T + lever
        cloud = cloud[cloud[:, 0]**2 + cloud[:, 1]**2 > .415**2]
        if len(cloud) < 400:
            return False
        candidate = self.pose.copy()
        candidate[:3, :3] = rot
        if self.last is not None:
            dt = t-self.last
            candidate[:3, 3] += self.velocity*dt
            if not self.register(cloud, candidate):
                self.skipped += 1
                return False
            self.velocity = .26*self.velocity+.74*(candidate[:3, 3]-self.pose[:3, 3])/dt
        self.local_scan = cloud
        self.pose = candidate
        self.last = t
        self.observe_gravity(t, r)
        self.track.append((t, *candidate[:3, 3], math.atan2(candidate[1, 0], candidate[0, 0])))
        if not self.poses or (np.linalg.norm(self.poses[-1][:3, 3]-candidate[:3, 3]) >= .21 or
                               np.linalg.norm(self.poses[-1][:3, :3]-candidate[:3, :3]) >= .39 or
                               t-self.times[-1] > 1.6):
            if len(self.poses) >= 2000:
                raise TrackingError("keyframe budget reached")
            raw_key = sample(cloud, .032, 8500)
            p, n = planes(raw_key)
            if len(p) < 80:
                raise TrackingError("insufficient planar geometry")
            self.poses.append(candidate.copy())
            self.times.append(t)
            self.clouds.append(raw_key.astype(np.float32))
            self.patches.append((p @ candidate[:3, :3].T + candidate[:3, 3], n @ candidate[:3, :3].T))
            # Rebuild the rolling submap frequently. Sliding midpoint partitions
            # keep exact nearest-neighbour queries and avoid median selection.
            self.tree = cKDTree(np.vstack([pair[0] for pair in self.patches]), balanced_tree=False)
            self.normals = np.vstack([pair[1] for pair in self.patches])
        return True
