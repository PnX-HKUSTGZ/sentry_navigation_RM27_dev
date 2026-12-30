"""Geometric loop closure from overlapping, revisited stop-and-spin stations.

Input scans are already deskewed into the base frame. The frontend supplies
gravity-aligned poses. Fit only xyz and heading to preserve roll and pitch.
No route, known station position, map, commanded motion or clock is needed.
"""

from functools import lru_cache
import math

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from slam_frontend import voxel_ids


class Sweeps:
    """Same station segmentation in the live monitor and final batch solver."""
    def __init__(self):
        self.completed = []
        self.start = None
        self.end = 0

    def add(self, pos, yaw):
        if self.start is None or np.linalg.norm(pos - self.origin) >= .16:
            if self.qualified:
                self.completed.append(self.current())
            self.origin = pos.copy()
            self.start = self.end
            self.turn = self.low = self.high = 0.
        else:
            self.turn += math.remainder(yaw - self.last_yaw, 2 * math.pi)
            self.low = min(self.low, self.turn)
            self.high = max(self.high, self.turn)
        self.last_yaw = yaw
        self.end += 1

    @property
    def qualified(self):
        return self.start is not None and self.end - self.start >= 5 and self.high - self.low >= .75 * math.pi

    def current(self):
        return dict(start=self.start, stop=self.end, anchor=(self.start + self.end)//2,
                    yaw_span_rad=self.high - self.low)

    def stations(self):
        return self.completed + ([self.current()] if self.qualified else [])


def _stations(xyz, heading):
    groups = Sweeps()
    for pos, yaw in zip(xyz, heading):
        groups.add(pos, yaw)
    yield from groups.stations()


def revisits(xyz, stations, j):
    """Nearby matching is allowed only after a substantial departure."""
    nearby = []
    for a, station in enumerate(stations):
        i = station["anchor"]
        gap = np.linalg.norm(xyz[i] - xyz[j])
        if i >= j or gap > 1.25 or abs(xyz[i, 2] - xyz[j, 2]) > .30:
            continue
        excursion = np.linalg.norm(xyz[i:j] - xyz[i], axis=1).max()
        if excursion > max(1.25, gap + .85):
            nearby.append((float(gap), a, i))
    return sorted(nearby)[:2]


def _submap(poses, clouds, station):
    """One centroid per voxel, then fit local planes. Bound dwell time and density."""
    a, b = station["start"], station["stop"]
    parts = []
    for i in np.linspace(a, b - 1, min(32, b - a), dtype=int):
        p = clouds[i][::max(1, (len(clouds[i]) + 5999) // 6000)]
        parts.append(p @ poses[i, :3, :3].T + poses[i, :3, 3])
    points = np.vstack(parts)
    _, ids = np.unique(voxel_ids(points, .065), return_inverse=True)
    ids = ids.ravel()
    vox = np.column_stack([np.bincount(ids, col) for col in points.T]) / np.bincount(ids)[:, None]
    if len(vox) < 160:
        return None
    tree = cKDTree(vox)
    # Bound the neighbourhood tensor even for long stops next to dense walls.
    normals = np.empty_like(vox)
    keep = np.zeros(len(vox), bool)
    for a in range(0, len(vox), 8192):
        block = slice(a, a+8192)
        dist, ix = tree.query(vox[block], k=10)
        centered = vox[ix]
        centered -= centered.mean(axis=1, keepdims=True)
        eig, vec = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
        # Exclude discontinuities, isolated edges and unstable lines.
        keep[block] = (dist[:, -1] < .38) & (eig[:, 0] < .1 * eig[:, 1]) & (eig[:, 1] > .003)
        normals[block] = vec[:, :, 0]
    if keep.sum() < 140:
        return None
    return cKDTree(vox[keep]), normals[keep]


def _fit(target, source, pivot):
    """Point-to-plane ICP around the station, initialized at the odometry estimate."""
    tree, normal = target
    src = source[0].data
    sample = np.linspace(0, len(src) - 1, min(len(src), 7000), dtype=int)
    points, directions = src[sample] - pivot, source[1][sample]
    correction = np.zeros(4)
    for iteration in range(15):
        coarse = iteration < 5
        rad = .42 if coarse else .15
        rot = Rotation.from_euler("z", correction[3]).as_matrix()
        rotated = points @ rot.T
        xyz = rotated + pivot + correction[:3]
        dist, ix = tree.query(xyz, distance_upper_bound=rad)
        valid = np.isfinite(dist)
        ref = ix[valid]
        n = normal[ref]
        agreement = np.abs(np.einsum("ij,ij->i", directions[valid] @ rot.T, n))
        error = np.einsum("ij,ij->i", xyz[valid] - tree.data[ref], n)
        weight = agreement**4 / (1 + (error / (.085 if coarse else .022))**2)
        yaw = rotated[valid, 0] * n[:, 1] - rotated[valid, 1] * n[:, 0]
        jac = np.column_stack([n, yaw])
        lhs = jac.T @ (weight[:, None] * jac)
        # Floor-only or parallel-wall views leave some translations unconstrained.
        if weight.sum() < 100 or np.linalg.eigvalsh(lhs)[0] < .004 * weight.sum():
            return None
        delta = np.linalg.solve(lhs, -jac.T @ (weight * error))
        inliers = (np.abs(error) < .043) & (agreement > .93) & (dist[valid] < .115)
        if not coarse and np.linalg.norm(delta) < .00025:
            break
        correction += delta
    count = int(inliers.sum())
    overlap = count / len(points)
    if count < 125 or overlap < .45 or np.linalg.norm(delta) > .004:
        return None
    # Large common ground patches can hide a mismatch in the actual structures.
    walls = np.abs(directions[:, 2]) < .55
    wall_hits = int((inliers & walls[valid]).sum())
    if wall_hits < max(35, .25 * walls.sum()):
        return None
    rmse = np.sqrt(np.mean(error[inliers]**2))
    if rmse > .020:
        return None
    return correction, overlap, float(rmse)


def _measure(first, second, left, right):
    """Check consistency in both directions. Never force station centres together."""
    if left is None or right is None:
        return None, "insufficient_geometry"
    pivot = (first + second) / 2
    fwd = _fit(left, right, pivot)
    rev = _fit(right, left, pivot)
    if fwd is None or rev is None:
        return None, "weak_match"
    f, r = fwd[0], rev[0]
    inverse = -Rotation.from_euler("z", -r[3]).apply(r[:3])
    if np.linalg.norm(f[:3] - inverse) > .025 or abs(f[3] + r[3]) > .007:
        return None, "inconsistent_match"
    yaw = (f[3] - r[3]) / 2
    shift = (f[:3] + inverse) / 2 + Rotation.from_euler("z", yaw).apply(second - pivot) + pivot - second
    if np.linalg.norm(shift) > .34 or abs(yaw) > .075:
        return None, "outside_odometry_gate"
    # Repeated hits on one plane are correlated. Tiny fitted offsets can
    # otherwise turn a vertical drift correction into a horizontal map warp.
    # Attenuate each component at half the local plane scatter, using a
    # representative horizontal scan radius to convert yaw to metres.
    scatter = max(fwd[2], rev[2])
    radius = max(.5, float(np.median(np.linalg.norm(left[0].data[:, :2]-pivot[:2], axis=1))))
    observed = np.r_[shift, yaw]
    power = np.square([np.linalg.norm(shift[:2]), shift[2], yaw*radius])
    gain = power / (power + max(scatter*.5, .0001)**2)
    delta = observed * gain[[0, 0, 1, 2]]
    return dict(delta=delta.tolist(), measured_delta=observed.tolist(), overlap=min(fwd[1], rev[1]),
                plane_rmse_m=scatter), None


def _solve(xyz, edges):
    """Sparse gravity-aligned pose graph. Anchor the first frame exactly.

    Variables are world position and heading corrections. For each edge i->j
    the observed displacement must rotate with i as its heading changes.
    """
    count = len(xyz)
    i = np.r_[np.arange(count - 1), [e["i"] for e in edges]]
    j = np.r_[np.arange(1, count), [e["j"] for e in edges]]
    loop = slice(count - 1, None)
    measurements = np.zeros((len(i), 4))
    measurements[loop] = [e["delta"] for e in edges]
    distance = xyz[j] - xyz[i]
    observation = distance + measurements[:, :3]
    # Trust odometry within stationary sweeps more than during translation.
    scale = np.clip(np.linalg.norm(distance, axis=1) / .22, .04, 1.5)**.5
    sigma = scale[:, None] * [.009, .009, .005, .0015]
    sigma[loop] = [.006, .006, .005, .0015]
    rows = np.arange(4 * len(i)).reshape(-1, 4)
    cols = np.r_[4 * j[:, None] + np.arange(4), 4 * i[:, None] + np.arange(4)]
    corrections = np.zeros((count, 4))
    for iteration in range(8):
        rotated = Rotation.from_euler("z", corrections[i, 3]).apply(observation)
        residual = corrections[j] - corrections[i]
        residual[:, :3] += distance - rotated
        residual[:, 3] -= measurements[:, 3]
        # Huber IRLS on each loop residual, after one unweighted initialization.
        weight = 1. / sigma
        if iteration:
            norm = np.linalg.norm((residual * weight)[loop], axis=1)
            weight[loop] *= np.minimum(1., 3. / np.maximum(1.e-9, norm))[:, None]**.5
        jac = sparse.csr_matrix((
            np.r_[weight.ravel(), -weight.ravel(), weight[:, 0] * rotated[:, 1],
                  -weight[:, 1] * rotated[:, 0]],
            (np.r_[rows.ravel(), rows.ravel(), rows[:, 0], rows[:, 1]],
             np.r_[cols.ravel(), 4*i+3, 4*i+3])),
            shape=(4 * len(i), 4 * count))[:, 4:]
        step = spsolve(jac.T @ jac, -jac.T @ (residual * weight).ravel()).reshape(-1, 4)
        corrections[1:] += step
        if not np.isfinite(step).all():
            raise ValueError("Non-finite loop correction")
        if np.max(np.abs(step)) < 1.e-7:
            break
    rotated = Rotation.from_euler("z", corrections[i[loop], 3]).apply(observation[loop])
    error = corrections[j[loop]] - corrections[i[loop]]
    error[:, :3] += distance[loop] - rotated
    error[:, 3] -= measurements[loop, 3]
    return corrections, error


def optimize(poses, clouds, *, cache=None):
    """Return corrected poses and JSON-safe loop diagnostics; leave inputs untouched."""
    result = np.array(poses, dtype=float, copy=True)
    if result.shape != (len(clouds), 4, 4) or not np.isfinite(result).all():
        raise ValueError("Expected a finite 4x4 base pose per keyframe")
    xyz = result[:, :3, 3]
    stations = list(_stations(xyz, np.arctan2(result[:, 1, 0], result[:, 0, 0])))
    report = dict(stations=stations, candidates=0, accepted=0, loops=[], rejected={},
                  max_shift_m=0., max_yaw_rad=0.)

    @lru_cache(maxsize=5)
    def submap(k):
        return _submap(result, clouds, stations[k])

    def measure(a, b, i, j):
        # The live worker owns an append-only cloud list. A completed pair
        # can be reused only if every aligned pose in both sweeps is identical.
        # New gravity anchors, extra returns or a changed grouping trigger a fit.
        if cache is None:
            return _measure(xyz[i], xyz[j], submap(a), submap(b))
        pair = (stations[a]["start"], stations[b]["start"])
        signature = tuple(result[s["start"]:s["stop"]].tobytes() for s in (stations[a], stations[b]))
        prior = cache.get(pair)
        frames = tuple(c for s in (stations[a], stations[b]) for c in clouds[s["start"]:s["stop"]])
        if prior and prior[0] == signature and all(x is y for x, y in zip(prior[1], frames)):
            return prior[2]
        outcome = _measure(xyz[i], xyz[j], submap(a), submap(b))
        if len(cache) >= 128 and pair not in cache:
            cache.pop(next(iter(cache)))
        cache[pair] = (signature, frames, outcome)
        return outcome

    def reject(reason):
        report["rejected"][reason] = report["rejected"].get(reason, 0) + 1

    for b, current in enumerate(stations):
        j = current["anchor"]
        for gap, a, i in revisits(xyz, stations[:b], j):
            report["candidates"] += 1
            match, reason = measure(a, b, i, j)
            if reason:
                reject(reason)
            else:
                report["loops"].append(dict(i=i, j=j, source=a+1, revisit=b+1,
                                                gap_before_m=float(gap), **match))
    submap.cache_clear()
    while report["loops"]:
        step, error = _solve(xyz, report["loops"])
        ratio = np.maximum(np.linalg.norm(error[:, :3], axis=1) / .040, np.abs(error[:, 3]) / .012)
        if ratio.max() <= 1.:
            result[:, :3, 3] += step[:, :3]
            result[:, :3, :3] = Rotation.from_euler("z", step[:, 3]).as_matrix() @ result[:, :3, :3]
            report["max_shift_m"] = float(np.linalg.norm(step[:, :3], axis=1).max())
            report["max_yaw_rad"] = float(np.abs(step[:, 3]).max())
            for edge, remaining in zip(report["loops"], error):
                edge["graph_residual_m"] = float(np.linalg.norm(remaining[:3]))
                edge["graph_residual_rad"] = float(remaining[3])
                edge["gap_after_m"] = float(np.linalg.norm(xyz[edge["j"]] - xyz[edge["i"]]))
            break
        report["loops"].pop(int(np.argmax(ratio)))
        reject("graph_inconsistency")
    report["accepted"] = len(report["loops"])
    return result, report
