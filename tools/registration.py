"""Register a single lidar survey to the field drawing.

All coordinates entering this module are estimates in the navigation frame.
The field datum is observable only up to the accuracy of the drawing. A
half-turn of the arena constrains the centre but cannot identify a team.
"""

import numpy as np
from scipy import ndimage as nd
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from observations import extrinsics


def transform(clouds, translations, rotations):
    return [((p @ r.T) + t).astype(np.float32) for p, t, r in zip(clouds, translations, rotations)]


def cells(xyz, pitch):
    # Bounded field plus a margin, unique integer index for each voxel.
    v = np.floor(xyz / pitch).astype(np.int64)
    return (v[:, 2] * 4096 + v[:, 1]) * 4096 + v[:, 0]


def planes(xyz):
    key = cells(xyz, 0.090)
    _, inv = np.unique(key, return_inverse=True)
    centroids = np.column_stack([np.bincount(inv, p) for p in xyz.T]) / np.bincount(inv)[:, None]
    if len(centroids) < 10:
        raise ValueError("Not enough independent voxels to estimate surface normals")
    surface = np.empty((len(centroids), 4))
    tree = cKDTree(centroids)
    for start in range(0, len(centroids), 18000):
        section = centroids[start : start + 18000]
        distances, local = tree.query(section, k=10, workers=4)
        samples = centroids[local]
        samples -= samples.mean(axis=1, keepdims=True)
        eigen, axes = np.linalg.eigh(samples.transpose(0, 2, 1) @ samples)
        # Voxel corners and depth discontinuities are poor planes.
        quality = np.clip(1.0 - 5 * eigen[:, 0] / np.maximum(eigen[:, 1], 1.0e-9), 0.0, 1.0)
        quality[distances[:, -1] > 0.40] = 0.0
        surface[start : start + len(section)] = np.column_stack((axes[:, :, 0], quality))
    return tree, surface


def cross_fit(poses, scans, steps):
    """Cross-fit interleaved views so a frame never fits its own returns.

    Keep the coarse-map registration as a weak absolute anchor. Repeated views
    of distant walls correct local yaw and translation drift. No fixed pose,
    ideal PCD, evaluation telemetry or measured trajectory is read here.
    """
    original, mount = extrinsics(poses)
    rotation, position = mount.copy(), original.copy()
    sample = [scan[:: max(1, len(scan) // 1400)] for scan in scans]
    ids = np.arange(len(scans))
    for iteration in range(steps):
        points = transform(sample, position, rotation)
        shifts = np.zeros((len(scans), 6))
        for parity in range(2):
            probe = ids[parity::2]
            tree, surface = planes(np.vstack(points[1 - parity :: 2]))
            sizes = np.array([len(points[i]) for i in probe])
            offsets = np.cumsum(np.r_[0, sizes])
            subset = np.vstack([points[i] for i in probe])
            distance, nn = tree.query(subset, workers=4)
            normal = surface[nn, :3]
            residual = np.sum((subset - tree.data[nn]) * normal, 1)
            weight = (
                surface[nn, 3]
                * (distance < 0.16)
                / (1.0 + (residual / (0.035 if iteration == 0 else 0.020)) ** 2)
            )
            for i, start, end in zip(probe, offsets[:-1], offsets[1:]):
                block = slice(start, end)
                n, w = normal[block], weight[block]
                if np.count_nonzero(w > 0.1) < 100:
                    continue
                jac = np.column_stack((n, np.cross(points[i] - position[i], n)))
                anchor = np.r_[
                    position[i] - original[i],
                    Rotation.from_matrix(rotation[i] @ mount[i].T).as_rotvec(),
                ]
                regularization = np.array([5.0, 5.0, 12.0, 380.0, 380.0, 60.0])
                lhs = jac.T @ (jac * w[:, None]) + np.diag(regularization)
                rhs = jac.T @ (w * residual[block]) + regularization * anchor
                shifts[i] = -np.linalg.solve(lhs, rhs)
        # Damped symmetric updates avoid swapping the means of the two groups.
        shifts = 0.55 * shifts + 0.12 * nd.gaussian_filter1d(shifts, 1.0, axis=0)
        position += np.clip(shifts[:, :3], -0.028, 0.028)
        rotation = (
            Rotation.from_rotvec(np.clip(shifts[:, 3:], -0.007, 0.007)).as_matrix() @ rotation
        )
    return position, rotation


def linearize(xyz, frame, stamps, position, iteration):
    """Build sparse, robust point-to-plane constraints between *different* views.

    Adjacent scans have excellent overlap but share pose drift. Change the
    partition at each step to include both neighbouring and distant revisits.
    Voxel neighbourhoods supply normals only. Each residual has two measured
    endpoints, with separate derivatives for their two sensor poses.
    """
    tree, surfaces = planes(xyz)
    _, ids = tree.query(xyz, workers=4)
    directions, quality = surfaces[ids, :3], surfaces[ids, 3]
    split = (frame // (1 + iteration % 3)) % 2
    a = np.flatnonzero((split == 1) & (quality > 0.56))
    b = np.flatnonzero((split == 0) & (quality > 0.56))
    if min(len(a), len(b)) < 500:
        return None
    if iteration % 2:
        a, b = b, a
    distance, mate = cKDTree(xyz[b]).query(xyz[a], workers=4, distance_upper_bound=0.119)
    valid = np.isfinite(distance)
    distance = distance[valid]
    a, b = a[valid], b[mate[valid]]
    n = directions[a]
    residual = ((xyz[a] - xyz[b]) * n).sum(axis=1)
    agreement = (n * directions[b]).sum(axis=1)
    scale = 0.025 if iteration == 0 else 0.013
    weight = (
        quality[a]
        * quality[b]
        * np.exp(-((distance / 0.084) ** 2))
        * agreement**4
        / (1.0 + (residual / scale) ** 2)
    )
    weight *= 0.72 + 0.28 * (np.abs(stamps[frame[a]] - stamps[frame[b]]) > 0.65)
    selected = weight > 0.08
    weight, residual = weight[selected], residual[selected]
    a, b, n = a[selected], b[selected], n[selected]
    if len(a) < 100:
        return None
    fi, fj = frame[a], frame[b]
    jac = np.column_stack(
        [n, np.cross(xyz[a] - position[fi], n), -n, -np.cross(xyz[b] - position[fj], n)]
    )
    root = np.sqrt(weight)
    # Twelve entries per row regardless of survey duration. No dense
    # frame-by-frame or point-by-point distance matrix is constructed.
    pairs = np.column_stack((fi, fj)).astype(np.int32)
    indices = (pairs[:, :, None] * 6 + np.arange(6, dtype=np.int32)).ravel()
    rows = np.arange(0, 12 * (len(a) + 1), 12, dtype=np.int32)
    system = sparse.csr_matrix(
        ((jac * root[:, None]).ravel(), indices, rows), shape=(len(a), 6 * len(position))
    )
    return system, residual * root


def refine(poses, scans, steps):
    """Alternate coarse cross-fitting with joint, damped SE(3) updates."""
    position, rotation = cross_fit(poses, scans, min(steps, 2))
    original, mount = extrinsics(poses)
    # The inertial estimate constrains tilt more strongly than absolute
    # horizontal position. A weak prior also anchors disconnected scans.
    prior = np.tile([0.22, 0.22, 2.0, 295.0, 295.0, 5.0], len(scans))
    counts = []
    for iteration in range(max(0, steps - 2)):
        sample = []
        for scan in scans:
            stride = max(1, len(scan) // 1220)
            sample.append(scan[iteration % stride :: stride])
        frame = np.repeat(np.arange(len(scans)), [len(p) for p in sample])
        world = np.vstack(transform(sample, position, rotation))
        factors = linearize(world, frame, poses[:, 0], position, iteration)
        if factors is None:
            break
        jac, error = factors
        counts.append(len(error))
        anchor = np.column_stack(
            (
                position - original,
                Rotation.from_matrix(rotation @ mount.transpose(0, 2, 1)).as_rotvec(),
            )
        )
        lhs = jac.T @ jac + sparse.diags(prior)
        rhs = jac.T @ error + prior * anchor.ravel()
        delta = -spsolve(lhs, rhs).reshape(-1, 6)
        if not np.isfinite(delta).all():
            raise ValueError("Nonfinite survey correction")
        position += 0.85 * np.clip(delta[:, :3], -0.024, 0.024)
        rotation = (
            Rotation.from_rotvec(0.85 * np.clip(delta[:, 3:], -0.004, 0.004)).as_matrix() @ rotation
        )
    return position, rotation, counts


def wall_directions(rows):
    """Extract independent, contiguous, nearly axial wall runs.

    Bound the contribution of dense vertical stacks by the number of
    occupied horizontal strips. Split a band at gaps rather than connecting
    unrelated fragments at opposite ends of the arena.
    """
    lines = []
    for axis in range(2):
        lateral = 1 - axis
        selected = (np.abs(rows[:, axis + 3]) > 0.994) & (rows[:, 6] > 0.79)
        xy = rows[selected][:, [axis, lateral]]
        if not len(xy):
            continue
        hist = np.floor(xy[:, 0] / 0.025).astype(int)
        bins, counts = np.unique(hist, return_counts=True)
        claimed = np.zeros(len(xy), bool)
        for key in bins[np.argsort(-counts)]:
            ids = np.flatnonzero((np.abs(xy[:, 0] - (key + 0.5) * 0.025) < 0.036) & ~claimed)
            if len(ids) < 20:
                continue
            ids = ids[np.argsort(xy[ids, 1])]
            for idx in np.split(ids, 1 + np.flatnonzero(np.diff(xy[ids, 1]) > 0.45)):
                if len(idx) < 20:
                    continue
                for cutoff in [0.020, 0.010, 0.007, 0.007]:
                    if len(idx) < 16 or np.ptp(xy[idx, 1]) < 1.05:
                        break
                    y, x = xy[idx].T
                    slope, offset = np.polyfit(x, y, 1)
                    idx = idx[np.abs(y - (slope * x + offset)) < cutoff]
                if len(idx) < 16 or np.ptp(xy[idx, 1]) < 1.1:
                    continue
                y, x = xy[idx].T
                slope, offset = np.polyfit(x, y, 1)
                size = len(np.unique(np.floor(x / 0.15)))
                if size < 8 or abs(slope) > 0.009 or np.std(y - (slope * x + offset)) > 0.0037:
                    continue
                claimed[idx] = True
                lines.append([slope * (-1) ** lateral, axis, size])
    return np.asarray(lines).reshape(-1, 3)


def yaw_error(lines):
    if len(lines) < 6 or len(np.unique(lines[:, 1])) != 2:
        return 0.0
    weights = np.minimum(23, lines[:, 2])
    angle = np.median(lines[:, 0])
    for _ in range(5):
        robust = weights / (1 + ((lines[:, 0] - angle) / 0.0019) ** 2)
        angle = np.average(lines[:, 0], weights=robust)
    if abs(angle) > 0.005 or np.median(np.abs(lines[:, 0] - angle)) > 0.0028:
        return 0.0
    return float(angle)


def symmetry(entries, center, scale):
    """Register the cloud to its half-turn. Return None for weak evidence."""
    points, normal, quality = entries[:, :3], entries[:, 3:6], entries[:, 6]
    if len(points) < 150:
        return None
    tree = cKDTree(points)
    p = points.copy()
    offset = center.copy()
    for i in range(9):
        p[:, :2] = 2 * offset - points[:, :2]
        distance, j = tree.query(p, workers=4, distance_upper_bound=0.18)
        keep = np.isfinite(distance)
        ix = j[keep]
        n = normal[ix]
        residual = np.sum((p[keep] - points[ix]) * n, axis=1)
        agree = (normal[keep] * [-1, -1, 1] * n).sum(axis=1)
        weight = (
            (quality[keep] * quality[ix]) ** 1.5
            * agree**2
            * np.exp(-((distance[keep] / 0.14) ** 2))
        )
        weight /= 1.0 + (residual / (scale if i >= 2 else 0.080)) ** 2
        horizontal = n[:, :2].astype(float)
        lhs = (horizontal.T * weight) @ horizontal
        if np.linalg.eigvalsh(lhs)[0] < 35:
            return None
        delta = np.linalg.solve(lhs, horizontal.T @ (weight * residual))
        offset = offset - 0.5 * delta
        if np.linalg.norm(offset - center) > 0.076:
            return None
        if i >= 3 and np.linalg.norm(delta) < 0.00025:
            break
    # A single repeated landmark or half of a match cannot define a
    # field-wide datum. Require horizontal constraints in all quadrants.
    support = weight * np.sum(horizontal**2, axis=1)
    right, top = (points[ix, :2] > offset).T
    quadrants = np.bincount(right.astype(int) + 2 * top, support, minlength=4)
    if quadrants.min() < 8 or np.linalg.norm(delta) > 0.004:
        return None
    return offset


def field_frame(measured, rough, meta):
    """Estimate a bounded horizontal correction from two independent clouds.

    Use only the coarse grid and its own registered centre for the nominal
    datum. Never use the withheld geometry to undo map distortion. Roll,
    pitch and elevation are unchanged. Small or asymmetric surveys retain
    the original field frame.
    """
    center = np.asarray(meta["origin"]) + 0.5 * meta["resolution"] * np.array(
        [meta["width"], meta["height"]]
    )
    stats = dict(applied=False)
    if len(measured) < 500:
        return None, stats
    tree, normals = planes(measured)
    observed_planes = np.column_stack((tree.data, normals))
    lines = wall_directions(observed_planes)
    angle = yaw_error(lines)
    nominal = symmetry(rough, center, 0.032)
    observed = symmetry(observed_planes, center, 0.018)
    stats.update(wall_runs=len(lines), yaw_rad=angle)
    if nominal is None or observed is None or np.linalg.norm(nominal - center) > 0.05:
        return None, stats
    target = 0.5 * (nominal + center)
    rotation = Rotation.from_euler("z", -angle).as_matrix()
    shift = np.r_[target, 0.0] - rotation @ np.r_[observed, 0.0]
    if np.linalg.norm(shift) > 0.055:
        return None, stats
    stats.update(
        applied=True, nominal=nominal.tolist(), measured=observed.tolist(), shift=shift.tolist()
    )
    return (rotation, shift), stats
