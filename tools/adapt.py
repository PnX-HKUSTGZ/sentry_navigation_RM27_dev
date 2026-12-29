#!/usr/bin/env python3
"""Fuse one adaptation run with a rough prior. No access to the simulated world."""
import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile
import time

import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

from observations import observations, extrinsics
import background
import registration
from registration import cells, transform
from terrain import sha, surfaces

WORK = Path(__file__).resolve().parents[1] / ".work"


def multiview(clouds, stamps, pitch=0.046):
    """Independent view counts, not the number of rays in a dense single frame."""
    world = np.vstack(clouds)
    frame = np.repeat(np.arange(len(clouds), dtype=np.int32), [len(p) for p in clouds])
    valid = (
        (np.abs(world[:, 0]) <= 15.35)
        & (np.abs(world[:, 1]) <= 9.78)
        & (world[:, 2] > -0.35)
        & (world[:, 2] < 3.70)
    )
    world, frame = world[valid], frame[valid]
    key = cells(world, pitch)
    order = np.argsort(key, kind="stable")
    key, frame = key[order], frame[order]
    # Stable sort leaves scan indices in ascending order within each voxel.
    unique = np.r_[True, (np.diff(key) != 0) | (np.diff(frame) != 0)]
    starts = np.flatnonzero(unique)
    samples = (
        np.add.reduceat(world[order], starts, axis=0) / np.diff(np.r_[starts, len(world)])[:, None]
    )
    frame = frame[starts]
    boundaries = np.r_[0, np.flatnonzero(np.diff(key[starts])) + 1, len(starts)]
    count = np.diff(boundaries)
    span = stamps[frame[boundaries[1:] - 1]] - stamps[frame[boundaries[:-1]]]
    centroids = np.add.reduceat(samples, boundaries[:-1], axis=0) / count[:, None]
    # Two observations from the same instant do not establish persistence.
    keep = (count >= 3) & (span >= 0.48)
    return centroids[keep].astype("<f4"), count[keep], span[keep], len(count)


def ray_votes(clouds, positions, origin, res, ground):
    """Count distinct free views at wheel and body height, with endpoint erosion."""
    h, w = ground.shape
    votes = np.zeros(2 * w * h, dtype=np.uint16)
    for i, (frame, sensor) in enumerate(zip(clouds, positions)):
        directions = frame[i % 6 :: 6] - sensor
        length = np.linalg.norm(directions[:, :2], axis=1)
        keep = length > 0.68
        directions = directions[keep] / length[keep, None]
        # Bound work per scan while rotating the subsample phase.
        sample, along = np.where(
            np.minimum(length[keep, None] - 0.14, 7.2) > np.arange(0.48, 7.21, 0.068)[None, :]
        )
        points = sensor + directions[sample] * (0.48 + along[:, None] * 0.068)
        x, y = np.floor((points[:, :2] - origin) / res).astype(np.int32).T
        good = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        x, y = x[good], y[good]
        height = points[good, 2] - ground[y, x]
        good = (height > 0.045) & (height < 0.232)
        idx = ((height > 0.138).astype(np.int32) * h + y) * w + x
        votes[np.unique(idx[good])] += 1
    return votes.reshape(2, h, w)


def wall_patches(s, lateral, height, side):
    """Return inner-face candidates from spatially distinct persistent voxels."""
    distances = lateral * side
    candidates = []
    for center in np.unique(np.rint(distances[distances > 0.0] / 0.006)) * 0.006:
        patch = np.abs(distances - center) < 0.012
        count = int(patch.sum())
        if count < 6 or np.ptp(s[patch]) < 0.078 or np.ptp(height[patch]) < 0.038:
            continue
        value = float(np.median(lateral[patch]))
        candidates.append((count, value))
    best = []
    for count, value in sorted(candidates, reverse=True):
        if all(abs(value - old) > 0.024 for _, old in best):
            best.append((count, value))
    return best


def fit_passages(gates, points, ground, origin, res):
    fits = []
    for gate in gates:
        axis, centre = np.array(gate["axis"]), np.array(gate["center"])
        normal = np.array([-axis[1], axis[0]])
        delta = points[:, :2] - centre
        near = (np.abs(delta) < 1.05).all(axis=1)
        along, lateral = delta[near] @ axis, delta[near] @ normal
        z = points[near, 2]
        xy = np.floor((points[near, :2] - origin) / res).astype(int)
        valid = (
            (xy[:, 0] >= 0)
            & (xy[:, 1] >= 0)
            & (xy[:, 0] < ground.shape[1])
            & (xy[:, 1] < ground.shape[0])
        )
        # A landing on the high side of a ramp can look like a wide jamb
        # when all heights are measured relative to a single beam datum.
        lane = np.floor((centre + np.outer(along, axis) - origin) / res + 1.0e-9).astype(int)
        lane_ok = (
            (lane[:, 0] >= 0)
            & (lane[:, 0] < ground.shape[1])
            & (lane[:, 1] >= 0)
            & (lane[:, 1] < ground.shape[0])
        )
        height = np.zeros_like(z)
        height[lane_ok] = z[lane_ok] - ground[lane[lane_ok, 1], lane[lane_ok, 0]]
        jamb = (np.abs(along) < gate["length"] / 2 + 0.18) & (height > 0.055) & (height < 0.23)
        jamb &= np.abs(np.abs(lateral) - gate["width"] / 2) < 0.14
        left, right = [
            wall_patches(along[jamb], lateral[jamb], height[jamb], side) for side in (-1, 1)
        ]
        roof = valid & (np.abs(lateral) < 0.24) & (np.abs(along) < gate["length"] / 2 + 0.03)
        dz = z[roof] - ground[xy[roof, 1], xy[roof, 0]]
        dz = dz[(dz > 0.19) & (dz < 0.34)]
        fit = dict(
            jambs=[v[0][0] if v else 0 for v in (left, right)], roof=len(dz), correction_m=0.0
        )
        # A pillar end or the far face of a thick wall can have many more
        # hits than its inner side. Require a compatible pair and use the
        # closest such faces. No unilateral expansion into an unseen area.
        pairs = [
            (b - a, 0.5 * (a + b), nl, nr)
            for nl, a in left
            for nr, b in right
            if gate["width"] - 0.035 <= b - a <= gate["width"] + 0.135 and abs(a + b) < 0.18
        ]
        if pairs:
            width, offset, nl, nr = min(pairs)
            fit.update(jambs=[nl, nr], correction_m=offset, width_m=width)
            gate["center"] = (centre + offset * normal).tolist()
            gate["width"] = min(gate["width"], width)
            gate["face_spacing"] = width
        if len(dz) >= 12:
            fit["roof_p10_m"] = float(np.quantile(dz, 0.10))
        fits.append(fit)
    return fits


def passage_views(clouds, positions, xy, heights, res):
    """Test individual rays at a small set of disputed cells.

    Measure line of sight in two separate height bands. A hit on the
    disputed cell itself, or many hits from one view, cannot remove a wall.
    """
    views = np.zeros((len(xy), 2), dtype=np.int32)
    for frame, sensor in zip(clouds, positions):
        delta = xy - sensor[:2]
        dist = np.linalg.norm(delta, axis=1)
        near = np.flatnonzero((dist > 0.42) & (dist < 6.5))
        if not len(near):
            continue
        rays = frame - sensor
        length = np.linalg.norm(rays[:, :2], axis=1)
        keep = length > dist[near].min() + 0.055
        length = length[keep]
        rays = rays[keep] / length[:, None]
        for index in near:
            along = rays[:, 0] * delta[index, 0] + rays[:, 1] * delta[index, 1]
            side = rays[:, 0] * delta[index, 1] - rays[:, 1] * delta[index, 0]
            hit = (along > 0.4) & (along < length - 0.055) & (np.abs(side) < 0.54 * res)
            dz = sensor[2] + rays[hit, 2] * along[hit] - heights[index]
            views[index, 0] += np.any((dz > 0.05) & (dz < 0.134))
            views[index, 1] += np.any((dz >= 0.134) & (dz < 0.23))
    return views


def passage_edges(gates, grid, origin, res, obstacles, clouds, positions):
    """Reconcile a shifted drawing edge only with positive free-space evidence."""
    ground, roof, _, blocked = grid.transpose(2, 0, 1)
    y, x = np.where((blocked > 0) & ~obstacles)
    xy = origin + (np.column_stack([x, y]) + 0.5) * res
    views = np.zeros((*ground.shape, 2), dtype=np.int32)
    cleared = np.zeros_like(obstacles, dtype=bool)
    for gate in gates:
        if not gate.get("face_spacing"):
            continue
        axis, center = np.array(gate["axis"]), np.array(gate["center"])
        delta = xy - center
        s = delta @ axis
        side = abs(delta @ np.array([-axis[1], axis[0]]))
        # Only an old rim inside a supported opening can be displaced,
        # leaving a full cell of uncertainty next to the observed face.
        edge = (side > 0.20) & (side < gate["face_spacing"] * 0.5 - res) & (abs(s) <= 2.55)
        if not edge.any():
            continue
        u, v = np.floor((center + np.outer(s[edge], axis) - origin) / res + 1.0e-9).astype(int).T
        valid = (u >= 0) & (u < ground.shape[1]) & (v >= 0) & (v < ground.shape[0])
        a = np.flatnonzero(edge)[valid]
        u, v = u[valid], v[valid]
        ok = blocked[v, u] == 0
        a, u, v = a[ok], u[ok], v[ok]
        if not len(a):
            continue
        votes = passage_views(clouds, positions, xy[a], ground[v, u], res)
        views[y[a], x[a]] = votes
        free = votes.min(axis=1) >= 5
        take = a[free]
        h, j = y[take], x[take]
        cleared[h, j] = True
        # Preserve the lower of the prior and neighbouring ceilings. If
        # the displaced wall was itself the last ceiling measurement,
        # keep at most the gate clearance for a folded approach.
        ground[h, j] = ground[v[free], u[free]]
        limit = np.where(roof[h, j] < 0.243, gate["clearance"], roof[h, j])
        roof[h, j] = np.minimum(roof[v[free], u[free]], limit)
    return cleared, views


def free_obstacles(candidate, prior, grade):
    """Reject patches on ramp edges or along the boundary of a known wall."""
    labels, _ = nd.label(prior)
    size = np.bincount(labels.ravel())
    count = np.bincount(labels.ravel(), candidate.ravel())
    # Only a separate component with a supported interior can disappear.
    # A thin seam may mark a change of support at an otherwise smooth slope.
    eligible = (size >= 15) & (count > size * 0.68)
    eligible[0] = False
    return eligible[labels] & candidate & (grade < 0.115)


def boundary_rays(prior, clear, safe, clouds, positions, origin, res, ground):
    """Retest the last cells of an already disproved isolated object.

    Coarse ray subsampling can leave single cells on the object's rim.
    A vote on the neighbouring cell never suffices to free one of these.
    """
    labels, _ = nd.label(prior)
    size = np.bincount(labels.ravel())
    free = np.bincount(labels.ravel(), clear.ravel())
    disproved = (size >= 15) & (free >= .80 * size)
    disproved[0] = False
    left = disproved[labels] & ~clear & safe & nd.binary_dilation(clear)
    y, x = np.where(left)
    if not len(x):
        return left
    xy = origin + res * (np.column_stack((x, y)) + .5)
    rays = passage_views(clouds, positions, xy, ground[y, x], res)
    left[y, x] = rays.min(axis=1) >= 5
    return left


def bounded_interior(pockets, enclosed, supported):
    """Limit an inferred interior to the spatial extent of its own witnesses."""
    # A sparse ring of floor returns can surround both a structure and
    # unrelated unseen space behind it. Only use the part bracketed in
    # both dimensions. Another object elsewhere cannot enlarge these bounds.
    result = np.zeros_like(supported)
    for k, area in enumerate(nd.find_objects(np.where(enclosed[pockets], pockets, 0)), 1):
        if area is None:
            continue
        local = tuple(slice(max(0, s.start - 3), s.stop + 3) for s in area)
        inside = pockets[local] == k
        y, x = np.where(nd.binary_dilation(inside, iterations=3) & supported[local])
        if len(x) >= 8:
            box = np.s_[y.min() : y.max() + 1, x.min() : x.max() + 1]
            result[local][box] |= inside[box]
    return result


def new_structures(before, x, y, z, floor_seen, votes):
    """Resolve raised objects that are not drawn.

    A wide solid plinth often produces only one horizontal return per cell.
    Use its visible low edge plus repeated higher returns, and do not grow
    through a floor observation, an open ray, a known wall or a low passage.
    """
    blocked = before[:, :, 3].astype(bool)
    low_roof = (before[:, :, 1] > 0.24) & (before[:, :, 1] < 0.40) & ~blocked
    away = nd.distance_transform_edt(~(blocked | nd.binary_dilation(low_roof, iterations=2))) > 3.0
    low = np.zeros(blocked.shape, np.int32)
    high = np.zeros_like(low)
    dz = z - before[y, x, 0]
    contact = (dz > 0.077) & (dz < 0.226)
    top = (dz > 0.225) & (dz < 1.4)
    np.add.at(low, (y[contact], x[contact]), 1)
    np.add.at(high, (y[top], x[top]), 1)
    edge = (low > 0) & (votes[0] < 4)
    upper = (high >= 2) & (votes[0] <= 1) & ~floor_seen
    seed = (edge | upper) & away
    seed &= nd.uniform_filter(seed.astype(float), 5) * 25 >= 2.9
    blobs = nd.binary_closing(seed, np.ones((5, 5))) | seed
    open_ground = (low == 0) & ((votes[0] >= 3) | floor_seen)
    shadow = ~nd.binary_opening(open_ground, np.ones((2, 2)))
    unknown = away & (votes[0] < 5) & ~floor_seen
    extended = nd.binary_dilation(blobs & unknown, mask=shadow & unknown, iterations=5)
    reinforced = (blobs | extended) & away
    parts, _ = nd.label(reinforced)
    contacts = np.bincount(parts.ravel(), edge.ravel())
    reinforced &= (contacts >= 8)[parts]
    # A closed silhouette seen from several sides may enclose unseen space.
    # Do not classify a large unseen part of the field as solid.
    free = (votes[0] >= 2) | floor_seen
    pockets, _ = nd.label(~nd.binary_closing(free, np.ones((3, 3))))
    size = np.bincount(pockets.ravel())
    witnesses = np.bincount(pockets.ravel(), (reinforced & edge).ravel())
    enclosed = (size < 2300) & (witnesses >= 8)
    enclosed[0] = False
    enclosed[np.unique(np.r_[pockets[0], pockets[-1], pockets[:, 0], pockets[:, -1]])] = False
    # Propagation into an unobserved shadow can form a thin spur
    # extending several cells beyond the last measured face. Keep direct
    # witnesses, their immediate neighbours and wide or enclosed interiors.
    # Do not turn a narrow gap between open rays into a new wall.
    core = nd.binary_opening(reinforced, np.ones((3, 3)))
    supported = reinforced & (core | nd.binary_dilation(seed))
    return supported | (bounded_interior(pockets, enclosed, supported) & away)


def visible_exterior(inferred, evidence, clouds, positions, origin, res, ground):
    """Find false extensions of inferred solids using full-resolution rays.

    The coarse ray table can miss a short free strip between a measured
    face and an observing position. Only reconsider synthetic fill, leaving
    every measured cell, its neighbours and all original walls untouched.
    """
    free = np.zeros_like(inferred)
    views = np.zeros((*inferred.shape, 2), dtype=np.int32)
    protected = nd.binary_dilation(evidence, np.ones((3, 3)))
    rim = inferred & ~protected & ~nd.binary_erosion(inferred, iterations=5)
    y, x = np.where(rim)
    if len(x) < 3:
        return free, views
    centers = origin + res * (np.column_stack((x, y)) + .5)
    views[y, x] = passage_views(clouds, positions, centers, ground[y, x], res)
    # Require independent wheel and body clearance in every cell. A
    # grazing ray, an enclosed void, or an isolated patch cannot cut a
    # hole in a new obstacle. Strong evidence must be local to each strip.
    common = views.min(axis=2)
    exterior = ~nd.binary_fill_holes(inferred)
    reachable = nd.binary_dilation(common >= 5, np.ones((3, 3)), iterations=3, mask=common >= 2)
    labels, count = nd.label(reachable)
    if count:
        size = np.bincount(labels.ravel())
        strong = np.bincount(labels.ravel(), (common >= 5).ravel())
        boundary = np.bincount(labels.ravel(), nd.binary_dilation(exterior).ravel())
        strip = (strong >= 3) & (3 * strong >= size) & (boundary > 0)
        strip[0] = False
        free = strip[labels]
    return free, views


def ground_updates(ground, slope, support):
    """Separate direct floor evidence from interpolation in one-cell gaps."""
    seen = np.isfinite(support)
    if not seen.any():
        raise ValueError("No support observations")
    distance, nn = nd.distance_transform_edt(~seen, return_indices=True)
    filled = nd.median_filter(support[tuple(nn)], 3)
    delta = np.abs(filled - ground)
    confident = (distance <= 1.45) & (delta <= 0.080)
    # Several nearest-neighbour cells can be copies of a single low wall
    # return. Never extrapolate a large step from those copies into empty
    # space. Small interpolations retain continuity on surveyed ramps.
    reliable = seen | (delta <= 0.025)
    use = confident & reliable & ((slope > 0.045) | (delta >= 0.012))
    return filled, seen, confident, use


def wall_gradients(before, grid, seen, resolution):
    """Estimate floor derivatives beside walls without blurring across their heights."""
    ground, roof, slope, blocked = grid.transpose(2, 0, 1)
    prior = before[..., 0]
    # Use only shared open floor. Never let a scalar derivative change
    # obstacle, roof, step or support evidence in the resulting map.
    valid = ((before[..., 3] == 0) & (blocked == 0) &
             (before[..., 1] >= .75) & (roof >= .75) &
             np.isfinite(prior) & np.isfinite(ground))
    weights = nd.gaussian_filter(valid.astype(float), 1.3)

    def grade(z):
        avg = nd.gaussian_filter(np.where(valid, z, 0.), 1.3) / np.maximum(weights, 1.e-6)
        return np.hypot(*np.gradient(avg, resolution))

    def spread(z, size):
        hi = nd.maximum_filter(np.where(valid, z, -np.inf), size)
        lo = nd.minimum_filter(np.where(valid, z, np.inf), size)
        return hi - lo

    # Keep the higher of the two normalized gradients. Restore a level
    # classification only with agreement on both scales, at least three
    # directly surveyed floor cells, and a nearby occupied tile. Leave
    # ramps, sharp transitions and poorly supported estimates alone.
    estimate = np.maximum(grade(ground), grade(prior))
    measured = nd.convolve((valid & seen).astype(np.uint8), np.ones((5, 5)), mode="constant")
    level = ((spread(prior, 5) < .012) & (spread(ground, 3) < .016) &
             (spread(ground, 5) < .030))
    corrected = (valid & level & (measured >= 3) & (weights > .65) &
                 (estimate < .065) & (slope > .085) & (slope < .18) &
                 nd.maximum_filter(blocked > 0, 5))
    return np.where(corrected, estimate, slope), corrected


def terrain(prior, meta, points, views, span, world, positions):
    """Update the 2.5-D map only in cells supporting a sufficiently repeated change."""
    h, w = meta["height"], meta["width"]
    origin, res = np.array(meta["origin"]), meta["resolution"]
    before = np.fromfile(prior / "terrain.bin", "<f4").reshape(h, w, 4)
    ground, roof, slope, blocked = (a.copy() for a in before.transpose(2, 0, 1))
    x, y = np.floor((points[:, :2] - origin) / res).astype(int).T
    ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    x, y, z = x[ok], y[ok], points[ok, 2]
    counts, lifetime = views[ok], span[ok]
    # Lowest repeated support near the drawing. Smooth only over measured
    # neighbours of similar height. Preserve the unobserved region verbatim.
    support = np.full_like(ground, np.inf)
    at_floor = np.abs(z - ground[y, x]) <= 0.080
    np.minimum.at(support, (y[at_floor], x[at_floor]), z[at_floor])
    filled, seen, confident, use = ground_updates(ground, slope, support)
    ground[use] = filled[use]
    gradient = np.hypot(*np.gradient(nd.gaussian_filter(ground, 1.3), res))
    slope[nd.binary_erosion(confident, iterations=2)] = gradient[
        nd.binary_erosion(confident, iterations=2)
    ]
    votes = ray_votes(world, positions, origin, res, ground)
    dz = z - ground[y, x]
    body = (dz >= 0.060) & (dz <= 0.223) & (lifetime > 1.75) & (counts >= 5)
    vertical = np.zeros((h, w), np.int32)
    np.add.at(vertical, (y[body], x[body]), 1)
    occupied = (vertical >= 2) & (votes.max(axis=0) < 6)
    occupied = nd.binary_closing(occupied, np.ones((3, 3))) | occupied
    # Clear a drawing-only obstacle only with repeated evidence of the floor
    # AND independent line-of-sight through both parts of the chassis.
    safe = (gradient < 0.32) & ~nd.binary_dilation(vertical > 0, iterations=2)
    clear = (votes.min(axis=0) >= 5) & safe & confident
    clear = free_obstacles(nd.binary_opening(clear, np.ones((3, 3))), blocked > 0, before[:, :, 2])
    # A single unmeasured cell may be bracketed by level floor returns.
    # Require a pair on opposite sides, both within two cells, and the
    # same evidence of free rays as at the other rim cells.
    level = seen & (np.abs(support - ground) < .025)
    adjacent = np.pad(level, 2)
    bracket = ((adjacent[2:-2, :-4] & adjacent[2:-2, 4:]) |
               (adjacent[:-4, 2:-2] & adjacent[4:, 2:-2]))
    safe &= (confident | bracket) & (before[:, :, 2] < .115)
    verified = boundary_rays(blocked > 0, clear, safe, world, positions, origin, res, ground)
    clear |= verified
    new = new_structures(before, x, y, z, seen, votes)
    measured = np.zeros_like(new)
    dz_prior = z - before[y, x, 0]
    direct = (dz_prior > .060) & (dz_prior < 1.4)
    measured[y[direct], x[direct]] = True
    trimmed, exterior_views = visible_exterior(
        new, measured, world, positions, origin, res, before[:, :, 0]
    )
    new &= ~trimmed
    # A surveyed height discontinuity is a drop, not an open shortcut.
    jumps = np.zeros_like(clear)
    for axis in (0, 1):
        large = (np.abs(ground - np.roll(ground, 1, axis)) > 0.055) & seen & np.roll(seen, 1, axis)
        jumps |= large | np.roll(large, -1, axis)
    blocked[clear] = 0.0
    roof[clear & (before[:, :, 3] > 0) & (roof < 0.243)] = 5.0
    blocked[occupied | jumps | new] = 1.0
    fits = fit_passages(meta["gates"], points, ground, origin, res)
    grid = np.dstack([ground, roof, slope, blocked]).astype("<f4")
    edges, wall_views = passage_edges(
        meta["gates"], grid, origin, res, occupied | jumps | new | (vertical > 0), world, positions
    )
    ground, roof, slope, blocked = grid.transpose(2, 0, 1)
    blocked[edges] = 0.0
    blocked[[0, -1], :] = 1.0
    blocked[:, [0, -1]] = 1.0
    slope[:], boundary_slope = wall_gradients(before, grid, seen, res)
    stats = dict(
        boundary_gradients=int(boundary_slope.sum()),
        support_cells=int(seen.sum()),
        corrected_cells=int(use.sum()),
        interpolated_cells=int((use & ~seen).sum()),
        structures=int(new.sum()),
        inferred_exterior=int(trimmed.sum()),
        clearing_votes=int(clear.sum()),
        verified_boundary=int(verified.sum()),
        added=int((blocked > before[:, :, 3]).sum()),
        removed=int((blocked < before[:, :, 3]).sum()),
        edges=int(jumps.sum()),
        support_ratio=float(
            (seen & (before[:, :, 3] == 0.0)).sum() / (before[:, :, 3] == 0.0).sum()
        ),
    )
    stats["passages"] = fits
    stats["cleared_edges"] = int(edges.sum())
    return (
        grid,
        stats,
        dict(
            passage_views=wall_views,
            exterior_views=exterior_views,
            inferred_exterior=trimmed,
            verified_boundary=verified,
            passage_clear=edges,
            support=seen,
            boundary_slope=boundary_slope,
            views=votes,
            returns=vertical,
            added=blocked > before[:, :, 3],
            removed=blocked < before[:, :, 3],
        ),
    )


def write_pcd(path, xyz):
    with path.open("wb") as f:
        f.write(
            (
                "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                f"WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                f"POINTS {len(xyz)}\nDATA binary\n"
            ).encode("ascii")
        )
        xyz.astype("<f4").tofile(f)


def fuse(prior, source, folder, steps=7):
    start = time.monotonic()
    meta = json.loads((prior / "terrain.json").read_text())
    if meta["mode"] != "coarse":
        raise ValueError("Expected rough terrain")
    for key, digest in meta["assets"].items():
        if sha(prior / key) != digest:
            raise ValueError("Wrong prior asset " + key)
    frames = list(observations(source))
    if len(frames) < 8:
        raise ValueError("At least eight independent keyframes required")
    headers = np.vstack([a for a, _ in frames])
    scans = [xyz for _, xyz in frames]
    positions, rotations, factors = registration.refine(headers, scans, steps)
    world = transform(scans, positions, rotations)
    xyz, count, span, total = multiview(world, headers[:, 0])
    planes = np.fromfile(prior / "planes.bin", "<f4").reshape(-1, 7)
    change, frame_stats = registration.field_frame(xyz, planes.astype(float), meta)
    if change is not None:
        rotation, shift = change
        positions = positions @ rotation.T + shift
        rotations = rotation @ rotations
        # Transform original endpoints and sensor origins together. The
        # verification rays and voxel centroids must be in the same frame.
        world = transform(scans, positions, rotations)
        xyz, count, span, total = multiview(world, headers[:, 0])
    before = np.fromfile(prior / "terrain.bin", "<f4").reshape(meta["height"], meta["width"], 4)
    rejected, uncertain = background.low_foreground(
        xyz, before, np.asarray(meta["origin"]), meta["resolution"]
    )
    xyz, count, span = xyz[~rejected], count[~rejected], span[~rejected]
    if len(xyz) < 500:
        raise ValueError("Too few repeatable points")
    # The only fallback geometry available is the rough plane cache. Remove
    # conflicting samples near confirmed observations to avoid double walls.
    coarse = planes[:, :3]
    distances, _ = cKDTree(xyz).query(coarse, workers=4)
    fallback_distance = 0.097
    fallbacks = coarse[distances > fallback_distance]
    grid, stats, evidence = terrain(prior, meta, xyz, count, span, world, positions)
    origin, res = np.array(meta["origin"]), meta["resolution"]
    x, y = np.floor((fallbacks[:, :2] - origin) / res).astype(int).T
    ok = (x >= 0) & (x < meta["width"]) & (y >= 0) & (y < meta["height"])
    remove = np.zeros(len(x), bool)
    remove[ok] = evidence["removed"][y[ok], x[ok]]
    combined = np.vstack([xyz, fallbacks[~remove]])
    write_pcd(folder / "measured.pcd", xyz)
    np.savez_compressed(folder / "evidence.npz", foreground=uncertain, **evidence)
    grid.tofile(folder / "terrain.bin")
    surfels = surfaces(folder, combined)
    delta = np.linalg.norm(positions - extrinsics(headers)[0], axis=1)
    stats.update(
        keyframes=len(scans),
        seconds=float(np.ptp(headers[:, 0])),
        points=int(headers[:, 1].sum()),
        measured=len(xyz),
        pair_constraints=factors,
        field_frame=frame_stats,
        foreground_voxels=int(rejected.sum()),
        foreground_cells=int(uncertain.sum()),
        voxels=total,
        prior_retained=len(combined) - len(xyz),
        plane_coverage=float(np.mean(distances <= 0.19)),
        fallback_distance_m=fallback_distance,
        correction_p95_m=float(np.quantile(delta, 0.95)),
        iterations=steps,
        processing_wall_s=time.monotonic() - start,
    )
    assets = [*meta["assets"], "measured.pcd", "evidence.npz"]
    meta.update(
        mode="adapted",
        surfaces=surfels,
        points=len(combined),
        assets={name: sha(folder / name) for name in assets},
        fusion_builder=sha(Path(__file__)),
        foreground_builder=sha(Path(background.__file__)),
        registration_builder=sha(Path(registration.__file__)),
        observations_reader=sha(Path(__file__).with_name("observations.py")),
        observations=sha(source),
        prior=sha(prior / "terrain.json"),
        survey=stats,
    )
    (folder / "terrain.json").write_text(json.dumps(meta, indent=2, allow_nan=False) + "\n")
    return stats


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("trial", type=Path, help="folder printed by evaluate --survey")
    ap.add_argument("--iterations", type=int, default=7, choices=range(0, 10))
    args = ap.parse_args()
    source = args.trial / "survey/observations.bin"
    prior = WORK / "coarse"
    # A capture exported by the runner has two checksums. Manual captures
    # consist of the sensor file only. The scorer's files are never opened.
    manifest = source.with_name("source.json")
    if manifest.is_file():
        hashes = json.loads(manifest.read_text())
        for cache in [WORK / "coarse", WORK / "drawing"]:
            if (cache / "terrain.json").exists() and sha(cache / "terrain.json") == hashes.get(
                "prior"
            ):
                prior = cache
                break
        if hashes != dict(prior=sha(prior / "terrain.json"), observations=sha(source)):
            raise ValueError("Survey or prior mismatch")
    result = WORK / ("updated" if prior.name == "drawing" else "adapted")
    if result.exists() and not result.is_symlink():
        raise RuntimeError("Refusing to replace directory " + str(result))
    staging = Path(tempfile.mkdtemp(dir=WORK, prefix="learned-"))
    try:
        stats = fuse(prior, source, staging, args.iterations)
        temporary = staging.with_suffix(".latest")
        temporary.symlink_to(staging.name)
        os.replace(temporary, result)
        print(staging, json.dumps(stats, indent=2))
    except Exception:
        shutil.rmtree(staging)
        raise


if __name__ == "__main__":
    main()
