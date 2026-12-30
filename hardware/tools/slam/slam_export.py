#!/usr/bin/env python3
"""Export a local SLAM survey. The only map inputs are points.npy and trajectory.csv.

points.npy: metric XYZ, optionally a fourth column counting independent scans.
trajectory.csv: t,x,y,z,yaw of the chassis centre, in the same frame.
Binary array order is [y, x] for terrain and [z, y, x] for the plane lookup.
"""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np
import yaml
from scipy import ndimage as nd
from scipy.spatial import cKDTree


GRID = .05
AXLE = .081
UPRIGHT_CLEARANCE = .383 + .015
TURN_RADIUS = .3791


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_survey(folder):
    cloud = np.load(folder / "points.npy", allow_pickle=False, mmap_mode="r")
    if (cloud.ndim != 2 or cloud.shape[1] not in (3, 4) or cloud.dtype.kind != "f"
            or not np.isfinite(cloud).all()):
        raise ValueError("points.npy must contain finite XYZ or XYZ and scan counts")
    if cloud.shape[1] == 4:
        counts = cloud[:, 3]
        if np.any((counts < 1) | (counts != np.floor(counts))):
            raise ValueError("expected positive integer scan counts")
        cloud = cloud[counts >= 2, :3]
    with (folder / "trajectory.csv").open() as stream:
        if stream.readline().lstrip("# ").strip() != "t,x,y,z,yaw":
            raise ValueError("expected trajectory.csv with header t,x,y,z,yaw")
        poses = np.loadtxt(stream, delimiter=",", ndmin=2)
    if (poses.shape[1] != 5 or not len(poses) or not np.isfinite(poses).all()
            or np.any(np.diff(poses[:, 0]) <= 0)):
        raise ValueError("expected finite, time-ordered chassis poses")
    trace = poses[:, 1:4]
    if len(cloud) < 500:
        raise ValueError("too few persistent returns to build a map")
    if max(np.abs(cloud).max(), np.abs(trace).max()) > 1e4:
        raise ValueError("expected a local frame in metres")
    return np.ascontiguousarray(cloud, dtype="<f4"), trace


def project(points, trace, axle=AXLE):
    """A floor must connect to measured support along the actual vehicle track."""
    lower = np.minimum(points[:, :2].min(0), trace[:, :2].min(0))
    upper = np.maximum(points[:, :2].max(0), trace[:, :2].max(0))
    origin = (np.floor(lower / GRID) - 10) * GRID
    shape = tuple((np.ceil((upper - origin) / GRID).astype(int) + 11)[::-1])
    if max(shape) > 2000:
        raise ValueError("survey exceeds navigation grid limits")

    def cells(p):
        x, y = np.floor((p[:, :2] - origin) / GRID).astype(int).T
        return y, x

    track = cells(trace)
    track_z = np.full(shape, np.nan)
    track_z[track] = trace[:, 2] - axle
    distance, nearest = nd.distance_transform_edt(np.isnan(track_z), return_indices=True)
    distance *= GRID
    reference = track_z[tuple(nearest)]
    under = distance <= .21
    y, x = cells(points)
    z = points[:, 2]
    # Never seed the floor using an overhead plane. A narrow strip traversed
    # by the robot supplies independent support underneath the sensor blind spot.
    floor = np.full(shape, np.inf)
    plausible = z <= np.minimum(reference[y, x] + .08 + .5 * distance[y, x],
                                trace[:, 2].max() - axle + .26)
    np.minimum.at(floor, (y[plausible], x[plausible]), z[plausible])
    # Wheels straddle height changes. Overwriting a measured slope with
    # the nearest axle height creates an artificial ledge along the track.
    seed = under & (floor > reference + .04)
    floor[seed] = reference[seed]
    gap, nearest = nd.distance_transform_edt(~np.isfinite(floor), return_indices=True)
    nearby = floor[tuple(nearest)]
    ground = nd.median_filter(nearby, size=3)
    smooth = nd.gaussian_filter(ground, 1.3)
    dy, dx = np.gradient(smooth, GRID)
    slope = np.hypot(dx, dy)
    # Interpolate only sub-cell sampling gaps in an observed patch. Larger
    # unobserved holes, height jumps and disconnected plateaux stay blocked.
    hit = np.isfinite(floor)
    seen = hit | ((gap <= np.sqrt(2)) & (nd.uniform_filter(hit.astype(float), 3) >= .32))
    step = nd.maximum_filter(ground, 3) - nd.minimum_filter(ground, 3)
    # Across a ramp, a 3x3 neighbourhood can span more than one step.
    # Require continuous support: small detrended residual AND no sharp
    # height change between consecutive cells in either grid direction.
    residual = ground - smooth
    error = nd.maximum_filter(residual, 3) - nd.minimum_filter(residual, 3)
    cross = nd.generate_binary_structure(2, 1)
    jump = np.maximum(nd.maximum_filter(ground, footprint=cross) - ground,
                      ground - nd.minimum_filter(ground, footprint=cross))
    ramp = (slope > .16) & (error < .026) & (jump < .044)
    drop = floor < reference - np.where(ramp, .080, .060)
    support = seen & (step < np.where(ramp, .070, .052)) & (slope < .5) & (np.abs(nearby - ground) < .04)
    support &= ~(under & drop)

    dz = z - ground[y, x]
    upper_hit = dz > .044
    ceiling = np.full(shape, 5.)
    np.minimum.at(ceiling, (y[upper_hit], x[upper_hit]), dz[upper_hit])
    # Low clearance alone does not establish a valid folding passage.
    labels, _ = nd.label(support & (ceiling >= UPRIGHT_CLEARANCE))
    touched = np.unique(labels[track])
    free = np.isin(labels, touched[touched > 0])
    if free.sum() * GRID**2 < 1.:
        raise ValueError("insufficient connected floor observations, rescan from overlapping stations")
    terrain = np.stack((ground, ceiling, slope, ~free), axis=-1).astype("<f4")
    # Preserve the unknown/obstacle distinction for inspection in a ROS viewer.
    image = np.where(free, 254, np.where(seen | (ceiling < UPRIGHT_CLEARANCE), 0, 205))
    clearance = nd.distance_transform_edt(free) * GRID
    turn = clearance >= TURN_RADIUS + GRID / np.sqrt(2)
    stats = dict(floor_m2=round(float(free.sum() * GRID**2), 3),
                 turn_m2=round(float(turn.sum() * GRID**2), 3),
                 track_clear_fraction=round(float(turn[track].mean()), 4),
                 samples=len(trace), low_clearance_cells=int((ceiling < UPRIGHT_CLEARANCE).sum()))
    return terrain, origin, image.astype(np.uint8), stats


def build_volume(folder, points):
    """Match the runtime Plane format, deriving the volume bounds from SLAM."""
    step, neighbors = .08, 14
    base = (np.floor(points.min(0).astype(float) / step) - 6) * step
    voxels = np.floor((points - base) / step).astype(np.int32)
    dims = voxels.max(0) + 7
    if dims.max() > 1000 or dims.prod() > 50_000_000:
        raise ValueError("SLAM point span exceeds the navigator's volume limits")
    shape = tuple(dims[::-1])
    flat = np.ravel_multi_index(voxels.T[::-1], shape)
    occupied, group = np.unique(flat, return_inverse=True)
    if len(occupied) > 2_000_000:
        raise ValueError("too many occupied surfels for the navigator")
    centers = np.column_stack([np.bincount(group, a) for a in points.T]) / np.bincount(group)[:, None]
    tree = cKDTree(points)
    with (folder / "planes.bin").open("wb") as stream:
        for first in range(0, len(centers), 16000):
            xyz = centers[first:first + 16000]
            _, indices = tree.query(xyz, k=neighbors, workers=4)
            sample = points[indices].astype(float)
            sample -= sample.mean(axis=1, keepdims=True)
            eigen, basis = np.linalg.eigh(sample.transpose(0, 2, 1) @ sample)
            weight = np.clip(1 - 3.5 * eigen[:, 0] / np.maximum(eigen[:, 1], 1.e-8), .04, 1.)
            np.column_stack((xyz, basis[:, :, 0], weight)).astype("<f4").tofile(stream)
    ids = np.full(shape, -1, dtype=np.int32)
    ids.flat[occupied] = np.arange(len(centers))
    # A six-voxel halo covers the complete lookup radius. Bound peak memory
    # when a single scan sees distant structures beyond the driven region.
    depth = max(1, 3_000_000 // (shape[1] * shape[2]))
    with (folder / "nearest.bin").open("wb") as nearest, (folder / "scores.bin").open("wb") as scores:
        for start in range(0, shape[0], depth):
            lo = max(start - 6, 0)
            tile = ids[lo:start + depth + 6]
            core = slice(start - lo, start - lo + depth)
            distance, nn = nd.distance_transform_edt(tile < 0, return_indices=True)
            closest = tile[tuple(nn)][core]
            distance = distance[core]
            valid = (distance <= 6) & (closest >= 0)
            np.where(valid, closest, -1).astype("<i4").tofile(nearest)
            score = np.rint(255 * np.exp(-.5 * (distance * step / .145)**2))
            np.where(valid, score, 0).astype(np.uint8).tofile(scores)
    return dict(origin=base.tolist(), resolution=step, size=dims.tolist(),
                neighbors=neighbors, count=len(centers))


def export(source, dest):
    """Write a fresh navigation map only after all stages have succeeded."""
    source, dest = Path(source), Path(dest)
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(dest)
    points, trace = read_survey(source)
    mount = source / "legacy.json"
    calibration = {}
    if mount.is_file():
        info = json.loads(mount.read_text())
        if info["failure"] or not 0 < info["pivot_height"] < 1:
            raise ValueError("incomplete recording or invalid real pivot height")
        calibration = {key: info[key] for key in ("pivot_height", "imu_xyz", "topic")}
    axle = calibration.get("pivot_height", AXLE)
    terrain, origin, image, stats = project(points, trace, axle)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".slam-", dir=dest.parent) as temp:
        folder = Path(temp)
        surfaces = build_volume(folder, points)
        terrain.tofile(folder / "terrain.bin")
        if not cv2.imwrite(str(folder / "map.pgm"), image[::-1]):
            raise IOError("failed to write map.pgm")
        config = dict(image="map.pgm", mode="trinary", resolution=GRID,
                      origin=[*origin.tolist(), 0.], negate=0, occupied_thresh=.65, free_thresh=.196)
        (folder / "map.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
        (folder / "coverage.json").write_text(json.dumps(stats, indent=2) + "\n")
        with (folder / "map.pcd").open("wb") as stream:
            stream.write(("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                          f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                          f"POINTS {len(points)}\nDATA binary\n").encode("ascii"))
            points.tofile(stream)
        meta = dict(version=1, mode="slam", frame="map", width=terrain.shape[1], height=terrain.shape[0],
                    origin=origin.tolist(), resolution=GRID, points=len(points), gates=[],
                    surfaces=surfaces, pivot_height=axle, legacy=calibration, builder=digest(Path(__file__)), sources={},
                    slam_inputs={p: digest(source / p) for p in ("points.npy", "trajectory.csv")},
                    assets={p.name: digest(p) for p in sorted(folder.iterdir())}, coverage=stats)
        (folder / "terrain.json").write_text(json.dumps(meta, indent=2, allow_nan=False) + "\n")
        folder.rename(dest)
    return meta


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source", type=Path)
    ap.add_argument("dest", type=Path)
    args = ap.parse_args()
    result = export(args.source, args.dest)
    print(args.dest, json.dumps(result["coverage"]))
