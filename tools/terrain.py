#!/usr/bin/env python3
"""Build the navigation prior from the **read-only** RMUC2027 ROS map and PCD.

The cache is a navigation product. It is never installed into the simulator.
All grids are indexed [y,x] in map coordinates with the first row at y_min.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy import ndimage as nd


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_xyz(path):
    with path.open("rb") as f:
        header = {}
        for line in f:
            words = line.decode("ascii").split()
            if not words or words[0].startswith("#"):
                continue
            header[words[0]] = words[1:]
            if words[0] == "DATA":
                break
        if any(
            header.get(k) != v.split()
            for k, v in {
                "FIELDS": "x y z",
                "SIZE": "4 4 4",
                "COUNT": "1 1 1",
                "TYPE": "F F F",
                "DATA": "binary",
            }.items()
        ):
            raise ValueError("Expected binary XYZ PCD in map frame")
        cloud = np.fromfile(f, "<f4").reshape(int(header["POINTS"][0]), 3)
        if not np.isfinite(cloud).all():
            raise ValueError("Non-finite prior")
        return cloud


def project(xyz, shape, origin, resolution, elevation, free):
    """Recover support, slope and headroom, retaining the lower traversable layer."""
    h, w = shape
    x, y = np.floor((xyz[:, :2] - origin) / resolution).astype(int).T
    valid = (x >= 0) & (y >= 0) & (x < w) & (y < h)
    x, y, z = x[valid], y[valid], xyz[valid, 2]
    low = np.full(shape, np.inf, dtype=np.float32)
    np.minimum.at(low, (y, x), z)
    # Fill sampling holes only on free prior cells, with nearby surface evidence.
    observed = low < 0.34
    dist, nn = nd.distance_transform_edt(~observed, return_indices=True)
    ground = nd.median_filter(low[tuple(nn)], size=3)
    # Known elevation may refer to the top of a collision proxy, a few mm above
    # its visual surface. Keep it as a support cue, not a vertical obstacle.
    known = np.isfinite(elevation)
    agree = known & (np.abs(ground - elevation) < 0.035)
    ground[agree] = 0.65 * ground[agree] + 0.35 * (elevation[agree] - 0.009)
    ground[known & (dist > 2)] = elevation[known & (dist > 2)]
    support = free & (known | (dist <= 1.5))
    # Height jumps are not ramps. Check adjacent support, including drop-offs.
    edge = np.zeros(shape, bool)
    for axis in (0, 1):
        jump = (
            (np.abs(ground - np.roll(ground, 1, axis)) > 0.048)
            & support
            & np.roll(support, 1, axis)
        )
        edge |= jump | np.roll(jump, -1, axis)
    slope = np.hypot(*np.gradient(nd.gaussian_filter(ground, 1.15), resolution))
    dz = z - ground[y, x]
    ceiling = np.full(shape, 5.0, dtype=np.float32)
    high = dz > 0.049
    np.minimum.at(ceiling, (y[high], x[high]), dz[high])
    # Wheel radius 80 mm, folded height 240 mm. The rover cannot ignore any
    # side obstacle below its folded top. Never infer that unknown is free.
    blocked = (~support) | edge | (slope > 0.50) | (ceiling < 0.243)
    blocked[[0, -1], :] = True
    blocked[:, [0, -1]] = True
    return ground, ceiling, slope, blocked


def gates_from_roofs(ground, ceiling, blocked, origin, res):
    """Detect transverse low beams and fit each pair of jambs in the prior."""
    # RMUC2027 beams run along a principal axis. Estimate the passage direction
    # from beam aspect ratio. Merge small sampling gaps *only* for roof detection.
    low = (ceiling <= 0.397) & ~blocked
    regions, _ = nd.label(nd.binary_closing(low, np.ones((3, 3))))
    gates = []
    for label, (sy, sx) in enumerate(nd.find_objects(regions), 1):
        iy, ix = np.where(regions == label)
        if len(ix) < 12:
            continue
        along_x = (sy.stop - sy.start) > (sx.stop - sx.start)
        a, b = (ix, iy) if along_x else (iy, ix)
        if np.ptp(b) < 0.48 / res or np.ptp(a) > 0.65 / res:
            continue
        lo, hi = int(min(a)), int(max(a))
        mid = int(np.median(b))
        cells = blocked if along_x else blocked.T
        profile = np.mean(cells[:, lo : hi + 1], axis=1) >= 0.5
        if profile[mid]:
            continue
        left = np.flatnonzero(profile[:mid])
        right = np.flatnonzero(profile[mid:])
        if len(left) == 0 or len(right) == 0:
            continue
        edge1, edge2 = left[-1] + 1, mid + right[0]
        width = (edge2 - edge1) * res
        if not 0.66 <= width < 1.50:
            continue
        centre = np.array([(lo + hi + 1) * 0.5, (edge1 + edge2) * 0.5])
        pos = origin + (centre if along_x else centre[::-1]) * res
        gates.append(
            dict(
                center=pos.tolist(),
                axis=[1, 0] if along_x else [0, 1],
                length=(hi - lo + 1) * res,
                width=width,
                floor=float(np.median(ground[iy, ix])),
                clearance=float(np.min(ceiling[iy, ix])),
            )
        )
    return gates


def surfaces(folder, points, neighbors=14):
    """Build a bounded nearest-plane lookup and a 3-D correlation field."""
    from scipy.spatial import cKDTree

    cell = 0.08
    base = np.array([-15.36, -6.72, -0.4])
    shape = np.array([384, 208, 52])
    idx = np.floor((points - base) / cell).astype(np.int32)
    use = ((idx >= 0) & (idx < shape)).all(axis=1)
    flat = np.ravel_multi_index(idx[use].T[::-1], shape[::-1])
    locations, ids = np.unique(flat, return_inverse=True)
    centres = np.stack([np.bincount(ids, v) for v in points[use].T], axis=1)
    centres /= np.bincount(ids)[:, None]
    # Fit normals on the original samples, including sub-cell geometry.
    tree = cKDTree(points)
    planes = np.empty((len(centres), 7), dtype="<f4")
    for start in range(0, len(planes), 16000):
        subset = centres[start : start + 16000]
        _, index = tree.query(subset, k=neighbors, workers=4)
        window = points[index].astype(float)
        centroid = window.mean(axis=1)
        window -= centroid[:, None]
        eigen, axes = np.linalg.eigh(window.transpose(0, 2, 1) @ window)
        quality = np.clip(1.0 - 3.5 * eigen[:, 0] / np.maximum(eigen[:, 1], 1.0e-8), 0.04, 1.0)
        planes[start : start + len(subset)] = np.column_stack((subset, axes[:, :, 0], quality))
    planes.tofile(folder / "planes.bin")
    indices = np.full(tuple(shape[::-1]), -1, dtype=np.int32)
    indices.flat[locations] = np.arange(len(planes))
    distance, nn = nd.distance_transform_edt(indices < 0, return_indices=True)
    nearest = indices[tuple(nn)]
    nearest[distance > 6] = -1
    nearest.astype("<i4").tofile(folder / "nearest.bin")
    score = np.rint(255 * np.exp(-0.5 * (distance * cell / 0.145) ** 2)).astype(np.uint8)
    score.tofile(folder / "scores.bin")
    return dict(
        origin=base.tolist(),
        size=shape.tolist(),
        resolution=cell,
        count=len(planes),
        neighbors=neighbors,
    )


def build(base, folder, coarse=False):
    yaml_path = base / "map/simulation/RMUC2027.yaml"
    config = yaml.safe_load(yaml_path.read_text())
    info = config["ground_elevation"]["grid"]
    image, elevation_path = [yaml_path.parent / p for p in (config["image"], info["image"])]
    pcd = base / "pcd/simulation/RMUC2027.pcd"
    raw = cv2.imread(str(image), -1)[::-1]
    elev = cv2.imread(str(elevation_path), -1)[::-1]
    elevation = np.where(elev != info["no_data"], elev * info["scale"] + info["offset"], np.nan)
    if config["mode"] != "trinary" or raw.shape != elev.shape or config["origin"][2] != 0:
        raise ValueError("Unexpected frozen map geometry")
    origin, res = np.array(config["origin"][:2]), float(config["resolution"])
    free = (raw / 255.0 if config["negate"] else 1.0 - raw / 255.0) < config["free_thresh"]
    points = read_xyz(pcd)
    ground, ceiling, slope, blocked = project(points, raw.shape, origin, res, elevation, free)
    gates = gates_from_roofs(ground, ceiling, blocked, origin, res)
    mode = "coarse" if coarse else "reference"
    if coarse:
        # Deterministic survey exercise. Degrade only the drawing consumed by
        # navigation. No modification of the world, its map files or the sensors.
        points = points.copy()
        x, y, z = points.copy().T
        points[:, 0] += 0.048 * np.sin(0.61 * y + 0.45 * x)
        points[:, 1] += 0.052 * np.cos(0.52 * x - 0.23 * y)
        points[:, 2] += 0.014 * np.sin(0.75 * x + 0.28 * y)
        _, keep = np.unique(np.round(points / 0.105), axis=0, return_index=True)
        points = points[keep]
        ground = np.round(ground / 0.05) * 0.05
    folder.mkdir(exist_ok=True, parents=True)
    # Sparse drawings need a wider normal estimate near roof edges.
    # This affects the cached planes only, leaving the online lookup fixed.
    surfels = surfaces(folder, points, 16 if coarse else 14)
    np.dstack([ground, ceiling, slope, blocked]).astype("<f4").tofile(folder / "terrain.bin")
    meta = dict(
        version=1,
        mode=mode,
        surfaces=surfels,
        frame="map",
        origin=origin.tolist(),
        resolution=res,
        width=raw.shape[1],
        height=raw.shape[0],
        points=len(points),
        gates=gates,
        sources={
            p.name: sha(p)
            for p in [
                yaml_path,
                image,
                elevation_path,
                pcd,
                pcd.with_name("RMUC2027_manifest.json"),
            ]
        },
        assets={
            p: sha(folder / p) for p in ["terrain.bin", "planes.bin", "nearest.bin", "scores.bin"]
        },
        builder=sha(Path(__file__)),
    )
    (folder / "terrain.json").write_text(json.dumps(meta, indent=2, allow_nan=False) + "\n")
    print(mode, len(points), "points,", len(gates), "low passages", folder)
    return meta


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("base", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--coarse", action="store_true")
    args = ap.parse_args()
    build(args.base, args.output, args.coarse)
