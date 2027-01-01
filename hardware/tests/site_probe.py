"""Offline geometric cold-start stress test for an existing annotated PGM + PCD.

The raster is used only to choose candidate stations and create a deliberately
flat fixture. No map manifest, ROS node, vehicle output or route is created.
"""

import argparse
import json
import math
from pathlib import Path
import tempfile

import cv2
import numpy as np
from scipy import ndimage as nd
import yaml

from _real_core import Engine
from real_nav.maps import Grid, digest
from real_nav.model import Frame, rz, wrap
from real_nav.volume import surfaces
from real_nav.localization import Registration
from room import V, ROOT, DRIVER_R


def read_points(pcd):
    fields = {}
    with pcd.open("rb") as f:
        for _ in range(24):
            line = f.readline().decode("ascii").strip().split()
            if not line or line[0].startswith("#"):
                continue
            fields[line[0]] = line[1:]
            if line[0] == "DATA":
                break
        if (
            fields["DATA"] != ["binary"]
            or fields["FIELDS"][:3] != ["x", "y", "z"]
            or set(fields["TYPE"]) != {"F"}
            or set(fields["SIZE"]) != {"4"}
            or set(fields["COUNT"]) != {"1"}
        ):
            raise ValueError("The site fixture expects binary float32 PCD")
        pts = np.fromfile(f, dtype="<f4").reshape(-1, len(fields["FIELDS"]))[:, :3].copy()
    return pts[np.isfinite(pts).all(axis=1)]


def local_scan(points, xy, a, theta, seq, rng, obscured):
    c = np.array([*xy, V.base_height])
    mount = np.asarray(V.imu_xyz)
    origin = c + rz(a) @ mount
    imu = c + rz(a + theta) @ mount
    lever = np.asarray(V.calibration["lidar_to_imu_T"])
    delta = points - (imu + rz(a + theta) @ lever)
    d2 = (delta * delta).sum(axis=1)
    keep = (d2 > 0.60**2) & (d2 < 17.0**2)
    if obscured:
        keep &= d2 < 6.0**2
    pts = delta[keep] @ rz(a + theta)
    # Vertical field of view relative to the tilted sensor, in driver coordinates.
    optical = pts @ DRIVER_R
    az = np.arctan2(optical[:, 1], optical[:, 0])
    el = np.arctan2(optical[:, 2], np.hypot(optical[:, 0], optical[:, 1]))
    use = (el > -0.125) & (el < 0.90)
    if obscured:
        use &= abs(az) < 1.29
    # Nearest return per angular cell. Randomize ray phase, not map geometry.
    sectors = np.floor(az[use] / 0.016 + rng.random()) * 256 + np.floor(el[use] / 0.016 + rng.random())
    order = np.argsort(d2[keep][use])
    _, i = np.unique(sectors[order], return_index=True)
    xyz = pts[use][order[i]] + lever
    if len(xyz) > 2300:
        xyz = xyz[rng.choice(len(xyz), 2300, replace=False)]
    xyz += rng.normal(0, 0.006, xyz.shape)
    if obscured and len(xyz):
        # A nearby moving flat obstacle with about one fifth of total returns.
        n = len(xyz) // 4
        lateral = 0.7 * math.sin(seq * 0.25)
        body = rng.uniform([1.45, lateral - 0.29, -0.14], [1.50, lateral + 0.29, 0.32], (n, 3))
        xyz = np.row_stack((xyz, body))
    p = rz(-a) @ (imu - origin)
    r = rz(theta)
    return Frame(10.0 + 0.1 * seq, ("offline-only", 1), seq, p, r, (xyz @ r.T + p).astype("f"))


def test_site(path, count, seed, obscured):
    meta = yaml.safe_load(path.read_text())
    img = path.parent / meta["image"]
    pcd = path.with_suffix(".pcd")
    pts = read_points(pcd)
    rng = np.random.default_rng(seed)
    # All points in the same small geometric cell stay on the same side.
    keys = np.floor(pts / 0.032).astype("i4")
    _, groups = np.unique(keys, axis=0, return_inverse=True)
    group = groups.ravel()
    withheld = (rng.random(group.max() + 1) < 0.30)[group]
    prior, held = pts[~withheld], pts[withheld]
    free = cv2.imread(str(img), cv2.IMREAD_GRAYSCALE)[::-1] > 240
    origin = np.asarray(meta["origin"][:2])
    res = meta["resolution"]
    h, w = free.shape
    grid = Grid(origin, res, np.where(free, 0, -1).astype("i1"), np.zeros((h, w)), np.zeros((h, w)))
    stations = np.column_stack(np.where(nd.distance_transform_edt(free) * res > 0.55))[:, ::-1]
    if not len(stations):
        raise RuntimeError("no eligible stations")
    runs = []
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        volume = surfaces(d, prior, origin, np.array([w, h]) * res)
        meta = dict(
            version=1,
            mode="real",
            frame="map",
            resolution=res,
            width=w,
            height=h,
            origin=origin.tolist(),
            gates=[],
            surfaces=volume,
        )
        (d / "terrain.json").write_text(json.dumps(meta))
        cells = np.zeros((h, w, 4), dtype="<f4")
        cells[:, :, 1] = 10.0
        cells[:, :, 3] = ~free
        cells.tofile(d / "terrain.bin")
        engine = Engine(tmp, V.imu_xyz, False)
        # The query pose is visible only to the sensor generator and scoring.
        for q in range(count):
            xy = origin + res * (stations[rng.integers(len(stations))] + rng.uniform(0.2, 0.8, 2))
            a = float(rng.uniform(-math.pi, math.pi))
            loc = Registration(V, engine, grid)
            trial_rng = np.random.default_rng(seed + 100 + q)
            entry = dict(case=q, xy=xy.tolist(), yaw=a, status="refused")
            for seq in range(1, 74):
                theta = max(0, seq - 12) * math.tau / 60
                f = local_scan(held, xy, a, theta, seq, trial_rng, obscured)
                if len(f.points) < 150:
                    continue
                pose = loc.observe(f)
                if pose is None:
                    continue
                err = float(np.linalg.norm(pose.xy - xy))
                heading = float(abs(math.degrees(wrap(pose.heading - a - theta))))
                entry.update(
                    status=(
                        "mismatch"
                        if err > 0.12 or heading > 3.0
                        else "static" if seq <= 12 else "sweep"
                    ),
                    seq=seq,
                    error_m=err,
                    error_deg=heading,
                )
                break
            entry.update(note=loc.reason or loc.note, last_search_ms=loc.search_ms)
            runs.append(entry)
            print(
                path.stem,
                q,
                entry["status"],
                entry.get("seq", "-"),
                entry.get("error_m", loc.reason),
                flush=True,
            )
    return dict(
        obscured=obscured,
        pgm=img.name,
        pcd=pcd.name,
        pcd_sha256=digest(pcd),
        pgm_sha256=digest(img),
        seed=seed,
        prior=len(prior),
        held_out=len(held),
        runs=runs,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("maps", type=Path, nargs="+")
    p.add_argument("--count", type=int, default=12)
    p.add_argument("--seed", type=int, default=4227)
    p.add_argument("--obscured", action="store_true")
    opt = p.parse_args()
    dst = ROOT / ".work" / ("site_obscured.json" if opt.obscured else "site_probe.json")
    dst.parent.mkdir(exist_ok=True)
    output = []
    for filename in opt.maps:
        output.append(test_site(filename, opt.count, opt.seed, opt.obscured))
        dst.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n")
