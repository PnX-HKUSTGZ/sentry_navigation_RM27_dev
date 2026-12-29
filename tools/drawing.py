"""Create a deliberately incomplete navigation drawing from the coarse cache.

This workload never reads or writes Gazebo files. Keep it separate from the
ordinary coarse survey so both inputs can be compared on the same world.
"""

import json
from pathlib import Path

import numpy as np

from terrain import sha, surfaces


def warp(x, y):
    # Smooth displacement also used in the coarse point sample.
    return 0.048 * np.sin(0.61 * y + 0.45 * x), 0.052 * np.cos(0.52 * x - 0.23 * y)


def build(prior, output):
    m = json.loads((prior / "terrain.json").read_text())
    if m["mode"] != "coarse" or any(
        sha(prior / name) != check for name, check in m["assets"].items()
    ):
        raise ValueError("Expected an intact coarse cache")
    shape = m["height"], m["width"]
    res, (ox, oy) = m["resolution"], m["origin"]
    raw = np.fromfile(prior / "terrain.bin", "<f4").reshape(*shape, 4)
    y, x = np.indices(shape)
    px, py = ox + (x + 0.5) * res, oy + (y + 0.5) * res
    dx, dy = warp(px, py)
    grid = raw[
        np.clip(y - np.rint(dy / res).astype(int), 0, shape[0] - 1),
        np.clip(x - np.rint(dx / res).astype(int), 0, shape[1] - 1),
    ].copy()
    grid[[0, -1], :, 3] = grid[:, [0, -1], 3] = 1.0
    for g in m["gates"]:
        center = np.asarray(g["center"])
        g["center"] = (center + res * np.rint(np.array(warp(*center)) / res)).tolist()
        g["clearance"] = round(g["clearance"], 2)
        g["floor"] = round(g["floor"], 2)

    # Surveying error in the drawing only. Erase a large circular feature
    # and draw an absent crate. Both are in the west half and on flat ground.
    missing = np.array([-11.55, 1.70])
    radius = 1.13
    crate = np.array([-8.85, 3.36])
    half = np.array([0.26, 0.23])
    height = 0.48
    absent = np.hypot(px - missing[0], py - missing[1]) <= radius
    false = (np.abs(px - crate[0]) <= half[0]) & (np.abs(py - crate[1]) <= half[1])
    if (grid[false, 3] > 0).any() or not (grid[absent, 3] > 0).any():
        raise ValueError("Wrong field for drawing experiment")
    grid[absent] = [0.0, 5.0, 0.0, 0.0]
    grid[false] = [0.0, 0.05, 0.0, 1.0]
    cloud = np.fromfile(prior / "planes.bin", "<f4").reshape(-1, 7)[:, :3]
    cloud = cloud[
        (np.linalg.norm(cloud[:, :2] - missing, axis=1) > radius)
        & (np.abs(cloud[:, :2] - crate) > half).any(axis=1)
    ]
    floor = np.column_stack((px[absent], py[absent], np.zeros(absent.sum())))[::4]
    wall = []
    for axis in range(2):
        for side in (-1.0, 1.0):
            u, z = np.meshgrid(
                np.linspace(-half[1 - axis], half[1 - axis], 7), np.linspace(0.06, height, 7)
            )
            xyz = np.column_stack((np.full(u.size, side * half[axis]), u.ravel(), z.ravel()))
            if axis:
                xyz = xyz[:, [1, 0, 2]]
            xyz[:, :2] += crate
            wall.append(xyz)
    points = np.vstack([cloud, floor, *wall]).astype("<f4")
    output.mkdir(parents=True, exist_ok=True)
    grid.astype("<f4").tofile(output / "terrain.bin")
    field = surfaces(output, points, 16)
    m.update(
        surfaces=field,
        points=len(points),
        assets={n: sha(output / n) for n in m["assets"]},
        drawing_builder=sha(Path(__file__)),
        drawing_source=sha(prior / "terrain.json"),
    )
    (output / "terrain.json").write_text(json.dumps(m, indent=2, allow_nan=False) + "\n")
    print("Drawing", len(points), "points", len(m["gates"]), "passages", output)


if __name__ == "__main__":
    work = Path(__file__).resolve().parents[1] / ".work"
    build(work / "coarse", work / "drawing")
