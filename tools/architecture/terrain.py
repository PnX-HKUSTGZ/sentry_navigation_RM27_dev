"""Downsample the shipped RMUC 2027 map for the offline architecture viewer."""

import json
from pathlib import Path
import struct
import tarfile

MAP = Path(__file__).resolve().parents[2] / "maps/rmuc2027-demo.tar.xz"
STEP = 4
DIGITS = "0123456789ABCDEFGHIJKLMNOPQRSTUV"


def terrain():
    """Return +y rows from y_min. Each base-36 digit stores blocked:1, z:4 (25 mm)."""
    # Read only the first two entries in the shipped archive, without unpacking
    # the heavy localization assets or requiring a simulator installation.
    with tarfile.open(MAP, "r|xz") as archive:
        data = {}
        for entry in archive:
            if entry.name in ("terrain.json", "terrain.bin"):
                data[entry.name] = archive.extractfile(entry).read()
                if len(data) == 2:
                    break
    meta = json.loads(data["terrain.json"])
    w, h = meta["width"], meta["height"]
    grid = list(struct.iter_unpack("<4f", data["terrain.bin"]))  # sentry::Cell
    if len(grid) != w * h:
        raise ValueError("地图栅格与元数据尺寸不匹配")
    cells = []
    for y in range(0, h, STEP):
        for x in range(0, w, STEP):
            block = [grid[j * w + i] for j in range(y, min(y + STEP, h))
                     for i in range(x, min(x + STEP, w))]
            # Preserve narrow walls. The blocked flag is for drawing, not routing.
            blocked = sum(cell[3] for cell in block) * 4 >= len(block)
            z = sorted(cell[0] for cell in block)[len(block) // 2]
            cells.append(DIGITS[16 * blocked + max(0, min(15, round(z / .025)))])
    ox, oy = meta["origin"]
    scale = STEP * meta["resolution"]
    gates = [
        dict(x=round((g["center"][0] - ox) / scale, 3),
             y=round((g["center"][1] - oy) / scale, 3),
             axis=g["axis"], width=round(g["width"] / scale, 3),
             length=round(g["length"] / scale, 3), floor=g["floor"],
             clearance=g["clearance"])
        for g in meta["gates"]
    ]
    return dict(width=(w + STEP - 1) // STEP, height=(h + STEP - 1) // STEP,
                cells="".join(cells), gates=gates, origin=meta["origin"], resolution=scale)
