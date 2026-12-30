"""Live coverage and atomically published PCD/PGM/terrain/registration bundles."""

import hashlib
import json
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy import ndimage as nd

from _real_core import Voxels
from .volume import surfaces

FILES = (
    "map.pcd",
    "map.pgm",
    "map.yaml",
    "terrain.bin",
    "terrain.json",
    "planes.bin",
    "nearest.bin",
    "scores.bin",
    "trajectory.csv",
)


def digest(path):
    with path.open("rb") as stream:
        h = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


@dataclass
class Grid:
    origin: np.ndarray
    res: float
    cells: np.ndarray  # y increases with row, -1 unknown, 0 supported floor, 100 occupied
    floor: np.ndarray = None
    slope: np.ndarray = None

    def index(self, xy):
        return np.floor((xy - self.origin) / self.res).astype(np.int32)

    def inside(self, ij):
        return ((ij >= 0) & (ij < self.cells.shape[::-1])).all(axis=-1)

    def valid(self, xy):
        ij = self.index(xy)
        return self.inside(ij) and self.cells[ij[1], ij[0]] == 0


def raster(points, res, border=0.65):
    low = np.floor((points[:, :2].min(axis=0) - border) / res) * res
    width, height = np.ceil((points[:, :2].max(axis=0) + border - low) / res).astype(int)
    if max(width, height) > 2000 or width * height > 2500000:
        raise ValueError("地图超出栅格范围，请检查里程计")
    grid = Grid(low, res, np.full((height, width), -1, dtype=np.int8))
    x, y = grid.index(points[:, :2]).T
    return grid, (y, x)


def terrain(points, trace, v):
    """Bottom returns constrained by actual support along the driven trajectory.

    Heights come only from returns and wheel-track samples. No PGM white-space
    fills or extrapolation over large unseen strips. Keep uncertain areas blocked.
    """
    res = v.map_resolution
    grid, ij = raster(points, res)
    shape = grid.cells.shape
    contact = np.full(shape, np.inf, np.float32)
    centers = grid.index(trace[:, :2])
    if not grid.inside(centers).all():
        raise ValueError("轨迹超出点云边界")
    contact[centers[:, 1], centers[:, 0]] = trace[:, 2] - v.base_height
    # The actual track is a second floor measurement, including the startup
    # blind spot underneath the vehicle. A measured obstruction still wins.
    distance, near = nd.distance_transform_edt(~np.isfinite(contact), return_indices=True)
    track_height = contact[tuple(near)]
    # The lowest return in an otherwise unobserved column may be the roof of
    # the room. Never feed such a return into the floor median. The full data
    # still participates in the headroom and obstacle tests below.
    floor = np.full(shape, np.inf, np.float32)
    observed_base = trace[:, 2] - v.base_height
    bound = np.minimum(track_height + 0.12 + v.max_slope * distance * res, observed_base.max() + 0.26)
    plausible = points[:, 2] <= bound[ij]
    np.minimum.at(floor, (ij[0][plausible], ij[1][plausible]), points[plausible, 2])
    under = distance * res < 0.235
    below_track = under & (floor < track_height - 0.07)
    floor[under] = track_height[under]
    gap, nearest = nd.distance_transform_edt(~np.isfinite(floor), return_indices=True)
    filled = floor[tuple(nearest)]
    measured = gap * res <= 0.091
    median = nd.median_filter(filled, size=3)
    smooth = nd.gaussian_filter(median, sigma=0.085 / res)
    dy, dx = np.gradient(smooth, res)
    slope = np.hypot(dx, dy)
    # Reject cliff edges, isolated returns, and an abrupt height transition into
    # what could be the top surface of a box or overhead cover.
    step = nd.maximum_filter(median, 3) - nd.minimum_filter(median, 3)
    support = measured & (step < 0.052) & (slope <= v.max_slope)
    support &= np.abs(filled - median) < 0.037
    support &= (distance * res > 0.30) | (np.abs(median - track_height) < 0.06)
    labels, _ = nd.label(support)
    on_track = np.unique(labels[under & support])
    support &= np.isin(labels, on_track[on_track > 0])
    if np.count_nonzero(support) * res * res < 1.0:
        raise ValueError("可确认的地面不足，请慢行补扫，检查雷达方向和安装高度")
    ceiling = np.full(shape, 10.0, np.float32)
    dz = points[:, 2] - median[ij]
    above = dz > 0.042
    np.minimum.at(ceiling, (ij[0][above], ij[1][above]), dz[above])
    obstacle = below_track | (ceiling < v.required_headroom) | (measured & ~support)
    # Also reserve the immediate surroundings of unsupported/occupied cells.
    keep = support & ~obstacle
    padded = nd.distance_transform_edt(keep) * res <= v.static_margin + res * 0.5
    grid.cells[support] = 0
    grid.cells[obstacle | (support & padded)] = 100
    grid.floor, grid.slope = median, slope
    return grid, np.stack((median, ceiling, slope, grid.cells != 0), axis=-1).astype("<f4")


def coverage(grid, trace):
    """Conservative preview of clearance, never used as driving permission."""
    clear = nd.distance_transform_edt(grid.cells == 0) * grid.res
    # 379.1 mm enclosing radius plus half the raster cell's diagonal.
    mask = clear >= 0.3791 + grid.res * 0.707107
    labels, n = nd.label(mask)
    area = grid.res**2
    components = np.bincount(labels.ravel())[1:]
    largest = int(components.max(initial=0)) * area
    idx = grid.index(trace[:, :2])
    x, y = idx.T
    missing = trace[~mask[y, x]]
    if len(missing):
        _, keep = np.unique(np.floor(missing[:, :2] / 0.20), axis=0, return_index=True)
        missing = missing[keep]
    summary = dict(
        floor_m2=round(float(np.count_nonzero(grid.cells == 0) * area), 2),
        center_m2=round(float(mask.sum() * area), 2),
        largest_m2=round(largest, 2),
        checked_frames=int(len(trace)),
        track_clear_fraction=round(float(mask[y, x].mean()), 3),
    )
    return summary, missing[:: max(1, (len(missing) + 399) // 400)]


def inspect_survey(points, trace, vehicle):
    grid, _ = terrain(points, trace, vehicle)
    return coverage(grid, trace)


class Survey:
    def __init__(self, vehicle):
        self.v = vehicle
        self.voxels = Voxels()
        self.trace = []
        self.shift = None
        self.identity = None
        self.sealed = False
        # Incremental 10 cm overview. Its allocation and per-frame work stay
        # bounded independently of the number of voxels in the saved cloud.
        self.low = np.full((760, 760), np.inf, np.float32)
        self.high = np.full_like(self.low, -np.inf)
        self.lo = np.array([760, 760])
        self.hi = np.array([0, 0])

    def add(self, frame):
        if self.sealed:
            return
        if self.identity is None:
            self.identity = frame.identity
            self.shift = self.v.base_height - frame.center(self.v)[2]
        if frame.identity != self.identity:
            raise ValueError("Point-LIO 已重置，不能拼接两次里程计")
        c = frame.center(self.v).copy()
        c[2] += self.shift
        if np.abs(c[:2]).max() > 34 or abs(c[2]) > 2.5 or len(self.trace) >= 36000:
            raise ValueError("轨迹超出本次建图范围")
        xyz = frame.points.copy()
        xyz[:, 2] += self.shift
        self.voxels.add(xyz)
        ij = np.floor(xyz[:, :2] * 10).astype(np.int32) + 380
        keep = ((ij >= 0) & (ij < 760)).all(axis=1) & (xyz[:, 2] > -3.0) & (xyz[:, 2] < 5.0)
        if keep.any():
            idx = ij[keep]
            self.lo = np.minimum(self.lo, idx.min(axis=0))
            self.hi = np.maximum(self.hi, idx.max(axis=0) + 1)
            x, y = idx.T
            z = xyz[keep, 2]
            np.minimum.at(self.low, (y, x), z)
            np.maximum.at(self.high, (y, x), z)
        self.trace.append(c)
        return c

    def preview(self):
        if np.any(self.hi <= self.lo):
            return None
        lower = np.maximum(0, self.lo - 7)
        upper = np.minimum(760, self.hi + 7)
        x, y = lower
        xx, yy = upper
        lo = self.low[y:yy, x:xx]
        hi = self.high[y:yy, x:xx]
        measured = np.isfinite(lo)
        cells = np.full(lo.shape, -1, dtype=np.int8)
        cells[measured] = 0
        # Preview shows raised geometry, including overhead structures.
        # Actual floor/ceiling checks always use the full repeated returns.
        raised = hi > nd.minimum_filter(lo, 7) + 0.065
        cells[measured & (raised | (lo > 0.10))] = 100
        return Grid((lower - 380) * 0.10, 0.10, cells)

    def snapshot(self):
        if len(self.trace) < 12:
            raise ValueError("继续采集，至少需要 12 个有效扫描帧")
        points = self.voxels.points(2)
        if len(points) < 1000:
            raise ValueError("多帧重复观测不足，请扩大覆盖范围")
        return points, np.array(self.trace)

    def save(self, target):
        return seal(target, self.v, *self.snapshot())


def seal(target, vehicle, points, trace):
    target = Path(target).absolute()
    if target.exists():
        raise FileExistsError(f"地图目录已存在 {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=".building-", dir=target.parent))
    try:
        grid, cells = terrain(points, trace, vehicle)
        h, w = grid.cells.shape
        stats, _ = coverage(grid, trace)
        if not stats["center_m2"]:
            raise ValueError("没有足够的整车落脚区域，请换位置补扫地面和障碍边缘")
        cells.tofile(folder / "terrain.bin")
        image = np.choose(grid.cells[::-1].clip(-1, 1) + 1, [205, 254, 0]).astype(np.uint8)
        if not cv2.imwrite(str(folder / "map.pgm"), image):
            raise IOError("无法保存 PGM")
        (folder / "map.yaml").write_text(
            yaml.safe_dump(
                dict(
                    image="map.pgm",
                    mode="trinary",
                    resolution=grid.res,
                    origin=[*grid.origin.tolist(), 0.0],
                    negate=0,
                    occupied_thresh=0.65,
                    free_thresh=0.196,
                )
            )
        )
        n = len(points)
        with (folder / "map.pcd").open("wb") as stream:
            stream.write(
                (
                    f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                    f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
                ).encode()
            )
            points.astype("<f4").tofile(stream)
        np.savetxt(folder / "trajectory.csv", trace, delimiter=",", header="x,y,z", fmt="%.6f")
        volume = surfaces(folder, points, grid.origin, np.array([w, h]) * grid.res)
        (folder / "terrain.json").write_text(
            json.dumps(
                dict(
                    version=1,
                    mode="real",
                    frame="map",
                    width=w,
                    height=h,
                    resolution=grid.res,
                    origin=grid.origin.tolist(),
                    surfaces=volume,
                    gates=[],
                ),
                indent=2,
            )
        )
        metadata = dict(
            version=1,
            geometry=vehicle.geometry(),
            points=n,
            frames=len(trace),
            coverage=stats,
            sha256={name: digest(folder / name) for name in FILES},
        )
        (folder / "manifest.json").write_text(json.dumps(metadata, indent=2))
        if target.exists():
            raise FileExistsError(str(target))
        folder.rename(target)
        return grid
    except BaseException:
        shutil.rmtree(folder, ignore_errors=True)
        raise


def load(target, vehicle):
    target = Path(target)
    info = json.loads((target / "manifest.json").read_text())
    if info["version"] != 1 or info["geometry"] != vehicle.geometry():
        raise ValueError("建图外参或几何参数与当前配置不符")
    for name in FILES:
        if info["sha256"][name] != digest(target / name):
            raise ValueError(f"地图文件已改变 {name}")
    meta = json.loads((target / "terrain.json").read_text())
    h, w = meta["height"], meta["width"]
    a = np.fromfile(target / "terrain.bin", dtype="<f4").reshape(h, w, 4)
    image = cv2.imread(str(target / "map.pgm"), cv2.IMREAD_GRAYSCALE)[::-1]
    cells = np.where(image == 254, 0, np.where(image == 0, 100, -1)).astype(np.int8)
    if not np.array_equal(cells != 0, a[:, :, 3] != 0):
        raise ValueError("地图图层不一致")
    return Grid(np.array(meta["origin"]), meta["resolution"], cells, a[:, :, 0], a[:, :, 2])
