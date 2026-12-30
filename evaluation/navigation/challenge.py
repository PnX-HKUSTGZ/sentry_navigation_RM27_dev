"""Generate repeatable off-grid goals before opening the simulator.

Choose either the competition map built from observations or the prior
drawing. No route search or test outcome can change the requests. Save
the source digest and the entire list with the trial.
"""
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt


def ready_after_spawn(status, created, now):
    """Need fresh sensor input after loading a test vehicle in Gazebo."""
    scan = status.get("scan")
    return bool(status.get("trusted") and isinstance(scan, (int, float)) and
                scan > created and -.03 <= now-scan <= .18)


@dataclass(frozen=True)
class VehicleScript:
    """A fixed validation vehicle schedule. Intervals are [start, stop)."""
    x: float
    y: float
    segments: tuple[tuple[float, float, float, float], ...]

    def __post_init__(self):
        if not math.isfinite(self.x) or not math.isfinite(self.y):
            raise ValueError("Invalid vehicle start")
        previous = 0.
        for begin, end, vx, vy in self.segments:
            if not all(map(math.isfinite, (begin, end, vx, vy))) or not previous <= begin < end:
                raise ValueError("Invalid or overlapping motion interval")
            previous = end

    def velocity(self, elapsed):
        for begin, end, vx, vy in self.segments:
            if begin <= elapsed < end:
                return vx, vy
        return 0., 0.


def shuttle(start, end, duration, pause, *windows):
    """Drive out and back on a fixed clock. A window is (start time, round trips)."""
    if not (duration > 0 and pause >= 0 and math.isfinite(pause) and windows):
        raise ValueError("Invalid shuttle schedule")
    vx, vy = ((b-a)/duration for a, b in zip(start, end, strict=True))
    segments = []
    for first, trips in windows:
        if not isinstance(trips, int) or trips < 1:
            raise ValueError("Expected at least one round trip")
        for leg in range(2*trips):
            begin = first + leg*(duration+pause)
            direction = -1 if leg % 2 else 1
            segments.append((begin, begin+duration, direction*vx, direction*vy))
    return VehicleScript(*start, tuple(segments))


def sample_goals(grid, origin, resolution, seed, count, *, cross_field=False):
    if not 1 <= count <= 120 or not 0 <= seed < 2**63:
        raise ValueError("Expected 1 to 120 requests and a nonnegative 63-bit seed")
    rng = np.random.default_rng(seed)
    clear = (grid[:, :, 3] == 0) & (grid[:, :, 1] > 0.41)
    room = distance_transform_edt(np.pad(clear, 1))[1:-1, 1:-1] * resolution
    # Stratify across three thirds of the drawing and both near-wall
    # and more open goals. No route planner or spawn position is queried.
    fraction = (np.arange(clear.shape[1]) + 0.5) / clear.shape[1]
    regions = [fraction < 0.35, (fraction > 0.39) & (fraction < 0.61), fraction > 0.65]
    bands = [room >= 0.59, (room >= 0.46) & (room < 0.59)]
    pool = [[np.argwhere(region & band) for band in bands] for region in regions]
    result = []
    # The standard regional sequence rarely tests a direct transfer
    # between the two outer thirds. Keep that sequence reproducible and
    # add an explicit stress condition. Never select by predicted ETA.
    order = (2, 0) if cross_field else (0, 0, 0, 1, 1, 1, 2, 2, 2, 1, 1, 0)
    for i in range(count):
        candidates = pool[order[i % len(order)]][int(i % 3 == 1)]
        if not len(candidates):
            raise ValueError("No candidate in a requested drawing stratum")
        y, x = candidates[rng.integers(len(candidates))]
        point = np.array(origin) + (np.array([x, y]) + rng.uniform(0.08, 0.92, 2)) * resolution
        angle = rng.uniform(-math.pi, math.pi)
        result.append([f"sample_{i + 1:03d}", *point.tolist(), float(angle)])
    return result


def from_terrain(folder, seed, count, *, cross_field=False):
    source = Path(folder) / "terrain.json"
    meta = json.loads(source.read_text())
    path = source.with_name("terrain.bin")
    if (meta.get("mode") not in {"coarse", "adapted"} or
            hashlib.sha256(path.read_bytes()).hexdigest() != meta["assets"]["terrain.bin"]):
        raise ValueError("Random targets require a valid rough drawing or a surveyed map")
    grid = np.fromfile(path, "<f4").reshape(meta["height"], meta["width"], 4)
    route = sample_goals(grid, meta["origin"], meta["resolution"], seed, count, cross_field=cross_field)
    return route, dict(seed=seed, count=count, mode=meta["mode"],
                       pattern="cross_field" if cross_field else "regional",
                       terrain=hashlib.sha256(source.read_bytes()).hexdigest())
