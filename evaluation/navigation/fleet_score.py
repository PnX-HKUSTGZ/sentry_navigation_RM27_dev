"""Offline RM27 multi-sentry measurements. Run only against saved observer logs."""

import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np
import yaml

from actors import signed_gap, vertices
from fleet import NAMES

RESPONSES = {"PREDICTED_COLLISION", "BRAKING", "YIELD_CROSSING", "BACK_OFF", "YIELD"}


def encounters(distance):
    """One event on entry below 2 m, armed again after exceeding 2.5 m."""
    start = None
    for k, d in enumerate(distance):
        if start is None and d < 2.0:
            start = k
        if start is not None and d > 2.5:
            yield start, k
            start = None
    if start is not None:
        yield start, len(distance)


def score(path, polygon, start=None, end=None, shuttles=False):
    names = NAMES
    if shuttles:
        from scripted_traffic import DENSE, LANES, MEDIUM
        count = len({"pressure": DENSE, "medium": MEDIUM, True: LANES}[shuttles])
        names = ("", *(f"shuttle_{i+1:02d}" for i in range(count)))
    # Include wheel overhang of the validation vehicle, as in actors.Vehicle.
    box = np.array([[-.30, -.26], [.30, -.26], [.30, .26], [-.30, .26]])
    hulls = [polygon] + [box if shuttles else polygon]*(len(names)-1)
    raw = [[] for _ in names]
    states = [[] for _ in names]
    for line in path.read_text().splitlines():
        row = json.loads(line)
        if shuttles and len(row) == 6 and row[0] != 0:
            raw[row[0]].append(row[1:])
        else:
            (raw if len(row) == 5 else states)[row[0]].append(row[1:])
    if any(len(r) < 2 for r in raw) or not all(states[:1] if shuttles else states):
        raise ValueError("Missing pose or navigation samples")
    t0 = max(r[0][0] for r in raw)
    t1 = min(r[-1][0] for r in raw)
    start = t0 if start is None else start
    end = t1 if end is None else end
    if start < t0 - 0.1 or end > t1 + 0.1 or end <= start:
        raise ValueError(f"Incomplete measurement {t0} to {t1}")
    times = np.arange(max(start, t0), min(end, t1), 0.02)
    poses = []
    actions = []
    result = dict(start=start, end=end, vehicles=[], pairs=[], events=[])
    for name, data, obs in zip(names, raw, states):
        t, x, y, a, *height = np.asarray(data).T
        if np.any(np.diff(t) <= 0):
            raise ValueError("Non-monotone truth stream")
        sample = np.column_stack([times] + [np.interp(times, t, v) for v in (x, y, np.unwrap(a))])
        poses.append(sample)
        actions.append([s for s in obs if s[2] in RESPONSES])
        result["vehicles"].append(
            dict(
                name=name or "main",
                max_gap_s=round(float(np.diff(t).max()), 4),
                travel_m=round(float(np.linalg.norm(np.diff(sample[:, 1:3], axis=0), axis=1).sum()), 2),
                untrusted=sum(not s[1] for s in obs if start <= s[0] <= end) if obs else None,
                **({"height_m": [round(float(f(height[0])), 3) for f in (np.min, np.max)]}
                   if height else {}),
            )
        )
    for i, j in combinations(range(len(names)), 2):
        distance = np.linalg.norm(poses[i][:, 1:3] - poses[j][:, 1:3], axis=1)
        # The bounding circles rule out overlap outside this subset.
        near = distance <= max(1.0, distance.min() + 0.4)
        gaps = (
            signed_gap(vertices(hulls[i], poses[i][near]), vertices(hulls[j], poses[j][near]))
            if distance.min() < 1.5
            else []
        )
        r = dict(
            pair=[i, j],
            min_distance=round(float(distance.min()), 4),
            encounters=0,
            with_response=0,
            min_gap=round(float(np.min(gaps)), 4) if len(gaps) else None,
            overlap_samples=int(np.sum(np.asarray(gaps) <= 0)),
        )
        for lo, hi in encounters(distance):
            k = lo + int(np.argmin(distance[lo:hi]))
            responses = {}
            for ego, other in [(i, j), (j, i)]:
                # Require a fresh, spatially matched peer track at the time of action.
                for stamp, ok, reason, _, tracks, _ in actions[ego]:
                    if not ok or not times[lo] - 0.5 <= stamp <= times[hi - 1]:
                        continue
                    for _, x, y, vx, vy, _, ts, _ in tracks:
                        idx = round((ts - times[0]) / 0.02)
                        if (
                            0 <= idx < len(times)
                            and 0 <= stamp - ts < 0.38
                            and np.linalg.norm(poses[other][idx, 1:3] - [x, y]) < 0.65
                        ):
                            responses.setdefault(str(ego), set()).add(reason)
            r["encounters"] += 1
            r["with_response"] += bool(responses)
            result["events"].append(
                dict(
                    pair=[i, j],
                    t=round(float(times[k]), 3),
                    closest=round(float(distance[k]), 3),
                    responses={key: sorted(v) for key, v in responses.items()},
                )
            )
        result["pairs"].append(r)
    return result


if __name__ == "__main__":
    import os

    args = argparse.ArgumentParser()
    args.add_argument("log", type=Path)
    args.add_argument("--start", type=float)
    args.add_argument("--end", type=float)
    mode = args.add_mutually_exclusive_group()
    mode.add_argument("--shuttles", action="store_true")
    mode.add_argument("--pressure", action="store_const", const="pressure")
    mode.add_argument("--medium", dest="pressure", action="store_const", const="medium")
    options = args.parse_args()
    spec = Path(os.environ["RM27_BASE"]) / "config/simulation/minco_params.yaml"
    poly = yaml.safe_load(spec.read_text())["planner_server"]["ros__parameters"]["MincoPlanner"][
        "safety"
    ]["footprint_points"]
    print(
        json.dumps(
            score(options.log, np.asarray(poly).reshape(-1, 2), options.start, options.end, options.pressure or options.shuttles), indent=2
        )
    )
