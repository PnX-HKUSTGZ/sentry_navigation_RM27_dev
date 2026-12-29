#!/usr/bin/env python3
"""Independent, single-scan cold starts. Score only after the matcher exits."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT/".work"
sys.path.insert(0, str(ROOT/"tools"))
from observations import observations
from terrain import sha
from priors import names


def validated_source(trial, terrain):
    source = trial/"survey/observations.bin"
    meta = json.loads((terrain/"terrain.json").read_text())
    if any(sha(terrain/name) != expected for name, expected in meta["assets"].items()):
        raise ValueError("Prior digest mismatch")
    survey_hash = sha(source)
    if json.loads((trial/"trial.json").read_text()).get("observations") != survey_hash:
        raise ValueError("Survey digest mismatch")
    if meta.get("observations") == survey_hash:
        raise ValueError("Hold the evaluation run out of map building")
    return source, survey_hash


def select(path, options):
    # A named course segment must be chosen before scoring. Use only the
    # timestamps of the requested actions, never the measured half-field.
    intervals = [(options.begin, options.end)]
    if options.legs:
        trial = json.loads((options.trial/"trial.json").read_text())
        by_name = {leg["name"]: leg for leg in trial["legs"] if leg.get("status") == "SUCCEEDED"}
        missing = set(options.legs)-by_name.keys()
        if missing:
            raise ValueError("Unknown or incomplete legs "+str(sorted(missing)))
        intervals = [(by_name[k]["start"], by_name[k]["finish"]) for k in options.legs]
    frames = [(a, xyz) for a, xyz in observations(path)
              if any(begin <= a[0] <= end for begin, end in intervals)]
    if not frames:
        raise ValueError("No keyframe within interval")
    selected = np.unique(np.linspace(0, len(frames)-1, min(len(frames), options.samples)).astype(int))
    return [(i, *frames[i]) for i in selected]


def encode(selected, options):
    stamps, payload = [], bytearray()
    for i, header, points in selected:
        tilt = np.array([0., 0., 1.])
        if options.tilt:
            # A separate diagnostic for inclines with an attitude estimate.
            # Only the gravity direction survives. Horizontal pose and yaw
            # cannot be recovered from a gravity vector.
            tilt = Rotation.from_quat(header[5:9]).inv().apply(tilt)
        if options.occlude:
            azimuth = np.arctan2(points[:, 1], points[:, 0])
            sector = (azimuth - i*.517 - np.deg2rad(options.occlusion_phase)
                      + np.pi) % (2*np.pi) - np.pi
            points = points[np.abs(sector) > np.deg2rad(options.occlude)/2]
        stamps.append(header[0])
        payload += np.array([len(points), header[9], options.side, *tilt], dtype="<f8").tobytes()
        payload += points.tobytes()
    return np.asarray(stamps), payload


def prepare(path, options):
    return encode(select(path, options), options)


def run(payload, terrain, backend):
    # Both modes use the same installed binary. A separate CUDA build can
    # survive a later edit and accidentally compare two different matchers.
    prog = Path(os.environ["NAV_BIN"])/"sentry_inspect"
    start = time.monotonic()
    result = subprocess.run([prog, terrain, "batch", backend], input=payload,
                            stdout=subprocess.PIPE, check=True)
    elapsed = time.monotonic()-start
    data = list(map(json.loads, result.stdout.splitlines()))
    if not data or not all(d["backend"] == backend or not d["n"] for d in data):
        raise RuntimeError("Backend unavailable or silent fallback "+str(data[0:1]))
    searched = [d["search_ms"] for d in data if d["n"]]
    times = searched[1:] if len(searched) > 1 else searched
    return data, dict(executable=sha(prog), total_wall_s=elapsed, first_ms=searched[0] if searched else None,
                      median_ms=float(np.median(times)) if times else None,
                      p95_ms=float(np.percentile(times, 95)) if times else None,
                      refine_median_ms=float(np.median([d["refine_ms"] for d in data])))


def score(stamps, data, path):
    with path.open() as trace:
        measured = np.array([[float(r[k]) for k in ("ros_s", "x_m", "y_m", "yaw")]
                             for r in csv.DictReader(trace)])
    i = np.searchsorted(measured[:, 0], stamps).clip(1, len(measured)-1)
    valid = ((stamps >= measured[0, 0]) & (stamps <= measured[-1, 0]) &
             (measured[i, 0]-measured[i-1, 0] < .055))
    # Interpolation in the scoring process is never an input to a query.
    measured[:, 3] = np.unwrap(measured[:, 3])
    reference = np.column_stack([np.interp(stamps, measured[:, 0], x) for x in measured[:, 1:].T])
    estimate = np.array([v["pose"] for v in data])
    accepted = np.array([r["ok"] for r in data]) & valid
    err = np.linalg.norm(estimate[:, :2]-reference[:, :2], axis=1)
    da = np.abs((estimate[:, 3]-reference[:, 2]+np.pi) % (2*np.pi)-np.pi)
    accurate = accepted & (err < .15) & (da < np.deg2rad(5))
    return dict(queries=len(data), scored=int(valid.sum()), accepted=int(accepted.sum()),
                accurate_15cm_5deg=int(accurate.sum()), rejected=int((~accepted & valid).sum()),
                incorrect_accepts=int((accepted & ~accurate).sum()),
                median_m=float(np.median(err[accepted])) if accepted.any() else None,
                p95_m=float(np.quantile(err[accepted], .95)) if accepted.any() else None,
                max_m=float(np.max(err[accepted])) if accepted.any() else None,
                p95_deg=float(np.rad2deg(np.quantile(da[accepted], .95))) if accepted.any() else None,
                max_deg=float(np.rad2deg(np.max(da[accepted]))) if accepted.any() else None,
                wrong_stamps_s=stamps[accepted & ~accurate].tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--map", choices=names(reference=True), metavar="PRIOR", default="coarse")
    parser.add_argument("--backend", choices=["cpu", "cuda", "both"], default="cpu")
    parser.add_argument("--samples", type=int, default=64)
    parser.add_argument("--begin", type=float, default=0.)
    parser.add_argument("--end", type=float, default=1.e6)
    parser.add_argument("--legs", nargs="+", help="select complete, named legs before scoring")
    parser.add_argument("--side", type=int, choices=[-1, 0, 1], default=0)
    parser.add_argument("--occlude", type=float, default=0.)
    parser.add_argument("--occlusion-phase", type=float, default=0.,
                        help="initial azimuth in degrees of a rotating missing sector")
    parser.add_argument("--tilt", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.samples < 1 or not 0. <= args.occlude < 360. or not np.isfinite(args.occlusion_phase):
        parser.error("Invalid number of samples or occlusion angle")
    if args.legs and (args.begin != 0 or args.end != 1.e6):
        parser.error("choose either named legs or a time interval")
    terrain = (WORK/args.map).resolve(strict=True)
    source, survey_hash = validated_source(args.trial, terrain)
    stamps, payload = prepare(source, args)
    summary = dict(map=args.map, map_hash=sha(terrain/"terrain.json"), survey=survey_hash,
                   same_survey=False, tilt_hint=args.tilt, legs=args.legs,
                   side=args.side, removed_deg=args.occlude, phase_deg=args.occlusion_phase,
                   first_s=stamps[0], last_s=stamps[-1])
    previous = None
    for name in ["cuda", "cpu"] if args.backend == "both" else [args.backend]:
        rows, summary[name] = run(payload, terrain, name)
        if previous is not None:
            summary["equivalent"] = all(a[k] == b[k] for a, b in zip(previous, rows)
                                        for k in ("n", "ok", "pose", "quality", "alternative"))
            if not summary["equivalent"]:
                raise RuntimeError("CPU and CUDA results differ")
        if len(rows) != len(stamps):
            raise RuntimeError("Incomplete trial")
        previous = rows
    summary.update(score(stamps, rows, args.trial/"trace.csv"))
    report = json.dumps(summary, indent=2, allow_nan=False)
    print(report)
    if args.output:
        args.output.write_text(report+"\n")


if __name__ == "__main__":
    main()
