#!/usr/bin/env python3
"""Run the estimator from a sensor journal and only then load scoring data."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
from terrain import sha
from priors import names


def run(folder, prior, gap, stream="lidar", *, cuda=False, perception=False):
    program = Path(os.environ["NAV_BIN"])/"sentry_retrack"
    source = folder/"sensors.bin"
    generation = prior.resolve(strict=True)
    args = [program, generation, source] + [str(v) for v in gap] + ([stream] if gap else [])
    if cuda:
        args.append("--cuda")
    if perception:
        args.append("--perception")
    data = subprocess.run(args, stdout=subprocess.PIPE, check=True)
    rows = list(map(json.loads, data.stdout.splitlines()))
    # The launched program has already exited here.
    trial = json.loads((folder/"trial.json").read_text())
    if sha(source) != trial["journal"]:
        raise ValueError("Recording mismatch")
    meta = json.loads((generation/"terrain.json").read_text())
    if any(sha(generation/k) != v for k, v in meta["assets"].items()):
        raise ValueError("Prior digest mismatch")
    if meta.get("observations") and meta["observations"] == trial.get("observations"):
        raise ValueError("Hold the evaluation run out of map building")
    if cuda and (not rows or any(r.get("backend") != "cuda" for r in rows)):
        raise ValueError("Unverified CUDA backend")
    result = dict(estimator=sha(program), map=prior.name, terrain=sha(generation/"terrain.json"),
                  backend=rows[-1].get("backend", "cpu"),
                  full_scans=sum(bool(r.get("full_scan")) for r in rows),
                  journal=sha(source), gap=gap, frames=len(rows), stream=stream,
                  missed_imu=rows[-1]["missed_imu"], missed_joints=rows[-1]["missed_joints"],
                  dropped=sum(r["dropped"] for r in rows), acquisitions=rows[-1]["acquisitions"])
    if perception:
        from report import tracking_quality
        timing = [r["perception_ms"] for r in rows if "perception_ms" in r]
        if not timing:
            raise ValueError("No perception frames")
        references = sorted(folder.glob("actor*.csv"))
        raw = sum(r.get("full_scan", False) for r in rows if "perception_ms" in r)
        result.update(perception_frames=len(timing), full_perception_frames=raw,
                      all_perception_points=raw == len(timing),
                      perception_p95_ms=float(np.percentile(timing, 95)),
                      references={r.name: sha(r) for r in references},
                      actors=tracking_quality(folder, rows, len(references)) if references else [])
    return rows, result


def compare(rows, path):
    with path.open() as f:
        reference = np.array([[float(r[k]) for k in ("ros_s", "x_m", "y_m", "z_m", "yaw")] for r in csv.DictReader(f)])
    if len(reference) < 2:
        raise ValueError("No scored trajectory")
    reference = reference[np.r_[True, np.diff(reference[:, 0]) > 0]]
    reference[:, 4] = np.unwrap(reference[:, 4])
    stamp = np.asarray([r["t"] for r in rows])
    i = np.searchsorted(reference[:, 0], stamp).clip(1, len(reference)-1)
    scorable = ((stamp>=reference[0, 0]) & (stamp<=reference[-1, 0]) &
                (reference[i, 0]-reference[i-1, 0]<.055))
    xyz = np.column_stack([np.interp(stamp, reference[:, 0], col) for col in reference[:, 1:].T])
    valid = np.array([r["trusted"] and "pose" in r for r in rows]) & scorable
    if not valid.any():
        return dict(scored=int(scorable.sum()), tracked=0)
    difference = np.array([r.get("pose", [0.]*4) for r in rows])-xyz
    error = np.linalg.norm(difference[:, :2], axis=1)
    yaw = np.rad2deg((difference[:, 3]+np.pi)%(2*np.pi)-np.pi)
    peak = int(np.nanargmax(np.where(valid, error, np.nan)))
    for k in np.where(valid)[0]:
        rows[k]["error_m"] = error[k]
        rows[k]["yaw_error_deg"] = yaw[k]
    return dict(scored=int(scorable.sum()), tracked=int(valid.sum()),
                xy_rmse_m=float(np.sqrt(np.mean(error[valid]**2))),
                xy_p95_m=float(np.quantile(error[valid], .95)), xy_max_m=float(error[peak]),
                peak_stamp=stamp[peak], yaw_p95_deg=float(np.quantile(abs(yaw[valid]), .95)),
                registration_p95_ms=float(np.quantile([r["ms"] for r in rows if r["trusted"]], .95)))


def recovery(rows, gap):
    after = sum(gap)
    matched = [r for r in rows if r["t"]>=after and r["trusted"] and "pose" in r]
    scored = [r for r in matched if "error_m" in r]
    refused = [r for r in rows if gap[0] <= r["t"] < after and not r["trusted"]]
    unsafe = [r for r in rows if gap[0]+.36 < r["t"] < after and r["trusted"]]
    return dict(return_after_gap_s=matched[0]["t"]-after if matched else None,
                max_after_gap_m=max((r["error_m"] for r in scored), default=None),
                untrusted_samples=len(refused), trusted_after_watchdog=len(unsafe),
                tail_reason=rows[-1]["reason"], after_gap_tracked=len(scored),
                incorrect_after_gap=sum(1 for r in scored
                                        if r["error_m"]>=.15 or abs(r["yaw_error_deg"])>=5.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--map", choices=names(reference=True), metavar="PRIOR", required=True)
    parser.add_argument("--gap", nargs=2, type=float, default=[], metavar=("START", "LENGTH"))
    parser.add_argument("--stream", choices=["lidar", "imu", "joints", "all"], default="lidar")
    parser.add_argument("--cuda", action="store_true", help="require CUDA for correlation searches")
    parser.add_argument("--perception", action="store_true", help="also redetect and track from raw scans")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--detail", type=Path)
    args = parser.parse_args()
    if args.stream!="lidar" and not args.gap:
        parser.error("--stream requires a gap")
    rows, metrics = run(args.trial, ROOT/".work"/args.map, args.gap, args.stream,
                        cuda=args.cuda, perception=args.perception)
    metrics.update(compare(rows, args.trial/"trace.csv"))
    if args.gap:
        metrics.update(recovery(rows, args.gap))
    report = json.dumps(metrics, indent=2, allow_nan=False)
    print(report)
    if args.output:
        args.output.write_text(report+"\n")
    if args.detail:
        args.detail.write_text("".join(json.dumps(r, separators=(",", ":"))+"\n" for r in rows))


if __name__ == "__main__":
    main()
