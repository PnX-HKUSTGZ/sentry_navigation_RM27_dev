#!/usr/bin/env python3
"""Finite, deterministic input-loss matrix on a held-out sensor journal.

Open-loop stress deliberately leaves the rest of the recorded motion intact.
It tests the estimator and cannot establish braking or controller performance.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from retrack import ROOT, compare, recovery, run
from priors import names


def assess(trial, prior, stream, count, durations, cuda=False):
    rows, base = run(trial, prior, [], cuda=cuda)
    base.update(compare(rows, trial/"trace.csv"))
    begin = next(row["t"] for row in rows if row["trusted"] and "pose" in row) + .5
    end = rows[-1]["t"] - max(durations) - 1.
    if end <= begin or min(durations) <= 0.:
        raise ValueError("Not enough recorded data before or after requested losses")
    cases = []
    for start in np.linspace(begin, end, count):
        for d in durations:
            gap = [round(float(start), 2), d]
            replay, stats = run(trial, prior, gap, stream, cuda=cuda)
            for key in ("terrain", "estimator", "journal", "backend"):
                if stats[key] != base[key]:
                    raise ValueError("Inputs changed during replay")
            metrics = compare(replay, trial/"trace.csv")
            outcome = recovery(replay, gap)
            cases.append(dict(at=gap[0], duration=d, missed_scans=stats["dropped"],
                              missed_imu=stats["missed_imu"], missed_joints=stats["missed_joints"],
                              acquisitions=stats["acquisitions"], xy_peak_m=metrics.get("xy_max_m"),
                              xy_rms_m=metrics.get("xy_rmse_m"), **outcome))
    delays = [c["return_after_gap_s"] for c in cases if c["return_after_gap_s"] is not None]
    summary = dict(stream=stream, total=len(cases), recovered=len(delays),
                   bad_recoveries=sum(c["incorrect_after_gap"]>0 for c in cases),
                   watchdog_violations=sum(c["trusted_after_watchdog"]>0 for c in cases),
                   no_recovery=len(cases)-len(delays),
                   p95_recovery_s=float(np.quantile(delays,.95)) if delays else None,
                   max_recovery_s=max(delays, default=None),
                   max_trusted_m=max((c["xy_peak_m"] for c in cases if c["xy_peak_m"] is not None),
                                     default=None))
    return dict(name=trial.parent.name+"/"+trial.name, reference=base, summary=summary, cases=cases)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trial", type=Path)
    p.add_argument("--map", choices=names(reference=True), metavar="PRIOR", required=True)
    p.add_argument("--stream", choices=["lidar","imu","joints","all"], default="lidar")
    p.add_argument("--count", type=int, default=5, help="evenly spaced starting times")
    p.add_argument("--cuda", action="store_true", help="require CUDA for correlation searches")
    p.add_argument("--durations", type=float, nargs="+", default=[.6,1.4,3.2,5.35,8.3])
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    if a.count<1 or not np.isfinite(a.durations).all():
        p.error("invalid intervals")
    results = assess(a.trial, (ROOT/".work"/a.map).resolve(strict=True), a.stream, a.count, a.durations, a.cuda)
    a.output.write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    print(json.dumps(results["summary"], allow_nan=False))


if __name__ == "__main__":
    main()
