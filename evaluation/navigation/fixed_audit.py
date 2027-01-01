"""Score a --fixed-fold demo offline. No ROS or control interfaces."""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np

from localization_audit import aligned


def audit(folder):
    with (folder/"fixed.jsonl").open() as stream:
        states = [json.loads(line) for line in stream]
    moving = [s for s in states if s["phase"] != "IDLE"]
    if not moving or not all(s["fixed_fold"] for s in states):
        raise ValueError("Expected an active fixed-fold trial")
    commands = np.loadtxt(folder/"cmd.csv", ndmin=2)
    with (folder/"traffic.jsonl").open() as stream:
        truth = [s[1:] for s in map(json.loads, stream) if s[0] == 0 and len(s) == 5]
    with (folder/"trace.csv").open() as stream:
        history = list(csv.DictReader(stream))
    rows = [s for s in history if s["phase"] != "IDLE"]
    error = aligned(rows, truth)
    xy = np.linalg.norm(error[:, :2], axis=1)
    t, x, y, yaw = np.asarray(truth).T
    active = (t >= float(rows[0]["t"])) & (t <= float(rows[-1]["t"]))
    log = (folder/"run.log").read_text().splitlines()
    # Only score full stops. A rolling handoff is not a parking sample.
    stops = []
    if not any(line.startswith("PASS ") for line in log):
        goals = [tuple(map(float, re.findall(r"-?\d+\.\d+", line)))
                 for line in log if line.startswith("GOAL  map")]
        arrived = [float(s["pose_t"]) for prev, s in zip(history, history[1:])
                   if s["phase"] == "IDLE" and prev["phase"] != "IDLE"]
        for when, (gx, gy) in zip(arrived[:log.count("ARRIVED")], goals):
            j = np.searchsorted(t, when)
            if 0 < j < len(t) and t[j]-t[j-1] <= .041:
                stops.append(100*np.hypot(np.interp(when, t, x)-gx, np.interp(when, t, y)-gy))
    return dict(
        arrivals=log.count("ARRIVED"), scored_stops=len(stops),
        stop_cm_p95=round(float(np.percentile(stops, 95)), 2) if stops else None,
        stop_cm_max=round(float(max(stops)), 2) if stops else None,
        first_fix_s=next(s["t"] for s in states if s["trusted"]),
        active_s=round(float(rows[-1]["t"])-float(rows[0]["t"]), 3),
        samples=len(rows), untrusted=sum(s["trusted"] != "1" for s in rows),
        matched=int(np.isfinite(xy).sum()),
        xy_cm_p95=round(float(np.nanpercentile(xy, 95)), 2),
        xy_cm_max=round(float(np.nanmax(xy)), 2),
        travel_m=round(float(np.hypot(np.diff(x[active]), np.diff(y[active])).sum()), 2),
        yaw_drift_deg=round(float(np.rad2deg(abs(np.unwrap(yaw[active])-yaw[active][0]).max())), 2),
        commands=len(commands), nonzero_wz=int(np.count_nonzero(commands[:, 3])),
        max_xy_command=round(float(np.linalg.norm(commands[:, 1:3], axis=1).max()), 3),
        spin_or_lift=sum(s["spinning"] or s["upright"] for s in moving),
        unlock_samples=sum(not s["locked"] for s in moving),
        max_roll_deg=round(float(np.rad2deg(max(abs(s["roll"]) for s in moving))), 3),
        exits=sum(s["why"] == "FOLDED_EXIT" for s in states),
        verified_gates=[int(line.split()[1]) for line in log if line.startswith("CLEAR ")],
        laps=[json.loads(line.split(" ", 1)[1]) for line in log if line.startswith("LAP_COMPLETE ")],
        last_event=log[-1])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(audit(parser.parse_args().folder), indent=2, ensure_ascii=False))
