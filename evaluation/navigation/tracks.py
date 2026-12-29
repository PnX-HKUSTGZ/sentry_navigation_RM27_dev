#!/usr/bin/env python3
"""Rescore a tracker using only the time-ordered boxes visible in sensor logs."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

from report import sha, tracking_quality


def replay(folder, program):
    rows = list(map(json.loads, (folder / "status.jsonl").read_text().splitlines()))
    if any("detections" not in row for row in rows):
        raise ValueError("A trial with logged detections is required")
    # No reference, historical decision or estimated velocity enters the
    # tracker. Status is sampled, so gaps are retained and counted.
    scans = {row["scan"]: row["detections"] for row in rows if row["scan"] > 0}
    if not scans:
        raise ValueError("No timestamped detections")
    batch = "".join(json.dumps(s, separators=(",", ":")) + "\n" for s in sorted(scans.items()))
    launch = subprocess.run([program, "tracks"], input=batch.encode(), stdout=subprocess.PIPE, check=True)
    estimates = list(map(json.loads, launch.stdout.splitlines()))
    if len(estimates) != len(scans):
        raise ValueError("Incomplete tracker output")
    # Reference times and positions are loaded only after the estimator exited.
    sources = list(folder.glob("actor*.csv"))
    if not sources:
        raise ValueError("No scored vehicle")
    return dict(
        run=folder.parent.name + "/" + folder.name,
        program=sha(program),
        inputs=hashlib.sha256(batch.encode()).hexdigest(),
        reference={file.name: sha(file) for file in sources},
        scans=len(scans),
        gaps=sum(b-a > .15 for a, b in zip(sorted(scans), sorted(scans)[1:])),
        original=tracking_quality(folder, rows, len(sources)),
        replay=tracking_quality(folder, estimates, len(sources)),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    executable = Path(os.environ["NAV_BIN"]) / "sentry_inspect"
    records = [replay(folder, executable) for folder in args.trials]
    report = json.dumps(records, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(report)
    else:
        print(report, end="")


if __name__ == "__main__":
    main()
