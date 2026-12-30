#!/usr/bin/env python3
"""Compare the default grade preference with the same planner without its grade penalty."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess

import numpy as np

from challenge import from_terrain
from relief import PROMINENCE_M, relief

ROOT = Path(__file__).resolve().parents[2]
MODES = ("control", "preferred")
FIELDS = ("x0", "y0", "yaw0", "x1", "y1", "yaw1")


def requests(folder, seed, sets):
    """Use consecutive random goals. No knowledge of a spawn or a planned path."""
    for i in range(2*sets):
        cross = i % 2 == 1
        size = 4 if cross else 12
        goals, _ = from_terrain(folder, seed+i, size+1, cross_field=cross)
        for n, (a, b) in enumerate(zip(goals, goals[1:])):
            yield dict(seed=seed+i, pair=n+1, pattern="cross" if cross else "regional",
                       **dict(zip(FIELDS, a[1:]+b[1:], strict=True)))


def compare(request, reply):
    row = dict(request, level_graph=reply.get("level_graph"),
               start_offset_m=reply.get("start_offset_m"), goal_offset_m=reply.get("goal_offset_m"))
    for mode in MODES:
        answer = reply.get(mode, reply)
        row[mode+"_error"] = answer["error"]
        if answer["error"]:
            continue
        profile = relief(answer["heights"])
        if not profile:
            raise ValueError("Missing height samples for a successful route")
        for field in ("length_m", "eta_s", "ms", "calls", "grade_m", "passage_grade_m"):
            row[mode+"_"+field] = answer[field]
        row[mode+"_gates"] = " ".join(map(str, answer["gates"]))
        row.update({mode+"_"+k: v for k, v in profile.items()})
    return row


def summarize(rows):
    result = {"requests": len(rows)}
    for mode in MODES:
        result[mode+"_ok"] = sum(not row[mode+"_error"] for row in rows)
    pairs = [row for row in rows if all(not row[mode+"_error"] for mode in MODES)]
    result["paired"] = len(pairs)
    for label, group in (("all", pairs), ("level_graph", [r for r in pairs if r["level_graph"]])):
        result[label] = {"count": len(group)}
        for mode in MODES:
            def values(name):
                return [r[mode+"_"+name] for r in group]
            totals = {name: round(sum(values(name)), 6) for name in
                      ("length_m", "eta_s", "grade_m", "passage_grade_m", "height_variation_m",
                       "height_excess_m", "climbs", "descents", "calls")}
            totals["over_10cm"] = sum(z > .10 for z in values("height_excess_m"))
            totals["p95_ms"] = round(float(np.percentile(values("ms"), 95)), 3) if group else None
            result[label][mode] = totals
        diff = [r["preferred_height_excess_m"] - r["control_height_excess_m"] for r in group]
        result[label]["reduced_over_10cm"] = sum(d < -.10 for d in diff)
        result[label]["increased_over_10cm"] = sum(d > .10 for d in diff)
    return result


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--sample-map", type=Path, help="use the same drawing to sample across priors")
    parser.add_argument("--seed", type=int, default=202761)
    parser.add_argument("--drive-estimate-ms", type=int, default=0, metavar="N",
                        help="extra steering latency used by both route estimates (0 to 40 ms)")
    parser.add_argument("--sets", type=int, default=32, help="12 regional + 4 cross-field pairs per set")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.sets < 1 or args.seed < 0:
        parser.error("sets must be positive and seed nonnegative")
    if not 0 <= args.drive_estimate_ms <= 40:
        parser.error("drive estimate must be in [0, 40] ms")
    source = args.sample_map or args.map
    queries = list(requests(source, args.seed, args.sets))
    binary = Path(os.environ["NAV_BIN"])/"sentry_coverage"
    meta = json.loads((args.map/"terrain.json").read_text())
    if any(digest(args.map/name) != expected for name, expected in meta["assets"].items()):
        parser.error("invalid prior assets")
    payload = "".join(" ".join(str(q[key]) for key in FIELDS)+"\n" for q in queries)
    raw = subprocess.run([binary, args.map, "--profiles", "--drive-estimate-ms",
                          str(args.drive_estimate_ms)], input=payload, text=True,
                         stdout=subprocess.PIPE, check=True)
    rows = [compare(query, json.loads(line)) for query, line in
            zip(queries, raw.stdout.splitlines(), strict=True)]
    stats = summarize(rows)
    stats.update(seed=args.seed, sets=args.sets, prominence_m=PROMINENCE_M,
                 drive_estimate_ms=args.drive_estimate_ms,
                 planner_sha256=digest(binary), terrain_sha256=digest(args.map/"terrain.json"),
                 sample_sha256=digest(source/"terrain.json"),
                 queries_sha256=hashlib.sha256(payload.encode()).hexdigest())
    keys = dict.fromkeys(k for row in rows for k in row)
    args.output.mkdir(exist_ok=True, parents=True)
    with (args.output/"profiles.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(keys))
        writer.writeheader()
        writer.writerows(rows)
    summary = json.dumps(stats, indent=2, allow_nan=False)+"\n"
    (args.output/"profiles.json").write_text(summary)
    print(summary, end="")


if __name__ == "__main__":
    main()
