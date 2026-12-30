#!/usr/bin/env python3
"""Pair the preferred routes of two planner versions on identical terrain and queries."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from route_profiles import FIELDS, digest

PROTOCOL = ("seed", "sets", "requests", "queries_sha256", "prominence_m",
            "terrain_sha256", "sample_sha256", "drive_estimate_ms")
IDENTITY = ("seed", "pair", "pattern", *FIELDS)
METRICS = ("height_excess_m", "eta_s", "length_m")


def read(folder):
    meta = json.loads((folder / "profiles.json").read_text())
    # Older planners only produced the zero-delay profile.
    meta.setdefault("drive_estimate_ms", 0)
    path = folder / "profiles.csv"
    with path.open(newline="") as source:
        rows = list(csv.DictReader(source))
    if len(rows) != meta["requests"] or len(rows) != meta["sets"] * 16:
        raise ValueError(f"Incomplete request set in {folder}")
    payload = "".join(" ".join(row[k] for k in FIELDS) + "\n" for row in rows)
    if hashlib.sha256(payload.encode()).hexdigest() != meta["queries_sha256"]:
        raise ValueError(f"Query digest mismatch in {folder}")
    meta["csv_sha256"] = digest(path)
    return meta, rows


def metrics(row):
    values = tuple(float(row["preferred_" + name]) for name in METRICS)
    if not all(math.isfinite(v) and v >= 0. for v in values):
        raise ValueError("Invalid route metric")
    return values


def summarize(pairs):
    def totals(rows):
        return dict(over_10cm=sum(h > .10 for h, _, _ in rows),
                    eta_over_25s=sum(t > 25. for _, t, _ in rows),
                    **{name: round(math.fsum(r[i] for r in rows), 6)
                       for i, name in enumerate(METRICS)})

    return dict(paired=len(pairs),
                before=totals([a for a, _ in pairs]), after=totals([b for _, b in pairs]),
                reduced_over_10cm=sum(a[0]-b[0] > .10 for a, b in pairs),
                increased_over_10cm=sum(b[0]-a[0] > .10 for a, b in pairs),
                new_over_25s=sum(a[1] <= 25. < b[1] for a, b in pairs),
                back_within_25s=sum(b[1] <= 25. < a[1] for a, b in pairs),
                slower_over_2s=sum(b[1]-a[1] > 2. for a, b in pairs))


def compare(previous, current):
    a, old = previous
    b, new = current
    for key in PROTOCOL:
        if a[key] != b[key]:
            raise ValueError(f"Profile protocol mismatch for {key}")
    lost = gained = both_failed = 0
    all_pairs, level_pairs = [], []
    for x, y in zip(old, new, strict=True):
        if any(x[k] != y[k] for k in IDENTITY):
            raise ValueError("Mismatched route identity")
        if x["preferred_error"] or y["preferred_error"]:
            if not x["preferred_error"]:
                lost += 1
            elif not y["preferred_error"]:
                gained += 1
            else:
                both_failed += 1
            continue
        if x["level_graph"] != y["level_graph"] or x["level_graph"] not in ("True", "False"):
            raise ValueError("Mismatched level graph")
        pair = (metrics(x), metrics(y))
        all_pairs.append(pair)
        if x["level_graph"] == "True":
            level_pairs.append(pair)
    return dict(**{k: a[k] for k in PROTOCOL},
                planners=[v["planner_sha256"] for v in (a, b)],
                csv_sha256=[v["csv_sha256"] for v in (a, b)],
                lost=lost, gained=gained, both_failed=both_failed,
                all=summarize(all_pairs), level_graph=summarize(level_pairs))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(read(args.before), read(args.after)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
