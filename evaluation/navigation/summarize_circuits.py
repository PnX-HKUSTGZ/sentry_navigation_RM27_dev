"""Pool first attempts from matching six-gate archives with explicit batch selection."""
import argparse
import json
from collections import Counter
from pathlib import Path
from statistics import median

from compare_circuits import describe, select


def summarize(reports, batches):
    if not reports or not batches:
        raise ValueError("Select archives and batches")
    reference = reports[0]
    combined = {}
    for report in reports:
        for key in ("commit", "protocol", "protocol_sha256", "sim_revision", "config_sha256", "binaries"):
            if not reference[key] or reference[key] != report[key]:
                raise ValueError(f"Cannot pool different {key}")
        for name, rows in report["batches"].items():
            if name in batches:
                # A replay can have a unique seed in a partial selection.
                # Keep it available to compare_circuits, never as a first
                # attempt in a pool. Older archives name targeted runs
                # "verify" and predate the selection metadata.
                if (report.get("selection", {}).get("paired_reruns_only") or
                        name.startswith(("verify", "rerun"))):
                    raise ValueError(f"Replay {name} must be compared separately")
                if name in combined:
                    raise ValueError(f"Ambiguous batch {name}")
                combined[name] = rows
    missing = set(batches) - combined.keys()
    if missing:
        raise ValueError(f"Missing batches {sorted(missing)}")
    # Reject duplicate run IDs and seeds across the selected archives.
    rows = list(select({"batches": combined}, batches).values())
    modes = {(r["profile"], r["real_trace"], r["backend"]) for r in rows}
    if len(modes) != 1:
        raise ValueError("Sensor or compute mode changed")
    for row in rows:
        if row["passed"] == row["goals"] and "credited_passages" in row:
            if (row["credited_passages"] != row["passages"] or
                    row["circuit_passed"] != (set(row["passages"]) == set(range(6)))):
                raise ValueError(f"Check circuit evidence for {row['seed']}")
    passing = [r for r in rows if r["full_verified"]]
    result = describe(rows)
    result["batches"] = {name: describe(combined[name]) for name in batches}
    result["timeout_targets"] = dict(Counter(r["timeout_target"] for r in rows if r["timeout"]))
    result["verified_metrics"] = None
    if passing:
        result["verified_metrics"] = dict(
            median_xy_rmse_cm=median(r["xy_rmse_cm"] for r in passing),
            worst_endpoint_cm=max(r["max_endpoint_cm"] for r in passing),
            min_vehicle_gap_cm=min(r["min_vehicle_gap_cm"] for r in passing))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archives", type=Path, nargs="+")
    parser.add_argument("--batches", nargs="+", required=True)
    args = parser.parse_args()
    result = summarize([json.loads(path.read_text()) for path in args.archives], args.batches)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
