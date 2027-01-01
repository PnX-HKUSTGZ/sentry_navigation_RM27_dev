"""Compare archived six-gate scores on exactly the same sensor seeds and learned maps.

Read only the small summaries from evaluation/transfer. This is a paired
comparison of the recorded verdicts, not a replacement for reviewing a run.
Select batches explicitly so a targeted replay cannot silently replace a loss.
"""
import argparse
import json
import math
from pathlib import Path
from statistics import median


def select(report, batches):
    by_seed = {}
    runs = set()
    for name in batches:
        rows = report["batches"][name]
        if not rows:
            raise ValueError(f"Empty batch {name}")
        for r in rows:
            seed = r["seed"]
            if seed in by_seed or r["run"] in runs:
                raise ValueError(f"Repeated trial or seed {seed} in {name}")
            if (r["course"], r["actor"], r["goals"]) != ("six_gate", "field_traffic", 13):
                raise ValueError(f"Unexpected circuit for {seed}")
            if not isinstance(r["full_verified"], bool) or not 0 <= r["passed"] <= r["goals"]:
                raise ValueError(f"Inconsistent score for {seed}")
            # Incomplete observer data never implies zero contact.
            if r["contacts"] is not None and (
                    sum(event["samples"] for event in r["contacts"]) != r["overlap_samples"] or
                    not math.isfinite(r["min_vehicle_gap_cm"]) or
                    bool(r["contacts"]) != (r["min_vehicle_gap_cm"] <= 0.)):
                raise ValueError(f"Inconsistent contact evidence for {seed}")
            if r["full_verified"] and not (
                    r["passed"] == 13 and r["contacts"] == [] and
                    r["drive_valid"] and r["field_valid"] and r["timeout"] == 0 and
                    set(r["passages"]) == set(range(6)) and
                    0. < r["elapsed_s"] < math.inf):
                raise ValueError(f"Inconsistent verified lap for {seed}")
            by_seed[seed] = r
            runs.add(r["run"])
    if not by_seed:
        raise ValueError("Select one or more batches")
    return by_seed


def describe(rows):
    verified = [r for r in rows if r["full_verified"]]
    complete = [r for r in rows if r["passed"] == r["goals"]]
    missing = {r["seed"]: sorted(set(range(6)).difference(r["passages"])) for r in complete}
    return dict(trials=len(rows), verified=len(verified),
                completed=len(complete),
                completed_with_six_gates=sum(not gates for gates in missing.values()),
                completed_missing_gates={s: gates for s, gates in missing.items() if gates},
                passed=sum(r["passed"] for r in rows), requested=sum(r["goals"] for r in rows),
                contact_trials=sum(bool(r["contacts"]) for r in rows),
                unknown_contact_trials=sum(r["contacts"] is None for r in rows),
                verified_median_s=round(median(r["elapsed_s"] for r in verified), 6) if verified else None)


def compare(left, right, left_batches, right_batches):
    for field in ("protocol", "protocol_sha256", "sim_revision", "config_sha256"):
        if left[field] != right[field]:
            raise ValueError(f"Different {field}")
    for helper in ("sentry_sensor_model", "sentry_drive_delay", "sentry_joint_recorder"):
        if left["binaries"][helper] != right["binaries"][helper]:
            raise ValueError(f"Different {helper}")
    a, b = select(left, left_batches), select(right, right_batches)
    if a.keys() != b.keys():
        raise ValueError(f"Unpaired seeds {sorted(a.keys() ^ b.keys())}")
    paired = {"both": [], "left_only": [], "right_only": [], "neither": []}
    for seed in sorted(a):
        for key in ("map_sha256", "profile", "real_trace", "backend"):
            if not a[seed][key] or a[seed][key] != b[seed][key]:
                raise ValueError(f"Different or missing {key} for {seed}")
        x, y = a[seed]["full_verified"], b[seed]["full_verified"]
        bucket = "both" if x and y else "left_only" if x else "right_only" if y else "neither"
        paired[bucket].append(seed)
    # Time deltas on successful pairs only. Comparing two independent
    # medians conflates speed with the difficulty of the completed routes.
    delta = [b[s]["elapsed_s"] - a[s]["elapsed_s"] for s in paired["both"]]
    return dict(left=dict(label=left["label"], **describe(a.values())),
                right=dict(label=right["label"], **describe(b.values())),
                verified_seeds=paired,
                paired_median_right_minus_left_s=round(median(delta), 6) if delta else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for side in ("left", "right"):
        parser.add_argument(side, type=Path)
        parser.add_argument("--" + side + "-batches", nargs="+", required=True)
    args = parser.parse_args()
    result = compare(json.loads(args.left.read_text()), json.loads(args.right.read_text()),
                     args.left_batches, args.right_batches)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
