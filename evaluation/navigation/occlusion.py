#!/usr/bin/env python3
"""Repeat held-out single-scan global searches under rotating occluders."""
import argparse
import json
from pathlib import Path

from replay import WORK, encode, run, score, select, sha, validated_source
from priors import names

# Set before running localization. The side comes from the scheduled course
# segments, never from a signed position in the reference trace.
SIDES = {
    -1: ("west_flat", "west_bend", "west_upper", "north_entry"),
    1: ("east_approach", "east_flat", "east_bend", "east_upper", "south_entry"),
}


def conditions(widths, phases):
    if not widths or not phases or not all(0 <= a < 360 for a in [*widths, *phases]):
        raise ValueError("Missing or invalid angular range")
    return [(width, phase) for width in sorted(set(widths))
            for phase in (sorted(set(phases)) if width else [0])]


def summarize(rows):
    groups = {}
    for row in rows:
        key = "unknown_side" if row["side"] == 0 else str(row["removed_deg"])
        entry = groups.setdefault(key, dict(queries=0, scored=0, rejected=0, accepted=0,
                                             incorrect_accepts=0, accurate_15cm_5deg=0,
                                             max_m=None, max_deg=None))
        for field in entry:
            if field.startswith("max_"):
                if row[field] is not None:
                    entry[field] = max(entry[field] or 0., row[field])
            else:
                entry[field] += row[field]
    return groups


def evaluate(trial, terrain, options):
    source, digest = validated_source(trial, terrain)
    trace = trial/"trace.csv"
    groups, timings = [], []
    for side, legs in [*SIDES.items()] + ([(0, None)] if options.unknown_side else []):
        args = argparse.Namespace(trial=trial, legs=legs, begin=0, end=1.e6, samples=options.samples,
                                  tilt=True, side=side)
        frames = select(source, args)
        jobs = conditions(options.widths, options.phases) if side else [(0, 0)]
        # Bound memory independently of the number of tested angles. Every
        # scan has a new pose search. A batch shares only the CUDA context.
        batch = bytearray()
        spans = []
        for k, (width, phase) in enumerate(jobs):
            args.occlude, args.occlusion_phase = width, phase
            stamps, payload = encode(frames, args)
            spans.append((stamps, width, phase))
            batch.extend(payload)
            if len(batch) < 48*1024**2 and k+1 < len(jobs):
                continue
            answers, stats = run(batch, terrain, options.backend)
            if len(answers) != sum(len(times) for times, _, _ in spans):
                raise RuntimeError("Incomplete cold start batch")
            timings.append(stats)
            offset = 0
            for times, angle, start in spans:
                block = answers[offset:offset+len(times)]
                metrics = score(times, block, trace)
                groups.append(dict(side=side, removed_deg=angle, phase_deg=start, **metrics))
                offset += len(times)
            batch.clear()
            spans.clear()
    return dict(run=trial.parent.name+"/"+trial.name, survey=digest, trace=sha(trace),
                summary=summarize(groups), batches=timings, results=groups)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trials", type=Path, nargs="+")
    p.add_argument("--map", required=True, choices=names(), metavar="PRIOR")
    p.add_argument("--backend", choices=["cpu", "cuda"], default="cuda")
    p.add_argument("--samples", type=int, default=128)
    p.add_argument("--widths", type=int, nargs="+", default=[0, 90, 150, 202, 243])
    p.add_argument("--phases", type=int, nargs="+", default=[0, 77, 155, 250])
    p.add_argument("--unknown-side", action="store_true",
                   help="also remove the half-field prior on unmasked exposures from the entire route")
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    terrain = (WORK / args.map).resolve(strict=True)
    if not 1 <= args.samples <= 2048:
        p.error("Expected 1 to 2048 samples per side")
    conditions(args.widths, args.phases)
    trials = [evaluate(trial, terrain, args) for trial in args.trials]
    if len({trial["survey"] for trial in trials}) != len(trials):
        p.error("A survey may only be counted once")
    if len({batch["executable"] for trial in trials for batch in trial["batches"]}) != 1:
        raise RuntimeError("Matcher changed during the experiment")
    report = dict(map=args.map, map_hash=sha(terrain/"terrain.json"), backend=args.backend,
                  sides=SIDES, tilt_hint=True, samples_per_side=args.samples, trials=trials,
                  summary=summarize([row for trial in trials for row in trial["results"]]))
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(json.dumps(report["summary"], allow_nan=False))


if __name__ == "__main__":
    main()
