"""Offline sensitivity of the sampled gate clearances to entry pose errors."""
import argparse
import hashlib
from itertools import product
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import roof
from clearance import distances


def offsets():
    """Signed displacement along the mapped normal in mm and Z rotation in degrees."""
    yield 0, 0
    for mm in (20, 40, 60, 80):
        for sign in (-1, 1):
            yield mm*sign, 0
    for deg in (.5, 1, 1.5, 2):
        for sign in (-1, 1):
            yield 0, deg*sign
    yield from product((-20, 20), (-1, 1))


def perturb(records, normal, mm, degrees):
    """Rotate a single visit about its first centre, then translate the entire path."""
    normal = np.asarray(normal, dtype=float)
    if (normal.shape != (2,) or not np.isclose(np.linalg.norm(normal), 1.) or
            not len(records) or not np.all(records["gate"] == records["gate"][0])):
        raise ValueError("Expected one crossing and a unit gate normal")
    out = records.copy()
    if degrees:
        change = Rotation.from_euler("z", degrees, degrees=True)
        pivot = records["xyz"][0]
        out["xyz"] = change.apply(records["xyz"]-pivot)+pivot
        out["quat"] = (change*Rotation.from_quat(records["quat"])).as_quat()
    out["xyz"][:, :2] += mm*.001*normal
    return out


def minimum(samples, times):
    measured = np.flatnonzero(samples[:, 1] >= 0)
    if not len(measured) or not np.isfinite(samples).all():
        raise ValueError("Missing CAD measurement")
    i = measured[samples[measured, 0].argmin()]
    return dict(gap_mm=round(float(samples[i, 0])*1000., 6), time_s=float(times[i]),
                part=roof.PARTS[int(samples[i, 2])],
                contacts=int((samples[measured, 0] <= 1.e-7).sum()))


def evaluate(folder, scene, openings, kernel, jobs):
    reference = roof.study(folder, scene, openings, kernel)
    source = (folder/"trace.csv").read_bytes()
    if hashlib.sha256(source).hexdigest() != reference["trace"]:
        raise ValueError("Trace changed during analysis")
    labels, times, flags, valid, states, _ = roof.observations(source, openings)
    samples = np.frombuffer(states, dtype=roof.STATE)
    cases = list(offsets())
    visits = []
    for visit in reference["visits"]:
        gate, name = visit["gate"], visit["name"]
        mask = (labels == name) & (flags == 1 << gate)
        records = samples[mask[valid]]
        if len(records) != visit["samples"] or len(records) < 2:
            raise ValueError(f"Incomplete visit at {name}")
        normal = openings[gate][2]
        shifted = np.concatenate([perturb(records, normal, *case) for case in cases])
        # Keep the original protected samples, joint positions and gate
        # ids. A perturbed point must never disappear from its own audit.
        scores = distances(kernel, *scene[:3], shifted.tobytes(), jobs)
        variants = [dict(roof=minimum(score[:, 1], times[mask]),
                         side=minimum(score[:, 2], times[mask]))
                    for score in scores.reshape(len(cases), len(records), 3, 3)]
        if abs(variants[0]["roof"]["gap_mm"]-visit["variants"][0]["gap_mm"]) > 1.e-5:
            raise ValueError("Nominal roof distance disagrees with the source")
        visits.append(dict(name=name, gate=gate, samples=len(records), variants=variants))
    return dict(**{k: v for k, v in reference.items() if k != "visits"}, visits=visits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", nargs="+", type=Path)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.jobs < 1 or args.output.exists() or args.output.suffix != ".json":
        parser.error("Use a positive job count and a new JSON file")
    sim = Path(os.environ["RM27_BASE"]).parents[1] / "pnx-stimulation/rm_27_stimulation"
    openings = roof.opening_reference()
    scene = roof.build_scene(sim, openings)
    runs = [evaluate(folder, scene, openings, roof.ROOT/".work/clearance", args.jobs)
            for folder in args.trials]
    if len({r["run"] for r in runs}) != len(runs):
        raise ValueError("Duplicate trial")
    result = dict(columns=["lateral_mm", "heading_deg"], assumptions=list(offsets()),
                  model="Rigid rotation about the first protected pose without steering correction",
                  script=roof.sha(Path(__file__)), runs=runs)
    with args.output.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False)+"\n")
    visits = [v for r in runs for v in r["visits"]]
    for i, (mm, deg) in enumerate(offsets()):
        variants = [v["variants"][i] for v in visits]
        hit = sum(bool(v["side"]["contacts"] or v["roof"]["contacts"]) for v in variants)
        print(mm, "mm", deg, "deg", f"{hit}/{len(visits)} visits with contact",
              "minimum side gap", min(v["side"]["gap_mm"] for v in variants), "mm")


if __name__ == "__main__":
    main()
