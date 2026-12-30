"""Re-score sampled roof geometry under explicit, uncalibrated pose errors."""
import argparse
from itertools import product
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import roof


def offsets():
    """(lost clearance mm, base roll/pitch mrad, yaw/roll encoder offsets mrad)."""
    for axis in range(4):
        for sign in (-5, 5):
            bias = [0, 0, 0, 0]
            bias[axis] = sign
            yield (0, *bias)
    for bias in product((-5, 5), repeat=4):
        yield (3, *bias)


def perturb(records, case):
    """Rotate in the local chassis axes, raise in world Z, retain the gate mask."""
    height, roll, pitch, turret, hinge = case
    changed = records.copy()
    local = Rotation.from_euler("xyz", [roll*.001, pitch*.001, 0.])
    changed["quat"] = (Rotation.from_quat(records["quat"]) * local).as_quat()
    changed["xyz"][:, 2] += height*.001
    changed["joints"] += np.array([turret, hinge])*.001
    return changed


def evaluate(folder, scene, openings, kernel):
    # Reuse the verified unperturbed record and reject mixed or incomplete files.
    ref = roof.study(folder, scene, openings, kernel)
    snapshot = (folder/"trace.csv").read_bytes()
    if hashlib.sha256(snapshot).hexdigest() != ref["trace"]:
        raise ValueError("Trace changed during analysis")
    labels, times, flags, valid, states, details = roof.observations(snapshot, openings)
    protected = (flags > 0) & (flags < roof.UPRIGHT)
    records = np.frombuffer(states, dtype=roof.STATE)[protected[valid]]
    labels, times, flags = labels[protected], times[protected], flags[protected]
    cases = list(offsets())
    shifted = np.concatenate([perturb(records, case) for case in cases])
    scores = roof.roof_distances(scene, shifted, kernel, steps=(0,)).reshape(
        len(cases), len(records), 3)
    visits = []
    for visit in ref["visits"]:
        mask = (labels == visit["name"]) & (flags == 1 << visit["gate"])
        indices = np.flatnonzero(mask)
        if len(indices) != visit["samples"]:
            raise ValueError("Mismatched visit")
        nominal = visit["variants"][0]
        nearest = indices[np.argmin(np.abs(times[mask]-nominal["time_s"]))]
        if abs(times[nearest]-nominal["time_s"]) > 1.e-7:
            raise ValueError("Missing reference pose")
        # Keep the original tilt and joint measurements at the instant
        # of least clearance. Individual peaks may occur at other times.
        row = details[protected][nearest]
        actual = dict(roll_deg=row[0], pitch_deg=row[1], height_m=row[2],
                      speed_mps=row[3], yaw_rad=row[4], fold_rad=row[5])
        variants = []
        for j, samples in enumerate(scores):
            seen = indices[samples[indices, 1] >= 0]
            if not len(seen):
                raise ValueError("Missing roof measurement")
            i = seen[samples[seen, 0].argmin()]
            gap, obj, part = samples[i]
            variants.append(dict(case=j, gap_mm=round(float(gap)*1000, 6),
                                 contact=int((samples[seen, 0] <= 1.e-7).sum()),
                                 time_s=float(times[i]), part=roof.PARTS[int(part)],
                                 field=scene[0][int(obj)]))
        visits.append(dict(name=visit["name"], gate=visit["gate"], samples=len(indices),
                           nominal=nominal, pose=actual, variants=variants))
    return dict(**{key: ref[key] for key in ref if key != "visits"}, visits=visits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix != ".json":
        parser.error("--output must name a new JSON file")
    sim = Path(os.environ["RM27_BASE"]).parents[1] / "pnx-stimulation/rm_27_stimulation"
    openings = roof.opening_reference()
    scene = roof.build_scene(sim, openings)
    runs = [evaluate(folder, scene, openings, roof.ROOT/".work/clearance") for folder in args.trials]
    if len({r["run"] for r in runs}) != len(runs):
        raise ValueError("Duplicate trial")
    result = dict(columns=["lost_mm", "body_roll_mrad", "body_pitch_mrad",
                           "joint_yaw_mrad", "joint_roll_mrad"],
                  assumptions=list(offsets()), script=roof.sha(Path(__file__)), runs=runs)
    for r in runs:
        print(r["run"], len(r["visits"]), "visits")
        for start, end, label in [(0, 2, "roll"), (2, 4, "pitch"), (4, 6, "yaw"),
                                  (6, 8, "fold"), (8, 24, "combined")]:
            values = [v["variants"][start:end] for v in r["visits"]]
            print(label, sum(any(c["contact"] for c in row) for row in values),
                  "visits with contact, minimum gap", min(c["gap_mm"] for v in values for c in v), "mm")
    with args.output.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
