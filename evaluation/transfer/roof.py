#!/usr/bin/env python3
"""Offline roof sensitivity on recorded poses. Never modifies a world, trace or score."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "navigation"))
from clearance import PARTS, ROOT, UPRIGHT, build_scene, observations, opening_reference, sha


STEPS_MM = (0, 3, 5, 6, 7, 8, 10)
STATE = np.dtype([("xyz", "<f8", 3), ("quat", "<f8", 4), ("joints", "<f8", 2), ("gate", "<u4")])


def roof_distances(scene, states, kernel, steps=STEPS_MM):
    """Translate relative to the roof only, keeping the actual tilt and folded mechanism."""
    names, pivot, geometry, _ = scene
    samples = np.frombuffer(states, dtype=STATE)
    if not len(samples) or np.any((samples["gate"] == 0) | (samples["gate"] >= UPRIGHT)):
        raise ValueError("Expected protected crossing samples")
    shifted = np.tile(samples, (len(steps), 1))
    # A world-vertical offset is different from motion along the chassis Z
    # axis on a ramp. Do not score shifted ground or rails. The separate
    # header cannot be mistaken for a complete three-channel safety audit.
    shifted["xyz"][:, :, 2] += np.array(steps)[:, None] * .001
    header = struct.pack("<III3d", 0x52323752, len(names), shifted.size, *pivot)
    result = subprocess.run([kernel], input=header+geometry+shifted.tobytes(),
                            stdout=subprocess.PIPE, check=True)
    return np.frombuffer(result.stdout, dtype="<f8").reshape(*shifted.shape, 3)


def study(folder, scene, openings, kernel):
    manifest = (folder / "trial.json").read_bytes()
    trial = json.loads(manifest)
    digest = sha(Path(os.environ["RM27_SIM_PREFIX"]).parent / "SHA256SUMS")
    if trial.get("sim_digest") != digest or "sim_exit" not in trial or not trial.get("cad"):
        raise ValueError(f"Use a closed --cad run from this simulator: {folder}")
    snapshot = (folder / "trace.csv").read_bytes()
    labels, times, gates, valid, states, _ = observations(snapshot, openings)
    protected = (gates > 0) & (gates < UPRIGHT)
    if not protected.any() or not valid[protected].all():
        raise ValueError(f"Missing corridor or joint samples: {folder}")
    records = np.frombuffer(states, dtype=STATE)[protected[valid]]
    if not np.array_equal(records["gate"], gates[protected]):
        raise ValueError("Inconsistent gate masks")
    scores = roof_distances(scene, records, kernel)
    hits = list(zip(labels[protected], gates[protected]))
    visits = []
    for name, flag in dict.fromkeys(hits):
        indices = np.flatnonzero((labels[protected] == name) & (gates[protected] == flag))
        if np.any(np.diff(times[protected][indices]) > .1):
            raise ValueError(f"Ambiguous or incomplete crossing: {name}")
        variants = []
        for mm, rows in zip(STEPS_MM, scores, strict=True):
            measured = indices[rows[indices, 1] >= 0]
            if not len(measured):
                raise ValueError(f"No roof distance for {name}")
            i = measured[rows[measured, 0].argmin()]
            gap, obj, part = rows[i]
            variants.append(dict(lower_mm=mm, gap_mm=round(float(gap)*1000, 6),
                                 touch_samples=int((rows[measured, 0] <= 1.e-7).sum()),
                                 time_s=float(times[protected][i]), part=PARTS[int(part)],
                                 field=scene[0][int(obj)]))
        visits.append(dict(name=name, gate=int(flag).bit_length()-1, samples=len(indices),
                           variants=variants))
    return dict(run=folder.parent.name+"/"+folder.name, sim_digest=digest,
                source_sha256=hashlib.sha256(manifest).hexdigest(),
                trace=hashlib.sha256(snapshot).hexdigest(), kernel=sha(kernel),
                scorer=sha(Path(__file__)), visits=visits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix != ".json":
        parser.error("--output must name a new JSON file")
    sim = Path(os.environ["RM27_BASE"]).parents[1] / "pnx-stimulation/rm_27_stimulation"
    openings = opening_reference()
    scene = build_scene(sim, openings)
    studies = [study(f, scene, openings, ROOT/".work/clearance") for f in args.trials]
    for row in studies:
        print(row["run"], len(row["visits"]), "crossings")
        for mm, values in zip(STEPS_MM, zip(*(v["variants"] for v in row["visits"])), strict=True):
            print(mm, "mm lower,", sum(v["touch_samples"] > 0 for v in values),
                  "with contact, minimum gap", min(v["gap_mm"] for v in values), "mm")
    with args.output.open("x") as f:
        f.write(json.dumps(studies, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
