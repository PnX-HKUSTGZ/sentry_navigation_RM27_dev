#!/usr/bin/env python3
"""Check the planar support bounds against the frozen robot collision meshes.

Reads vehicle geometry only. No field model, sensor trace or scoring state
is needed. The certificate concerns level poses; dynamic pitch, roll and
vertical clearances are audited separately from the sampled body poses.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from clearance import PARTS, vehicle
from report import sha

PAD = 0.002


def moving_radius(points, pivot, lower=-.025, upper=math.pi/2+.025):
    """Maximize radius under link rotation about -X and arbitrary yaw."""
    x, y, z = np.asarray(points).T
    phase = np.arctan2(z, y)
    height = np.hypot(y, z)
    # Max |p_y + y cos(theta) + z sin(theta)|. Extrema occur at an
    # endpoint or at phase + k*pi. atan2 limits the necessary k range.
    if not (-math.pi <= lower <= upper <= math.pi):
        raise ValueError("Roll interval outside the joint range")
    side = np.maximum(abs(pivot[1]+y*np.cos(lower)+z*np.sin(lower)),
                      abs(pivot[1]+y*np.cos(upper)+z*np.sin(upper)))
    for k in range(-2, 3):
        angle = phase+k*np.pi
        interior = (lower <= angle) & (angle <= upper)
        peak = np.abs(pivot[1]+(-1.)**k*height)
        side = np.where(interior, np.maximum(side, peak), side)
    return float(np.max(np.hypot(x+pivot[0], side)))


def certificate(model, pivot, meshes):
    knots = np.asarray(model["knots"], dtype=float)
    if (knots.ndim != 2 or knots.shape[1] != 2 or len(knots) < 2 or
            not np.isfinite(knots).all() or knots[0,0] != 0. or knots[-1,0] != 1. or
            not np.all(np.diff(knots[:,0]) > 0) or not math.isfinite(model["radius"])):
        raise ValueError("Invalid support knots")
    if (len(meshes) != len(PARTS) or np.shape(pivot) != (3,) or
            not np.isfinite(pivot).all() or
            any(v.ndim != 2 or v.shape[1] != 3 or not len(v) or
                not np.isfinite(v).all() for v in meshes)):
        raise ValueError("Incomplete chassis assembly")
    static = np.concatenate([v[:,:2] for name, v in zip(PARTS, meshes)
                             if name.startswith(("wheel_", "chassis_"))])
    rotating = max(float(np.max(np.linalg.norm(meshes[PARTS.index(name)][:,:2], axis=1)))
                   for name in ("yaw_body", "yaw_sensors"))
    rotating = max(rotating, moving_radius(meshes[PARTS.index("roll_body")], pivot))
    radius = max(float(np.max(np.linalg.norm(static,axis=1))), rotating)
    # Reflection and quarter-turn symmetry give a bound for both signs
    # and both field axes. A linear functional on a triangle attains its
    # maximum at a vertex. Each vertex contribution is affine in t, and
    # the radial envelope is convex in t. Checking all endpoints certifies
    # the upper bound throughout every interpolation interval.
    small, large = np.sort(abs(static), axis=1).T
    gaps = []
    for t, bound in knots:
        scale = math.hypot(1.,t)
        required = max(float(np.max(large+t*small))/scale, rotating)
        gaps.append(dict(t=float(t), required_m=required, bound_m=float(bound/scale),
                         margin_m=float(bound/scale-required)))
    minimum = min(model["radius"]-radius, *(r["margin_m"] for r in gaps))
    return dict(verified=minimum >= PAD, pad_m=PAD, minimum_m=minimum, radius_m=radius,
                moving_radius_m=rotating, radius_limit_m=model["radius"], knots=gaps,
                mesh_count=len(meshes), roll_interval_rad=[-.025,math.pi/2+.025])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    sim = Path(os.environ["RM27_BASE"]).parents[1]/"pnx-stimulation/rm_27_stimulation"
    exe = Path(os.environ["NAV_BIN"])/"sentry_inspect"
    model = json.loads(subprocess.check_output([exe, "envelope"]))
    result = certificate(model, *vehicle(sim))
    result.update(executable=sha(exe), sim_digest=sha(Path(os.environ["RM27_SIM_PREFIX"]).parent/"SHA256SUMS"))
    body = json.dumps(result, allow_nan=False, indent=2)
    print(body)
    if args.output:
        args.output.write_text(body+"\n")
    return 0 if result["verified"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
